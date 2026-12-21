"""Cheap, batched twins of the calc hard rules (David, 2026-12-10, item 4; M535).

The real rules (src/full_check.py FullCheck, src/stance_checks.py StanceChecks, src/bench_stance.py creep_blocked) run the MuJoCo collision queries one stance at
a time (about 0.4 s a stance together). A twin answers the same question for a whole cloud of stances at once, from precomputed geometry:

  body     the robot's collision surface at home (base at the origin, pedestal 0), moved to each stance and pedestal; its distance to the world geoms
           (the layout's bench, hotplate and other fixed objects; the target beaker is left out, as in PathClearance.world) is read from a distance field
           (analytic primitives where the geom is a primitive, sampled surfaces for meshes). Nine error stances as in FullCheck._error_stances.
  home     the arms' surface (StanceChecks.arm_geoms) to the world including the beaker, at the three pedestal heights of the full check.
  placed   the arms' surface to the beaker standing on the hotplate (the placed pose of beaker_on_hotplate_clearance), three heights.
  view     the eagle image margins of the object points and both grippers (view_margin with grippers), analytic camera (stance_score.view_margins_analytic), three heights.
  path-in  the creep-in mask of bench_stance.creep_blocked, cached per heading (floor and ceiling of the heading in degrees, the union of the two).

Each distance field is a voxel grid (`voxel`, default 1 cm, nearest-voxel lookup). The surface samples are `spacing` apart. The twins are estimates: their
thresholds are tightened on the validation set (experiments/stance_twins_validate.py) so that a twin never passes a stance the real rule fails; the
amount of tightening is in STANCE_TWIN_CFG.

Use: twin = LayoutTwin(env); out = twin.evaluate(X, Y, TH, Q) -> dict of (N,) arrays and the boolean "ok".
"""

import math
import time

import mujoco
import numpy as np
from scipy import ndimage

from src import robot_specs
from src.bench_stance import creep_blocked
from src.home_clearance_map import SdfGrid, _sdf_primitive, surface_samples
from src.stance_score import Stance, view_margins_analytic
from src.task_config import BEAKER_BODY, BENCH_STANCE_CFG, STANCE_REQUIREMENTS, STANCE_TWIN_CFG

T = mujoco.mjtGeom
PRIM = (T.mjGEOM_BOX, T.mjGEOM_CYLINDER, T.mjGEOM_CAPSULE, T.mjGEOM_SPHERE)
CHUNK = 200_000


def _robot_points(chk, geoms, spacing):
    """Surface samples of the given geoms at home, base at the origin (yaw 0), pedestal 0; and the lift flag of each point (1: moves with the pedestal).
    The pedestal is one slide joint, so a geom either moves by exactly the pedestal command (flag 1) or not at all (flag 0); the flag is measured at 0.2 m."""
    d = chk.d
    chk.place((0.0, 0.0, 0.0, 0.0))
    z0 = d.geom_xpos[list(geoms)].copy()
    pts = [surface_samples(chk.model, d, g, spacing) for g in geoms]
    chk.place((0.0, 0.0, 0.0, 0.2))
    dz = d.geom_xpos[list(geoms)][:, 2] - z0[:, 2]
    flags = np.clip(np.round(dz / 0.2), 0.0, 1.0)
    chk.place((0.0, 0.0, 0.0, 0.0))
    P = np.concatenate(pts)
    F = np.concatenate([np.full(len(p), flags[i]) for i, p in enumerate(pts)])
    key = np.floor(P / spacing).astype(np.int64)
    _, first = np.unique(key, axis=0, return_index=True)
    first = np.sort(first)
    return P[first].astype(float), F[first].astype(float)


class _Field:
    """Distance from points to a set of geoms: analytic (primitives) and sampled (meshes), on one voxel grid, nearest-voxel lookup."""

    def __init__(self, model, data, geoms, lo, hi, voxel, spacing=0.008, look=0.5):
        self.origin = np.asarray(lo, float)
        self.voxel = float(voxel)
        prims, meshes = [], []
        for g in geoms:
            t = int(model.geom_type[g])
            if t in PRIM:
                prims.append((t, data.geom_xpos[g].copy(), data.geom_xmat[g].reshape(3, 3).copy(), model.geom_size[g].copy()))
            elif t == T.mjGEOM_PLANE:
                continue
            else:
                meshes.append(surface_samples(model, data, g, spacing))
        sdf = SdfGrid(prims, lo, hi, voxel=voxel, look=look, chunk=CHUNK) if prims else None
        field = sdf.field.astype(np.float32) if sdf is not None else np.full(self._shape(lo, hi, voxel), look, np.float32)
        if meshes:
            P = np.concatenate(meshes)
            n = field.shape
            idx = np.rint((P - self.origin) / self.voxel).astype(int)
            ok = np.all((idx >= 0) & (idx < np.array(n)), axis=1)
            occ = np.zeros(n, bool)
            occ[tuple(idx[ok].T)] = True
            dist = ndimage.distance_transform_edt(~occ) * self.voxel
            field = np.minimum(field, np.minimum(dist, look).astype(np.float32))
        self.field = field

    @staticmethod
    def _shape(lo, hi, voxel):
        return tuple(np.ceil((np.asarray(hi, float) - np.asarray(lo, float)) / voxel).astype(int) + 1)

    def lookup(self, P):
        idx = np.rint((P - self.origin) / self.voxel).astype(np.int64)
        np.clip(idx, 0, np.array(self.field.shape) - 1, out=idx)
        flat = self._flat if hasattr(self, "_flat") else self._make_flat()
        return flat.take(idx @ self._strides)

    def _make_flat(self):
        self._flat = self.field.ravel()
        self._strides = np.array([self.field.shape[1] * self.field.shape[2], self.field.shape[2], 1], np.int64)
        return self._flat


def _move(P, F, X, Y, TH, Q):
    """World points (K, M, 3) of base-frame points P (M, 3) with flags F, for K stances (x, y, heading, pedestal)."""
    c = np.cos(TH)[:, None]
    s = np.sin(TH)[:, None]
    px, py, pz = P[None, :, 0], P[None, :, 1], P[None, :, 2]
    return np.stack([X[:, None] + c * px - s * py, Y[:, None] + s * px + c * py, pz + Q[:, None] * F[None]], axis=-1)


class LayoutTwin:
    """The twins for one layout (built from its environment: env = grid_neck.make_env(...) synced as stance_calc.build does)."""

    def __init__(self, env, arm_model, voxel=None, spacing=None, arm="left"):
        fc, chk, clr = env.fc, env.fc.chk, env.fc.clear
        m = fc.model
        self.fc, self.chk, self.clr, self.m, self.arm, self.arm_model = fc, chk, clr, m, arm, arm_model
        mujoco.mj_kinematics(m, clr.d)                       # the objects' poses in the body check's copy (its robot is placed per call)
        self.voxel = float(STANCE_TWIN_CFG["voxel_m"] if voxel is None else voxel)
        sp = float(STANCE_TWIN_CFG["surface_spacing_m"] if spacing is None else spacing)
        self.zmax = float(robot_specs.PEDESTAL_SPECS["range"][1])
        self.offsets = [float(o) for o in fc.cfg["height_offsets"]]
        self.e = fc.cfg["error_budget"]
        self.body_thr = float(fc.cfg["body_clearance"])
        self.home_thr = float(STANCE_REQUIREMENTS["home_min_clearance"])
        self.placed_thr = float(STANCE_REQUIREMENTS["placed_beaker_min_clearance"])
        self.view_thr = float(STANCE_REQUIREMENTS["view_min_margin"])
        # the tightening on the validation set (M535): thresholds the twins use in place of the real ones
        t = STANCE_TWIN_CFG["tighten_m"]
        self.body_t, self.home_t, self.placed_t = self.body_thr + t["body"], self.home_thr + t["home"], self.placed_thr + t["placed"]
        self.view_t = self.view_thr + t["view"]
        # robot surfaces
        self.P_body, self.F_body = _robot_points(chk, clr.robot, sp)
        self.P_arm, self.F_arm = _robot_points(chk, chk.arm_geoms, sp)
        # the world fields: body (no beaker, as PathClearance) and the beaker (home clearance and placed pose)
        lo = np.array(STANCE_TWIN_CFG["bounds_lo"], float)
        hi = np.array(STANCE_TWIN_CFG["bounds_hi"], float)
        self.body_field = _Field(m, clr.d, clr.world, lo, hi, self.voxel, spacing=sp)
        beaker = m.body(BEAKER_BODY).id
        beaker_geoms = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == beaker and (m.geom_contype[g] or m.geom_conaffinity[g])]
        self.beaker_geoms = beaker_geoms
        chk.place((0.0, 0.0, 0.0, 0.0))
        # the beaker as the scene has it (home clearance): a local field around it
        bpos = chk.d.geom_xpos[beaker_geoms].mean(axis=0)
        loc = bpos - 0.45
        hic = bpos + 0.45
        self.home_beaker_field = _Field(m, chk.d, beaker_geoms, loc, hic, self.voxel, spacing=sp)
        self.home_loc = (loc, hic)
        # the beaker placed on the hotplate (beaker_on_hotplate_clearance): the same placement, on a copy of the data
        plate = m.geom("task_hotplate_top_plate")
        top = float(chk.d.geom_xpos[plate.id][2] + m.geom_size[plate.id][2])
        dp = mujoco.MjData(m)
        dp.qpos[:] = chk.d.qpos
        jq = m.joint("task_beaker_free").qposadr[0]
        dp.qpos[jq:jq + 7] = [chk.d.geom_xpos[plate.id][0], chk.d.geom_xpos[plate.id][1], top + 0.002, 1, 0, 0, 0]
        mujoco.mj_kinematics(m, dp)
        pp = dp.geom_xpos[plate.id]
        self.placed_field = _Field(m, dp, beaker_geoms, pp - 0.3, pp + 0.3, self.voxel, spacing=sp)
        # the view points: static object points (the full check's point names without the grippers) and the gripper points (ride the torso)
        chk.place((0.0, 0.0, 0.0, 0.0))
        pts0 = dict(chk.points_fn(m, chk.d))
        self.obj_pts = np.array([v for k, v in pts0.items() if "gripper" not in k], float)
        g_keys = [k for k in pts0 if "gripper" in k]
        G0 = np.array([pts0[k] for k in g_keys], float)
        chk.place((0.0, 0.0, 0.0, 0.2))
        G2 = np.array([dict(chk.points_fn(m, chk.d))[k] for k in g_keys], float)
        chk.place((0.0, 0.0, 0.0, 0.0))
        self.G_base = G0
        self.G_flag = np.clip(np.round((G2[:, 2] - G0[:, 2]) / 0.2), 0.0, 1.0)
        # path-in: the creep mask per heading (floor and ceiling in degrees)
        self._masks = {}
        self.path = env.path
        self._bench = BENCH_STANCE_CFG
        self.vm = None

    # ----- the real rules' error stances, vectorised (FullCheck._error_stances)
    def _variants(self, X, Y, TH, Q):
        dh = math.radians(self.e["heading_deg"])
        out = [(X, Y, TH, Q)]
        out += [(X + sg * self.e["x"], Y, TH, Q) for sg in (1, -1)]
        out += [(X, Y + sg * self.e["y"], TH, Q) for sg in (1, -1)]
        out += [(X, Y, TH + sg * dh, Q) for sg in (1, -1)]
        out += [(X, Y, TH, np.clip(Q + sg * self.e["pedestal"], 0.0, self.zmax)) for sg in (1, -1)]
        return out

    def _heights(self, Q):
        return [np.clip(Q + o, 0.0, self.zmax) for o in self.offsets]

    def _min_dist(self, P, F, field, X, Y, TH, Q):
        out = np.full(len(X), np.inf)
        step = max(1, CHUNK // max(1, len(P)))
        for a in range(0, len(X), step):
            sl = slice(a, a + step)
            out[sl] = field.lookup(_move(P, F, X[sl], Y[sl], TH[sl], Q[sl])).min(axis=1)
        return out

    def body(self, X, Y, TH, Q):
        """The smallest body distance over the nine error stances (the real body rule fails at or below body_clearance)."""
        best = np.full(len(X), np.inf)
        for vx, vy, vt, vq in self._variants(X, Y, TH, Q):
            best = np.minimum(best, self._min_dist(self.P_body, self.F_body, self.body_field, vx, vy, vt, vq))
        return best

    def home(self, X, Y, TH, Q):
        """The arms at home to the world (beaker included): the smallest distance over the three heights."""
        best = np.full(len(X), np.inf)
        for h in self._heights(Q):
            d1 = self._min_dist(self.P_arm, self.F_arm, self.body_field, X, Y, TH, h)
            d2 = self._min_dist(self.P_arm, self.F_arm, self.home_beaker_field, X, Y, TH, h)
            best = np.minimum(best, np.minimum(d1, d2))
        return best

    def placed(self, X, Y, TH, Q):
        """The arms at home to the beaker on the hotplate: the smallest distance over the three heights."""
        best = np.full(len(X), np.inf)
        for h in self._heights(Q):
            best = np.minimum(best, self._min_dist(self.P_arm, self.F_arm, self.placed_field, X, Y, TH, h))
        return best

    def view(self, X, Y, TH, Q):
        """The smallest eagle-image margin of the object points and the grippers over the three heights (view_margins_analytic)."""
        vm = self.vm
        if vm is None:
            from src.stance_score import load_view_model
            vm = self.vm = load_view_model()
        out = np.full(len(X), np.inf)
        for k in range(len(X)):
            for h in self._heights(np.array([Q[k]])):
                st = Stance(float(X[k]), float(Y[k]), float(TH[k]), float(h[0]))
                G = np.zeros((len(self.G_base), 3))
                c, s = math.cos(TH[k]), math.sin(TH[k])
                gp = self.G_base.copy()
                gp[:, 2] = gp[:, 2] + float(h[0]) * self.G_flag
                G[:, 0] = X[k] + c * gp[:, 0] - s * gp[:, 1]
                G[:, 1] = Y[k] + s * gp[:, 0] + c * gp[:, 1]
                G[:, 2] = gp[:, 2]
                pts = np.concatenate([self.obj_pts, G])
                out[k] = min(out[k], float(np.min(view_margins_analytic(st, self.arm_model, pts, vm))))
        return out

    def path_ok(self, X, Y, TH):
        """The creep-in path is clear: the stance's cell is not in the creep mask of its heading (union of the floor and ceiling degree)."""
        furn, foot, back = self.path
        ok = np.zeros(len(X), bool)
        for k in range(len(X)):
            deg = math.degrees(TH[k])
            lo, hi = math.floor(deg), math.ceil(deg)
            mask = self._mask(lo) | self._mask(hi)
            iy, ix, inb = furn.cell_of((np.array([X[k]]), np.array([Y[k]])))
            ok[k] = bool(inb[0]) and not bool(mask[iy[0], ix[0]])
        return ok

    def _mask(self, deg):
        if deg not in self._masks:
            furn, foot, back = self.path
            self._masks[deg] = creep_blocked(furn, foot, math.radians(deg), float(back), margin_m=float(self._bench["path_in_margin_m"]),
                                             heading_err_deg=float(self._bench["path_in_heading_err_deg"]))
        return self._masks[deg]

    def evaluate(self, X, Y, TH, Q):
        """All the twins for N stances. Returns dict of (N,) arrays: body, home, placed, view (the smallest value of each), path (bool), and ok (every
        twin passes, with the tightened thresholds). self.seconds: the time of each rule in this call."""
        X, Y, TH, Q = (np.asarray(v, float) for v in (X, Y, TH, Q))
        self.seconds = {}
        out = {}
        for name, fn in (("body", lambda: self.body(X, Y, TH, Q)), ("home", lambda: self.home(X, Y, TH, Q)),
                         ("placed", lambda: self.placed(X, Y, TH, Q)), ("view", lambda: self.view(X, Y, TH, Q))):
            t0 = time.perf_counter()
            out[name] = fn()
            self.seconds[name] = time.perf_counter() - t0
        t0 = time.perf_counter()
        out["path"] = self.path_ok(X, Y, TH) if self.path is not None else np.ones(len(X), bool)
        self.seconds["path"] = time.perf_counter() - t0
        out["ok"] = ((out["body"] > self.body_t) & (out["home"] >= self.home_t) & (out["placed"] >= self.placed_t)
                     & (out["view"] >= self.view_t) & out["path"])
        return out

