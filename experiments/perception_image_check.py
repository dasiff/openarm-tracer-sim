"""PERCEPTION IMAGE CHECK (Step 3d, David, Dec 20; row M991; harness only; rendered images, no fusion, no estimate is changed).

Does the beaker estimate's reported sd cover the true error, over distance, viewing angle, occlusion, motion and viewpoint pairs? Each image is one
rendered view of the beaker from the eagle camera on the neck at the working pose (pan 0, tilt 50 deg below level, the head's home pose), on the
default stance candidate of the stance search (IMAGE_CHECK_CFG base_xy_yaw_deg). The beaker is placed on the bench in a stratum of
distance band x viewing-angle band x occluded or not (24 strata), by image id; the moving subset and the viewpoint pairs are drawn per id.
Before any image, each (distance band, viewing-angle band) cell gets one geometric feasibility test (bounded draws, no rendering). An infeasible cell
(no bench spot in that cell with this camera pose) is listed as "infeasible" in the CSV and the summary, and its strata are not drawn; the images
are spread evenly over the feasible strata. The occluder hides only a share of the beaker's image width (IMAGE_CHECK_CFG occluder_hidden_frac),
from one side picked at random.

Per image, the live path is run on the rendered image only:  CameraFrames.capture (the render and its segmentation) -> StandInDetector (one draw,
seeded with the image seed) -> PerceptionSource._sighting (locator, then visible-feature positioning when PERCEPTION_CFG visible_features is True).
Two variants of the same detection: ON (the live path) and OFF (no correction: visible_features False). The offline variants (a render-and-compare
fit, and the earlier-view box convention) are NOT BUILT: they appear in the summary as "not built".

The true pose (the beaker's base site, the camera pose) is the ORACLE: read only to score (error, bins); the chain never sees it. The believed camera
pose is the true one (no localizer error), so this check is about the image-to-position chain, not about localization.

Scoring (IMAGE_CHECK_CFG gate_2d, gate_3d): covered_2d when the horizontal error is at most gate_2d x sd; covered_3d when the 3-D error is at most
gate_3d x sd. Also the median error and the median of (horizontal error / sd) per bin.

Stand-ins, stated: the detector is the PERCEPTION STAND-IN (noise model, misses); the motion blur is a detector term only (no motion is rendered);
the occluder is a floating box (no physics). The hotplate is not moved (a fixture).

Output (resumable; each image's rows are appended once both views are done): data/runs/image_check_<tag>/images.csv (one row per view), and
summary.json and summary.txt (rewritten at the end of each run, through a temporary file).

Run (pilot, through the overnight lock and the memory cap; tmux):
    CAP_GB=4 flock /tmp/overnight_sim.lock bash experiments/run_capped.sh data/logs/image_check_<stamp>.log python experiments/perception_image_check.py --tag pilot --n-images 40
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
    os.environ["MUJOCO_GL"] = "egl"          # headless shell

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import perception_bias_diagnosis as pbd  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.locator import expected_box_px, known_height, known_radius, occlusion_px  # noqa: E402
from src.perception.source import PerceptionSource, _forward  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, IMAGE_CHECK_CFG as C, PERCEPTION_CFG, STANCE_REQUIREMENTS, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

RUNS_ROOT = PROJECT_ROOT / "data" / "runs"
OCCLUDER = "image_check_occluder"
OFF_CFG = dict(PERCEPTION_CFG, visible_features=False)     # a COPY: the no-correction variant (the switch off)
BEAKER_H = float(BEAKER_CFG["height"])
BEAKER_R = float(BEAKER_CFG["outer_diameter"]) / 2.0       # m: the beaker's radius (the image width the occluder hides a share of)
COLUMNS = ("id", "view", "seed", "stratum", "dist_band", "view_band", "occluded", "occ_hidden", "moving", "paired", "status", "px", "box_w", "box_h", "exp_w", "exp_h",
           "occ_px", "cam_x", "cam_y", "cam_z", "truth_x", "truth_y", "truth_z", "dist_true_m", "view_true_deg",
           "on_path", "on_x", "on_y", "on_z", "on_sd", "on_err_xy", "on_err_3d", "on_cov2d", "on_cov3d",
           "off_path", "off_x", "off_y", "off_z", "off_sd", "off_err_xy", "off_err_3d", "off_cov2d", "off_cov3d", "speed_mps", "wall_s")
N_DIST = len(C["dist_edges_m"]) - 1
N_VIEW = len(C["view_edges_deg"]) - 1
N_STRATA = N_DIST * N_VIEW * 2


# ---------------------------------------------------------------- pure helpers (no rendering; tested by perception_image_check_test.py) ---------

def band_index(x, edges):
    """The band of x among the edges (band i is [edges[i], edges[i+1]), the last band closed on its right). None outside the edges."""
    for i in range(len(edges) - 1):
        last = i == len(edges) - 2
        if edges[i] <= x < edges[i + 1] or (last and x == edges[i + 1]):
            return i
    return None


def stratum_index(dist_band, view_band, occluded):
    """The stratum number (0 to 23) of a (distance band, viewing-angle band, occluded) cell."""
    return int(dist_band) + N_DIST * int(view_band) + N_DIST * N_VIEW * int(occluded)


def stratum_info(s):
    """The (distance band, viewing-angle band, occluded) of a stratum number (the inverse of stratum_index)."""
    s = int(s)
    return dict(stratum=s, dist_band=s % N_DIST, view_band=(s // N_DIST) % N_VIEW, occluded=s // (N_DIST * N_VIEW))


def stratum_of(image_id, strata=None):
    """The stratum of an image id. strata: the feasible stratum numbers in order (default all 24); image ids take them in turn, so the feasible
    strata share the images evenly. With all 24 the strata repeat every 24 ids."""
    order = list(range(N_STRATA)) if strata is None else list(strata)
    return stratum_info(order[int(image_id) % len(order)])


def feasible_strata(cells):
    """The stratum numbers whose (distance, viewing-angle) cell is feasible. cells: {(dist_band, view_band): bool}; both occluded values follow the cell."""
    return [s for s in range(N_STRATA) if cells.get((stratum_info(s)["dist_band"], stratum_info(s)["view_band"]), False)]


def hidden_fraction_1d(beaker_x, beaker_depth, beaker_r, occ_x, occ_depth, occ_half):
    """The share of the beaker's image width hidden by the occluder, in one image row (a 1-D model of the projection). The beaker spans the camera-x
    coordinates beaker_x +- beaker_r at depth beaker_depth; the occluder spans occ_x +- occ_half at occ_depth. Image x is camera-x / depth."""
    b0, b1 = (beaker_x - beaker_r) / beaker_depth, (beaker_x + beaker_r) / beaker_depth
    o0, o1 = (occ_x - occ_half) / occ_depth, (occ_x + occ_half) / occ_depth
    overlap = max(0.0, min(b1, o1) - max(b0, o0))
    return overlap / (b1 - b0)


def occluder_lateral_offset_m(hidden, side, beaker_r, occ_half_proj, occ_frac):
    """The occluder's centre offset (camera-x metres, at the occluder's depth) from the line of sight, so that it hides the share `hidden` of the
    beaker's image width from one side (side +1 or -1). Derived in the 1-D model: the occluder's inner edge sits 2 x hidden x beaker_r inside the
    beaker's edge, scaled by occ_frac (the occluder is nearer the camera), and its half width occ_half_proj (the box's half size along the camera's
    x axis) is added. The far edge of the occluder stays past the beaker's far edge (occ_half_proj / occ_frac >= hidden x beaker_r), so the hidden
    share is exact."""
    return float(side) * (occ_frac * (beaker_r - 2.0 * hidden * beaker_r) + occ_half_proj)


def draw_beaker_xy(geom, rng, dist_band, view_band, tries=None):
    """A beaker base (x, y) in the distance band and the viewing-angle band, or None after `tries` draws (default placement_tries). geom: the camera
    (cam, axis = optical axis, e1, e2 = the camera's x and y axes), z_mid (the mid-height of the beaker on the bench), bench_c, bench_half (the bench top's
    centre and half sizes) and hot_xy (the hotplate). Rejection sampling on the view cone: the mid-height point's ray makes the band's angle with the
    axis, so the viewing angle is exact by construction. Pure: no simulator."""
    tries = int(C["placement_tries"]) if tries is None else int(tries)
    cam, axis, e1, e2 = geom["cam"], geom["axis"], geom["e1"], geom["e2"]
    ed, ev = C["dist_edges_m"], C["view_edges_deg"]
    for _ in range(tries):
        beta = math.radians(rng.uniform(ev[view_band], ev[view_band + 1]))
        phi = rng.uniform(0.0, 2.0 * math.pi)
        d = math.cos(beta) * axis + math.sin(beta) * (math.cos(phi) * e1 + math.sin(phi) * e2)
        if d[2] >= -1e-9:
            continue
        t = (geom["z_mid"] - cam[2]) / d[2]
        if t <= 0.0:
            continue
        p = cam + t * d
        dist = float(np.hypot(p[0] - cam[0], p[1] - cam[1]))
        if not (ed[dist_band] <= dist < ed[dist_band + 1]):
            continue
        m = float(C["bench_margin_m"])
        if not np.all(np.abs(p[:2] - geom["bench_c"]) <= geom["bench_half"] - m):
            continue
        if float(np.hypot(*(p[:2] - geom["hot_xy"]))) < float(C["hotplate_clear_m"]):
            continue
        return np.array(p[:2], float)
    return None


def feasible_cells(geom, tries=None):
    """The feasibility of each (distance band, viewing-angle band) cell: True when draw_beaker_xy finds a bench spot in the cell within `tries` draws
    (default placement_tries), with the fixed feasibility_seed. One draw sequence per cell, all from one seeded generator. A cell that is False is not
    testable with this camera pose and bench (a geometric fact up to the draw count), not a zero score. Pure: no rendering."""
    rng = np.random.default_rng(int(C["feasibility_seed"]))
    return {(d, v): draw_beaker_xy(geom, rng, d, v, tries) is not None for d in range(N_DIST) for v in range(N_VIEW)}


def fmt_cell(d, v):
    """A cell's label for the printed list: the distance band in m and the viewing-angle band in deg."""
    ed, ev = C["dist_edges_m"], C["view_edges_deg"]
    return f"dist {ed[d]:.1f}-{ed[d + 1]:.1f} m, view {ev[v]:.0f}-{ev[v + 1]:.0f} deg"


def infeasible_row(s):
    """The CSV row that marks an infeasible stratum (no image; status infeasible; id and view are '-')."""
    st = stratum_info(s)
    out = {c: "" for c in COLUMNS}
    out.update(id="-", view="-", stratum=st["stratum"], dist_band=st["dist_band"], view_band=st["view_band"], occluded=st["occluded"],
               status="infeasible")
    return out


def covered(err, sd, gate):
    """True when the error is at most gate x sd (and the sd is positive)."""
    return sd is not None and sd > 0.0 and err <= gate * sd


def pending_ids(n_images, done):
    """The base image ids 0 .. n_images - 1 not yet done (done: a set of ints)."""
    return [i for i in range(int(n_images)) if i not in done]


def done_base_ids(rows):
    """The base image ids whose rows are in the CSV rows (a base id is done when its view-A row is there)."""
    return {int(r["id"]) for r in rows if r.get("view") == "A"}


def _median(xs):
    return float(np.median(xs)) if len(xs) else None


def summarize(rows, gate_2d=None, gate_3d=None):
    """The summary of the rows (dicts with the COLUMNS keys as strings): counts by status, coverage overall and per bin for the ON and OFF variants,
    the median error and the median of error / sd per bin. Only rows with status ok are scored."""
    gate_2d = C["gate_2d"] if gate_2d is None else gate_2d
    gate_3d = C["gate_3d"] if gate_3d is None else gate_3d
    ok = [r for r in rows if r["status"] == "ok"]
    infeas = sorted({int(r["stratum"]) for r in rows if r["status"] == "infeasible"})
    status_counts = {}
    for r in rows:
        if r["status"] != "infeasible":
            status_counts[r["status"]] = status_counts.get(r["status"], 0) + 1

    def score(group, pre):
        e2 = [float(r[f"{pre}_err_xy"]) for r in group]
        e3 = [float(r[f"{pre}_err_3d"]) for r in group]
        sds = [float(r[f"{pre}_sd"]) for r in group]
        n = len(group)
        ratio = [a / s for a, s in zip(e2, sds) if s > 0]
        return dict(n=n, cov2d=(sum(covered(a, s, gate_2d) for a, s in zip(e2, sds)) / n) if n else None,
                    cov3d=(sum(covered(a, s, gate_3d) for a, s in zip(e3, sds)) / n) if n else None,
                    median_err_m=_median(e2), median_err_over_sd=_median(ratio))

    def groups(key_fn):
        out = {}
        for r in ok:
            out.setdefault(key_fn(r), []).append(r)
        return out

    per = {}
    for name, key in (("dist_band", lambda r: int(r["dist_band"])), ("view_band", lambda r: int(r["view_band"])),
                      ("occluded", lambda r: int(r["occluded"])), ("moving", lambda r: int(r["moving"])),
                      ("stratum", lambda r: int(r["stratum"]))):
        g = groups(key)
        per[name] = {str(k): {"on": score(v, "on"), "off": score(v, "off")} for k, v in sorted(g.items())}
    # An infeasible stratum is listed as "infeasible" in the per-stratum table (not testable), never as a zero score.
    per["stratum"].update({str(s): "infeasible" for s in infeas})
    per["stratum"] = dict(sorted(per["stratum"].items(), key=lambda kv: int(kv[0])))
    return dict(n_rows=len(rows) - sum(1 for r in rows if r["status"] == "infeasible"), n_scored=len(ok), status=status_counts,
                overall=dict(on=score(ok, "on"), off=score(ok, "off")) if ok else None,
                per_bin=per, gate_2d=gate_2d, gate_3d=gate_3d,
                infeasible_strata=[dict(stratum_info(s), label="infeasible", fmt=fmt_cell(stratum_info(s)["dist_band"], stratum_info(s)["view_band"]))
                                   for s in infeas],
                not_built=["render-and-compare fit", "earlier-view box convention"])


def row_from_result(image_id, view, seed, stratum, flags, res):
    """One CSV row (a dict of COLUMNS) from a view's result dict res (see view_result)."""
    out = {"id": image_id, "view": view, "seed": seed, "stratum": stratum["stratum"], "dist_band": stratum["dist_band"],
           "view_band": stratum["view_band"], "occluded": int(flags["occluded"]), "moving": int(flags["moving"]), "paired": int(flags["paired"]),
           "occ_hidden": "" if not flags["occluded"] else round(float(flags["hidden"]), 4)}
    out.update({k: res.get(k, "") for k in ("status", "px", "box_w", "box_h", "exp_w", "exp_h", "occ_px", "cam_x", "cam_y", "cam_z", "truth_x",
                                             "truth_y", "truth_z", "dist_true_m", "view_true_deg", "speed_mps", "wall_s")})
    for pre in ("on", "off"):
        for k in ("path", "x", "y", "z", "sd", "err_xy", "err_3d", "cov2d", "cov3d"):
            out[f"{pre}_{k}"] = res.get(f"{pre}_{k}", "")
    return out


# ---------------------------------------------------------------- the simulator (rendering) ----------------------------------------------------------

def add_occluder(spec):
    """A spec hook (load_task extra_hooks): a free box, the stand-in occluder, parked out of view until an image places it (row M991)."""
    body = spec.worldbody.add_body(name=OCCLUDER, pos=[0.0, 0.0, 20.0])
    body.add_freejoint(name=f"{OCCLUDER}_free")
    body.add_geom(name=f"{OCCLUDER}_geom", type=mujoco.mjtGeom.mjGEOM_BOX, size=[float(v) for v in C["occluder_half_m"]], rgba=[0.9, 0.1, 0.9, 1.0])


def read_geometry(model, data):
    """The geometry the placement test needs, read from the current data (no rendering, no stepping): the eagle camera (centre and axes), the
    bench top (centre, half sizes), the hotplate and the mid-height of a beaker on the bench. Call after the robot is placed (pbd.place + forward)."""
    cam_id = model.camera("eagle_cam").id
    cam = np.array(data.cam_xpos[cam_id], float)
    R = np.array(data.cam_xmat[cam_id], float).reshape(3, 3)
    return dict(cam=cam, axis=-R[:, 2], e1=R[:, 0].copy(), e2=R[:, 1].copy(), z_mid=bench_top_z(model) + 0.5 * BEAKER_H,
                bench_c=np.array(data.geom("bench_top").xpos[:2], float), bench_half=np.array(model.geom("bench_top").size[:2], float),
                hot_xy=np.array(TASK_CFG["hotplate_xy"], float))


def placed_geometry(sim, base):
    """The geometry at a base pose with NO renderer: the robot placed as the harness does (pbd.place: arms at home, head at the working pose), then
    forward kinematics. Used by the feasibility print and by the pure check; the simulator is loaded, nothing is rendered."""
    pbd.BENCH_TOP = bench_top_z(sim.model)
    pbd.place(sim.model, sim.data, base, float(C["pedestal_m"]), TASK_CFG["home_q_left"], TASK_CFG["home_q_right"])
    mujoco.mj_forward(sim.model, sim.data)
    return read_geometry(sim.model, sim.data)


class _NoFusion:
    """An empty fusion for the image check: _sighting asks the fusion whether an object is unsettled or held; here none is (no chain runs, one sighting at a time)."""
    objects = {}


class Harness:
    def __init__(self):
        self.sim = load_task(cameras=True, extra_hooks=[add_occluder])
        self.model, self.data = self.sim.model, self.sim.data
        pbd.BENCH_TOP = bench_top_z(self.model)
        self.bench_top = pbd.BENCH_TOP
        self.cam_id = self.model.camera("eagle_cam").id
        self.occ_adr = self.model.joint(f"{OCCLUDER}_free").qposadr[0]
        self.bod_adr = self.model.joint("task_beaker_free").qposadr[0]
        self.bench_c = np.array(self.data.geom("bench_top").xpos[:2], float)          # set by the first forward below
        self.bench_half = np.array(self.model.geom("bench_top").size[:2], float)
        # Anti-aliasing off while the renderer is made (the label setting of row M782; MuJoCo reads the sample count at renderer creation, and the model
        # keeps its own count after). With anti-aliasing an edge pixel blends two geoms' segmentation colours, and the blend can read past the renderer's
        # id table (pilot 3: ids 282 and 308 against tables of 258 and 284). Pure ids never pass the scene's geom count, so no pixel does with 0 samples.
        saved_samples = int(self.model.vis.quality.offsamples)
        self.model.vis.quality.offsamples = int(STANCE_REQUIREMENTS["occlusion_label_msaa_samples"])
        try:
            self.frames = CameraFrames(self.model, self.data, {"beaker": BEAKER_CFG["body"]})
        finally:
            self.model.vis.quality.offsamples = saved_samples
        self.psrc_on = PerceptionSource(self.frames, None, _NoFusion(), PERCEPTION_CFG, BEAKER_CFG, model=self.model, data=self.data)
        self.psrc_off = PerceptionSource(self.frames, None, _NoFusion(), OFF_CFG, BEAKER_CFG, model=self.model, data=self.data)
        self.base_world = WorldModel([SimGroundTruthSource(self.model, self.data, TASK_CFG, BEAKER_CFG, objects=False)])
        self.base_world.refresh(0.0)
        self.hot_xy = np.array(TASK_CFG["hotplate_xy"], float)
        self.dz = None                     # the beaker's base site above its body origin (set by the first placement)

    def place_robot(self, base_xy_yaw_deg, pedestal):
        """The robot at a base pose, the arms at home, the head at the working pose; the beaker is set at its task place (then moved by set_beaker)."""
        pbd.place(self.model, self.data, base_xy_yaw_deg, pedestal, TASK_CFG["home_q_left"], TASK_CFG["home_q_right"])
        self.dz = float(self.data.site("beaker_base").xpos[2] - self.data.body(BEAKER_CFG["body"]).xpos[2])
        self.bench_c = np.array(self.data.geom("bench_top").xpos[:2], float)
        mujoco.mj_forward(self.model, self.data)

    def camera(self):
        return np.array(self.data.cam_xpos[self.cam_id], float), np.array(self.data.cam_xmat[self.cam_id], float).reshape(3, 3)

    def geometry(self):
        return read_geometry(self.model, self.data)

    def set_beaker(self, xy):
        self.data.qpos[self.bod_adr] = float(xy[0])
        self.data.qpos[self.bod_adr + 1] = float(xy[1])
        self.data.qpos[self.bod_adr + 2] = self.bench_top - self.dz
        mujoco.mj_forward(self.model, self.data)

    def set_occluder(self, beaker_xy, occluded, hidden, side):
        """The occluder on the line of sight, moved sideways (camera x) so that it hides the share `hidden` of the beaker's image width from `side`
        (row M991). Not occluded: parked out of view."""
        if occluded:
            cam, R = self.camera()
            e1 = R[:, 0]
            frac = float(C["occluder_frac"])
            mid = np.array([beaker_xy[0], beaker_xy[1], self.bench_top + 0.5 * BEAKER_H])
            half_proj = float(np.abs(e1) @ np.array(C["occluder_half_m"], float))
            delta = occluder_lateral_offset_m(hidden, side, BEAKER_R, half_proj, frac)
            p = cam + frac * (mid - cam) + delta * e1
        else:
            p = np.array([0.0, 0.0, 20.0])
        self.data.qpos[self.occ_adr:self.occ_adr + 7] = [p[0], p[1], p[2], 1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(self.model, self.data)

    def view_result(self, base, beaker_xy, occluded, speed, det_seed, hidden=0.0, side=1):
        """Places the robot at base, the beaker and occluder, renders once, runs the live path and the no-correction variant on the same detection.
        Returns the result dict (the CSV fields of view A or B). The truth is read after the placement (ORACLE: scoring only)."""
        t0 = time.time()
        self.place_robot(base, float(C["pedestal_m"]))
        self.set_beaker(beaker_xy)
        self.set_occluder(beaker_xy, occluded, hidden, side)
        truth = np.array(self.data.site("beaker_base").xpos, float)
        cam_true, cam_R = self.camera()
        believed = pbd.believed_pose(base)
        self.frames._last = None
        fr = self.frames.capture(pbd._BelievedWorld(self.base_world, believed), 0.0)     # the believed base is the true one (no localizer error)
        res = dict(status="no_box", speed_mps=round(float(speed), 4), dist_true_m=round(float(np.hypot(*(truth[:2] - cam_true[:2]))), 5))
        mid = np.array([truth[0], truth[1], truth[2] + 0.5 * BEAKER_H])
        v = mid - cam_true
        res["view_true_deg"] = round(math.degrees(math.acos(float(np.dot(v / np.linalg.norm(v), -cam_R[:, 2])))), 4)
        res.update(cam_x=round(cam_true[0], 6), cam_y=round(cam_true[1], 6), cam_z=round(cam_true[2], 6),
                   truth_x=round(truth[0], 6), truth_y=round(truth[1], 6), truth_z=round(truth[2], 6))
        if "beaker" not in fr.boxes:
            res["wall_s"] = round(time.time() - t0, 3)
            return res
        u0, v0, u1, v1, px = fr.boxes["beaker"]
        res.update(px=int(px), box_w=round(u1 - u0, 3), box_h=round(v1 - v0, 3))
        exp = expected_box_px(truth, cam_true, cam_R, fr.fovy_deg, fr.width, fr.height, known_height("beaker"), known_radius("beaker"))
        if exp is not None:
            res.update(exp_w=round(exp[0], 3), exp_h=round(exp[1], 3), occ_px=round(occlusion_px((u0, v0, u1, v1), exp), 3))
        dets = [d for d in StandInDetector(PERCEPTION_CFG, det_seed).detect(fr.boxes, fr.cam_pos, _forward(fr.cam_R), speed, 0.0, image_size=(fr.width, fr.height)) if d.label == "beaker"]
        if not dets:
            res["status"] = "miss"
            res["wall_s"] = round(time.time() - t0, 3)
            return res
        d = dets[0]
        for pre, psrc in (("on", self.psrc_on), ("off", self.psrc_off)):
            s = psrc._sighting(self.base_world, d, fr)
            if s is None:
                res["status"] = "nohit"
                continue
            pos = np.asarray(s.pos, float)
            e2 = float(np.hypot(*(pos[:2] - truth[:2])))
            e3 = float(np.linalg.norm(pos - truth))
            sd = float(s.sigma_m)
            res.update({f"{pre}_path": self.psrc_on._sight_path if pre == "on" else self.psrc_off._sight_path,
                        f"{pre}_x": round(pos[0], 6), f"{pre}_y": round(pos[1], 6), f"{pre}_z": round(pos[2], 6), f"{pre}_sd": round(sd, 6),
                        f"{pre}_err_xy": round(e2, 6), f"{pre}_err_3d": round(e3, 6),
                        f"{pre}_cov2d": int(covered(e2, sd, C["gate_2d"])), f"{pre}_cov3d": int(covered(e3, sd, C["gate_3d"]))})
        if "on_sd" in res and "off_sd" in res:
            res["status"] = "ok"
        res["wall_s"] = round(time.time() - t0, 3)
        return res


def load_done(path):
    if not path.exists():
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def write_summary(out_dir, rows, tag, extra=None):
    summary = summarize(rows)
    summary["tag"] = tag
    summary.update(extra or {})
    tmp = out_dir / "summary.json.tmp"
    tmp.write_text(json.dumps(summary, indent=2))
    os.replace(tmp, out_dir / "summary.json")
    lines = [f"image check {tag}: rows {summary['n_rows']}, scored {summary['n_scored']}, status {summary['status']}",
             f"not built (offline variants): {', '.join(summary['not_built'])}"]
    if summary["infeasible_strata"]:
        lines.append("infeasible cells (not testable; shown as infeasible, not as zero): " + "; ".join(
            f"{x['fmt']}, occluded {x['occluded']}" for x in summary["infeasible_strata"]))
    if summary["overall"]:
        for k in ("on", "off"):
            o = summary["overall"][k]
            lines.append(f"overall {k}: n {o['n']}, cov 2D {o['cov2d']:.3f} (gate {summary['gate_2d']}), cov 3D {o['cov3d']:.3f} (gate {summary['gate_3d']}), "
                         f"median err {o['median_err_m']:.4f} m, median err/sd {o['median_err_over_sd']:.3f}")
    tmp_t = out_dir / "summary.txt.tmp"
    tmp_t.write_text("\n".join(lines) + "\n")
    os.replace(tmp_t, out_dir / "summary.txt")
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n-images", type=int, default=40, help="base images to have (ids 0 .. N-1); a rerun continues from the rows already there")
    ap.add_argument("--tag", required=True, help="the output folder: data/runs/image_check_<tag>/")
    args = ap.parse_args()
    out_dir = RUNS_ROOT / f"image_check_{args.tag}"
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "images.csv"
    prior = load_done(csv_path)
    done = done_base_ids(prior)
    todo = pending_ids(args.n_images, done)
    print(f"image check {args.tag}: {len(done)} base images done, {len(todo)} to do", flush=True)
    if not todo:
        write_summary(out_dir, prior, args.tag)
        return 0
    h = Harness()
    base = tuple(C["base_xy_yaw_deg"])
    h.place_robot(base, float(C["pedestal_m"]))                       # the camera of view A (the default candidate); the same for every image
    cells = feasible_cells(h.geometry())                              # the one-off geometric test (bounded draws, no rendering)
    feas = feasible_strata(cells)
    infeas = [s for s in range(N_STRATA) if s not in feas]
    print("feasibility of the (distance, viewing-angle) cells (bounded draws, no rendering):", flush=True)
    for (d, v), ok in sorted(cells.items()):
        print(f"  {fmt_cell(d, v)}: {'feasible' if ok else 'INFEASIBLE (not testable)'}", flush=True)
    if not feas:
        print("no feasible cell: nothing to draw", flush=True)
        return 1
    new_file = not csv_path.exists()
    already = {int(r["stratum"]) for r in prior if r["status"] == "infeasible"}
    f = open(csv_path, "a", newline="")
    w = csv.DictWriter(f, fieldnames=COLUMNS)
    if new_file:
        w.writeheader()
    for s in infeas:
        if s not in already:
            w.writerow(infeasible_row(s))                             # the infeasible strata are listed in the CSV, not left out
    f.flush()
    t_start = time.time()
    for k, i in enumerate(todo):
        seed = int(C["seed_base"]) + i
        rng = np.random.default_rng(seed)
        st = stratum_of(i, feas)
        moving = rng.random() < float(C["moving_prob"])
        paired = rng.random() < float(C["pair_prob"])
        hidden = float(rng.uniform(*C["occluder_hidden_frac"]))       # the share of the beaker's width the occluder hides (occluded images only)
        side = 1 if rng.random() < 0.5 else -1
        flags = dict(occluded=st["occluded"], moving=moving, paired=paired, hidden=hidden)
        speed = float(C["moving_speed_mps"]) if moving else 0.0
        h.place_robot(base, float(C["pedestal_m"]))                   # the camera of view A: the beaker is drawn on it
        beaker_xy = draw_beaker_xy(h.geometry(), rng, st["dist_band"], st["view_band"])
        if beaker_xy is None:
            rows = [row_from_result(f"{i:06d}", "A", seed, st, flags, dict(status="unplaced"))]
        else:
            ra = h.view_result(base, beaker_xy, bool(st["occluded"]), speed, seed, hidden, side)
            rows = [row_from_result(f"{i:06d}", "A", seed, st, flags, ra)]
            if paired:
                x, y, yaw_deg = base
                yaw = math.radians(yaw_deg)
                sh = float(C["pair_shift_m"])
                base_b = (x - sh * math.sin(yaw), y + sh * math.cos(yaw), yaw_deg)       # the second view: sideways in the base frame
                rb = h.view_result(base_b, beaker_xy, bool(st["occluded"]), speed, seed + 500000, hidden, side)
                rows.append(row_from_result(f"{i:06d}", "B", seed, st, flags, rb))
        for r in rows:
            w.writerow(r)
        f.flush()
        print(f"  image {i} ({k + 1}/{len(todo)}): {[r['status'] for r in rows]} wall {sum(float(r.get('wall_s') or 0) for r in rows):.2f} s", flush=True)
    f.close()
    elapsed = time.time() - t_start
    all_rows = load_done(csv_path)
    summary = write_summary(out_dir, all_rows, args.tag, extra=dict(run_seconds=round(elapsed, 1), base_images_this_run=len(todo),
                                                                    seconds_per_base_image=round(elapsed / max(len(todo), 1), 3)))
    print(f"done: {len(todo)} base images in {elapsed:.1f} s ({elapsed / max(len(todo), 1):.2f} s per base image)", flush=True)
    print((out_dir / "summary.txt").read_text(), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
