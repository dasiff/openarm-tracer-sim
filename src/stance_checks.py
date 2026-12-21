"""Checks of a candidate stance that the stance finder's verification of its top candidates runs (design plan §3.4): the home pose clearance and the fixed eagle camera's view.


The finder (src/stance_finder.py) and the IK verification (experiments/stance_sensitivity.py) say where the task points can be reached. More things must hold at the stance for the staging
to work (David 2026-10-19), and they depend on the pedestal height, so the height comes out of the search for any scene instead of being typed into the config:
  home pose clearance      with both arms at the home pose (the zombie pose the robot stands in and drives in, design plan §1), every moving arm part, the fingers and hand included, stays at least
                           min_clearance (40 mm, the home_pose_test requirement) from the bench, the hotplate and every other object and piece of furniture of the scene;
  placed beaker     with both arms at home, every moving arm part stays at least 40 mm from a beaker resting on the hotplate (beaker_on_hotplate_clearance; David 2026-10-19: a requirement,
                    not only a report).

Two more requirements are measured on the eagle camera's image. The camera is FIXED to the torso (David 2026-10-22, M153: no neck), so "the camera checks" are all one question, "inside the fixed view"
(the limits are in task_config.STANCE_REQUIREMENTS):
  view margin       the beaker's and hotplate's corners and both grippers (tool point, hand, finger tips) are inside the image with at least 10 % of the image from every edge (src/eagle_view.py);
  occlusion         the robot hides at most 40 % of the beaker's pixels and of the hotplate's (M382, row M780; OcclusionMeter: a segmentation render of the eagle camera with the robot and one with the
                    robot invisible; this replaces the old 18-point ray test, which let a hand hide a quarter of the hotplate). Objects on the table count too (R2i, M139).

A preference, not a requirement (David 2026-10-20): the arm coverage, the share of the eagle image's pixels the robot's arms cover (hands protruding into the image); the same render gives it.
The finder ranks by it after the requirements and the pedestal range.

Contents:
    OcclusionMeter: the pixel-area occlusion of the beaker and the hotplate, and the arm coverage, for a model and its data.
    StanceChecks: build once per scene; home_clearance(stance), view_margin(stance), occlusion(stance), beaker_on_hotplate_clearance(stance) and requirements(stance).
    contiguous_runs(ok): the runs of consecutive True values of a boolean list, as (first, last) index pairs.
"""

import copy
import types

import numpy as np
import mujoco

from src import robot_specs
from src.eagle_view import view_margins
from src.head import posed_data
from src.robot_helpers import arm_ids
from src.task_beaker_hotplate import view_points, home_targets, yaw_to_quat
from src.task_config import BEAKER_BODY, BEAKER_ID, HOTPLATE_BODY, HOTPLATE_ID, OCCLUSION_RAY_CFG, STAGING_CFG, STANCE_REQUIREMENTS, TASK_CFG


def contiguous_runs(ok):
    """Gives the runs of consecutive True values.

    Args:
        ok (sequence of bool): The flags.

    Returns:
        list of tuple: (first index, last index) of every run, in order.
    """
    runs, start = [], None
    for i, v in enumerate(list(ok) + [False]):
        if v and start is None:
            start = i
        elif not v and start is not None:
            runs.append((start, i - 1))
            start = None
    return runs


class OcclusionMeter:
    """How much of the beaker and the hotplate the robot hides from the eagle camera, by pixels (the stance requirement "occlusion").

    Two segmentation renders of the eagle camera (the camera's own resolution): with the scene as it is, and with every geom of the robot (everything under base_link) made fully transparent
    (geoms with alpha 0 are left out of the scene), so the second shows what the objects would show with nothing in front of them. The hidden share of an object is 1 - visible pixels / pixels
    without the robot. The transparent copy of the model and the two renderers are made on first use and kept; the scene's geometry must not change afterwards (poses in the data may).

    Attributes:
        model (mujoco.MjModel): The compiled model.
        targets (dict): {"beaker": body id, "hotplate": body id} of the objects measured.
    """

    def __init__(self, model, camera="eagle_cam", targets=((BEAKER_ID, BEAKER_BODY), (HOTPLATE_ID, HOTPLATE_BODY)), occluders="robot", extra_geoms=()):
        """Args:
            model (mujoco.MjModel): The compiled model.
            camera (str): The camera. Defaults to "eagle_cam".
            targets (tuple): (name, body name) of the objects measured.
            occluders (str): "robot" (the default and the old behaviour: only the robot is taken away in the reference render, so only the robot's hiding is counted) or "all" (R2i,
                decisions-log M139: the robot and the `extra_geoms` are taken away, so anything of those that hides a target counts). Taking the whole room away instead would change the
                pixel count of the beaker's thin walls (about 3 %: the depth buffer's resolution depends on what else is in the picture), so the static furniture stays in the reference.
            extra_geoms (iterable of int): Geoms (besides the robot's) that count as occluders with "all": the object slots of src/full_check.py (the unknown objects of the table).
        """
        self.model, self.camera, self.occluders, self.extra_geoms = model, camera, occluders, set(int(g) for g in extra_geoms)

        self.targets = {name: model.body(body).id for name, body in targets}
        self._free_model, self._renderers = None, {}
        bname = lambda g: model.body(int(model.geom_bodyid[g])).name
        arm = [g for g in range(model.ngeom) if bname(g).startswith(("openarm_left_", "openarm_right_")) and not bname(g).endswith("link0")]       # the arms (the shoulder mounts link0 are not moving parts)
        self.arm_geoms = np.array(arm, dtype=int)
        self.hand_geoms = np.array([g for g in arm if "hand" in bname(g) or "finger" in bname(g)], dtype=int)
        spec = next(c for c in robot_specs.CAMERA_SPECS if c["name"] == camera)
        self.width, self.height = spec["resolution"]

    def _renderer(self, key):
        if key not in self._renderers:
            if key == "free" and self._free_model is None:
                m = self.model
                root = m.body("base_link").id

                def under_root(b):
                    while b > 0:
                        if b == root:
                            return True
                        b = int(m.body_parentid[b])
                    return False

                self._free_model = copy.copy(m)
                for g in range(m.ngeom):
                    if under_root(int(m.geom_bodyid[g])) or (self.occluders == "all" and g in self.extra_geoms):
                        self._free_model.geom_rgba[g, 3] = 0.0
            # MuJoCo reads the anti-aliasing sample count when the renderer is made, so it is set for this renderer only and restored at once (row M782):
            # the label images get OCCLUSION_LABEL_MSAA_SAMPLES, and every normal camera image keeps the model's own count.
            mdl = self._free_model if key == "free" else self.model
            saved = int(mdl.vis.quality.offsamples)
            mdl.vis.quality.offsamples = int(STANCE_REQUIREMENTS["occlusion_label_msaa_samples"])
            try:
                r = mujoco.Renderer(mdl, self.height, self.width)
            finally:
                mdl.vis.quality.offsamples = saved
            r.enable_segmentation_rendering()
            self._renderers[key] = r
        return self._renderers[key]

    def _segmentation(self, r):
        """The object id and object type of every pixel of the renderer's scene (fix A, decisions-log M660).

        MuJoCo's classic renderer maps each raw pixel id through a table sized scene.ngeom + 1 and raises IndexError when a pixel carries a larger id. In the transit
        scene the occluder model's ids reach 282 against a table of 258 (docs/reports/20261213_2236_transit_crash.md). So the raw ids are read here, from the same
        pass the classic renderer makes (mjr_render and mjr_readPixels, flipped as render() does on EGL), and mapped through the scene's own geom list with a table
        sized from the data. A pixel whose id the scene list does not hold gets type -1 and counts as nothing. For every id the scene holds the result is the
        classic renderer's (checked on stances that do not crash). Uses the renderer's internal scene, context and viewport (mujoco 3.13.0).

        Args:
            r (mujoco.Renderer): A segmentation renderer with update_scene() already called.

        Returns:
            tuple: (object id, object type) int arrays of shape (height, width); -1 where the pixel holds no listed id.
        """
        scn = r._scene
        original_flags = scn.flags.copy()
        try:
            scn.flags[mujoco.mjtRndFlag.mjRND_SEGMENT] = True
            scn.flags[mujoco.mjtRndFlag.mjRND_IDCOLOR] = True
            mujoco.mjr_render(r._rect, scn, r._mjr_context)
            img = np.empty((self.height, self.width, 3), np.uint8)
            mujoco.mjr_readPixels(img, None, r._rect, r._mjr_context)
        finally:
            np.copyto(scn.flags, original_flags)
        if r._gl_context:
            img = np.flipud(img)
        raw = img[:, :, 0].astype(np.int64) + 256 * img[:, :, 1].astype(np.int64) + 65536 * img[:, :, 2].astype(np.int64)
        top = max(scn.ngeom + 1, int(raw.max()) + 1)
        obj, typ = np.full(top, -1, np.int64), np.full(top, -1, np.int64)
        for i in range(scn.ngeom):
            g = scn.geoms[i]
            if g.segid != -1:                                                   # the pixel id is segid + 1 (0 is the background)
                obj[int(g.segid) + 1], typ[int(g.segid) + 1] = int(g.objid), int(g.objtype)
        return obj[raw], typ[raw]

    def _count(self, key, data):
        r = self._renderer(key)
        r.update_scene(posed_data(self.model, data), camera=self.camera)       # the camera at the head's encoder readings (src/head.py)
        ids, types_ = self._segmentation(r)
        is_geom = types_ == int(mujoco.mjtObj.mjOBJ_GEOM)
        geom_body = np.asarray(self.model.geom_bodyid)
        gids = np.where(is_geom, ids, 0)
        out = {name: int((is_geom & np.isin(gids, np.nonzero(geom_body == b)[0])).sum()) for name, b in self.targets.items()}
        if key == "scene":                                                      # the arms' share of the image (with the robot in the scene)
            arm, hand = is_geom & np.isin(gids, self.arm_geoms), is_geom & np.isin(gids, self.hand_geoms)
            out["_arm_mask"], out["arm_px"], out["hand_px"] = arm, int(arm.sum()), int(hand.sum())
            out["_pixels"] = int(ids.size)
        return out

    def measure(self, data, masks=False):
        """Measures the occlusion and the arm coverage for the state in `data` (the robot placed at the stance to be judged).

        Args:
            data (mujoco.MjData): The data with kinematics up to date (mj_forward).
            masks (bool): Also return the arms' pixel mask ("arm_mask", bool (height, width)). Defaults to False.

        Returns:
            dict: "<name>_px" (pixels with the robot), "<name>_px_free" (without) and "<name>_hidden_frac" for the beaker and the hotplate; "arm_frac" and "hand_frac": the share of the image
            covered by the arms (every moving arm part, hands included) and by the hands alone (hand and fingers).
        """
        with_robot, free = self._count("scene", data), self._count("free", data)
        out = {"arm_frac": with_robot["arm_px"] / with_robot["_pixels"], "hand_frac": with_robot["hand_px"] / with_robot["_pixels"]}
        if masks:
            out["arm_mask"] = with_robot["_arm_mask"]
        for name in self.targets:
            out[f"{name}_px"], out[f"{name}_px_free"] = with_robot[name], free[name]
            out[f"{name}_hidden_frac"] = 1.0 - with_robot[name] / max(free[name], 1)
        return out

    def close(self):
        for r in self._renderers.values():
            r.close()
        self._renderers = {}


def occlusion_ok(occ, limits=STANCE_REQUIREMENTS["occlusion_max_hidden"], skip=()):
    """True if the measured hidden shares are within the limits (a share of exactly 0 for the beaker: not one pixel hidden).

    Args:
        occ (dict): OcclusionMeter.measure's result.
        limits (dict): {target name: largest hidden share allowed}.
        skip (iterable of str): Targets not counted (the held beaker while it is held, decision D5 of 2026-12-14, row M781). Defaults to none.
    """
    return all(occ[f"{name}_hidden_frac"] <= lim + (1e-12 if lim == 0.0 else 0.0) for name, lim in limits.items() if name not in skip)


class StanceChecks:
    """The two stance checks, on a private copy of the scene's state.

    Attributes:
        model (mujoco.MjModel): The compiled model.
        d (mujoco.MjData): Scratch data: the scene's state at construction (the objects placed), changed by every call.
        base_z (float): The base origin's resting height above the floor (src/stance_finder.robot_geometry).
        home (dict): {"left": 7 angles, "right": 7 angles}, the home pose with the configured variation.
    """

    def __init__(self, model, data, base_z, task_cfg=TASK_CFG, finger_open=STAGING_CFG["finger_open"], points_fn=view_points, occluders="robot", extra_geoms=()):
        """Builds the checks.

        Args:
            model (mujoco.MjModel): The compiled model of the scene with the robot.
            data (mujoco.MjData or None): The state to start from (the beaker is a free body: its pose is in qpos), copied. None (M425, four-doors rule): start from the model's
                own initial state; the full check sets its scene from the world model (FullCheck.sync) before every check, so it passes None and never copies its simulation.
            base_z (float): The base origin's resting height above the floor, metres.
            task_cfg (dict): The task configuration (the home pose and the points the camera must see come from it). Defaults to TASK_CFG.
            finger_open (float): The finger opening at home, metres. Defaults to STAGING_CFG["finger_open"].
            points_fn (callable): points_fn(model, data) -> {name: world point}, the points the fixed camera must see. Defaults to view_points.
            occluders (str): "robot" (the default, the old behaviour) or "all": what the occlusion check counts as hiding a target (see OcclusionMeter).
            extra_geoms (iterable of int): The geoms that count as occluders besides the robot's with "all".
        """
        self.model, self.base_z, self.finger_open, self.points_fn, self.task_cfg, self.occluders = model, float(base_z), finger_open, points_fn, task_cfg, occluders
        self.extra_geoms = tuple(extra_geoms)
        self.d = mujoco.MjData(model)
        if data is None:
            self.d.qpos[:] = model.qpos0
        else:
            self.d.qpos[:] = data.qpos
        self.home = home_targets(model, task_cfg)
        self.q_scene = self.d.qpos.copy()
        root = model.body("base_link").id

        def under_root(b):
            while b > 0:
                if b == root:
                    return True
                b = int(model.body_parentid[b])
            return False

        bname = lambda g: model.body(int(model.geom_bodyid[g])).name
        self.arm_geoms = [g for g in range(model.ngeom) if model.geom_group[g] == 3 and bname(g).startswith("openarm_") and not bname(g).endswith("link0")]
        self.hand_geoms = [g for g in self.arm_geoms if "hand" in bname(g) or "finger" in bname(g)]
        self.world_geoms = [g for g in range(model.ngeom) if (model.geom_contype[g] or model.geom_conaffinity[g]) and int(model.geom_type[g]) != int(mujoco.mjtGeom.mjGEOM_PLANE)
                            and not under_root(int(model.geom_bodyid[g]))]
        self.ft = np.zeros(6)
        self.meter = None
        self.ray_world = None                       # the world model over this check's scratch scene (the ray occlusion test; built on first use)
        self.extra_boxes = []                       # the unknown objects of the table (boxes from their outlines; set by the full check's set_objects): occluders of the ray test

    def place(self, stance):
        """Puts the robot at a stance with both arms at home, the fingers open (kinematics only).

        Args:
            stance (tuple): (x, y, yaw, pedestal command): the base origin in the world (metres), its heading (radians) and the pedestal command (metres).
        """
        m, d = self.model, self.d
        x, y, yaw, q = stance
        d.qpos[:] = self.q_scene
        d.qvel[:] = 0.0                       # 2026-12-02 (item 1b): the check starts from rest; velocities are not carried from an earlier check (M377)
        d.qacc[:] = 0.0
        d.qacc_warmstart[:] = 0.0
        d.qpos[0:7] = [x, y, self.base_z, *yaw_to_quat(yaw)]
        for jn in robot_specs.PEDESTAL_SPECS["joints"]:
            d.qpos[m.joint(jn).qposadr[0]] = q
        for sd in ("left", "right"):
            ids = arm_ids(m, sd)
            for a, v in zip(ids["qadr"], self.home[sd]):
                d.qpos[a] = v
            for j in ids["finger_jnt"]:
                d.qpos[m.jnt_qposadr[j]] = self.finger_open
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)

    def home_clearance(self, stance, look=0.3):
        """The smallest distance from the arms at home to the scene's other geoms (the bench, the hotplate, the beaker and every other piece of the scene).

        Args:
            stance (tuple): (x, y, yaw, pedestal command), see place().
            look (float): Distances are looked up to this, metres. Defaults to 0.3 (so the result is at most 0.3).

        Returns:
            dict: "arms" (smallest distance of any moving arm part, metres, negative: penetration), "hands" (the same for the hand and fingers only), "arms_pair" and "hands_pair"
            (the geom names of the closest pair, "arm geom vs scene geom").
        """
        self.place(stance)
        m, d = self.model, self.d
        out = {}
        for key, geoms in (("arms", self.arm_geoms), ("hands", self.hand_geoms)):
            best, pair = look, ""
            for a in geoms:
                for b in self.world_geoms:
                    if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] > best:
                        continue
                    v = mujoco.mj_geomDistance(m, d, a, b, look, self.ft)
                    if v < best:
                        best, pair = v, f"{m.geom(a).name} vs {m.geom(b).name}"
            out[key], out[key + "_pair"] = float(best), pair
        return out

    def beaker_on_hotplate_clearance(self, stance, look=0.3):
        """The smallest distance from the arms at home to the beaker standing on the hotplate (information: the home pose must not collide with a beaker that has been placed).

        Args:
            stance (tuple): (x, y, yaw, pedestal command), see place().
            look (float): Distances are looked up to this, metres. Defaults to 0.3.

        Returns:
            float or None: The distance in metres (negative: the arm would be inside the beaker), or None if the scene has no beaker or hotplate body.
        """
        m, d = self.model, self.d
        try:
            beaker, plate = m.body(BEAKER_BODY), m.geom("task_hotplate_top_plate")
        except KeyError:
            return None
        self.place(stance)
        top = float(d.geom_xpos[plate.id][2] + m.geom_size[plate.id][2])
        jq = m.joint("task_beaker_free").qposadr[0]
        d.qpos[jq:jq + 7] = [d.geom_xpos[plate.id][0], d.geom_xpos[plate.id][1], top + 0.002, 1, 0, 0, 0]
        mujoco.mj_kinematics(m, d)
        beaker_geoms = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) == beaker.id and (m.geom_contype[g] or m.geom_conaffinity[g])]
        best = look
        for a in self.arm_geoms:
            for b in beaker_geoms:
                best = min(best, mujoco.mj_geomDistance(m, d, a, b, look, self.ft))
        return float(best)

    def view_margin(self, stance, grippers=True):
        """The smallest margin of the points the camera must see, in the fixed eagle camera's image at a stance (fraction of the image to the nearest edge).

        Args:
            stance (tuple): (x, y, yaw, pedestal command), see place().
            grippers (bool): Whether both grippers' points (tool point, hand, finger tips) are among the points, as in the staging. Defaults to True.

        Returns:
            dict: "margin" (fraction of the image; the requirement is STANCE_REQUIREMENTS["view_min_margin"]), "limit" (the name of the point with the smallest margin) and "margins" ({name: margin}).
        """
        self.place(stance)
        pts = dict(self.points_fn(self.model, self.d))
        if not grippers:
            pts = {k: v for k, v in pts.items() if "gripper" not in k}
        mg = view_margins(self.model, self.d, pts)
        who = min(mg, key=mg.get)
        return {"margin": float(mg[who]), "limit": who, "margins": mg}

    def occlusion(self, stance):
        """The pixel-area occlusion of the beaker and the hotplate at a stance, seen from the fixed eagle camera.

        Args:
            stance (tuple): (x, y, yaw, pedestal command), see place().

        Returns:
            dict: OcclusionMeter.measure's.
        """
        self.place(stance)
        mujoco.mj_forward(self.model, self.d)
        if OCCLUSION_RAY_CFG["method"] == "render":
            return self.occlusion_render()
        return self.occlusion_ray()

    def occlusion_render(self):
        """The old segmentation render (OcclusionMeter), kept for the oracle comparison only (OCCLUSION_RAY_CFG method "render"): the hidden shares at the state placed by the last place()."""
        if self.meter is None:
            self.meter = OcclusionMeter(self.model, occluders=self.occluders, extra_geoms=self.extra_geoms)
        return self.meter.measure(self.d)

    def occlusion_ray(self):
        """The ray occlusion test (src/ray_occlusion.py, row M419) at the state placed by the last place(). The shapes come from the world model over this scratch
        scene and the robot's own collision shapes; no render and no live state. Returns the same keys the requirements read ("<name>_hidden_frac"), plus
        "<name>_visible_frac"; arm_frac and hand_frac are None (the render's image shares; the logs read them only from the render)."""
        from src import ray_occlusion as ro
        from src.scratch_state import occlusion_inputs
        from src.world_model import SimGroundTruthSource, WorldModel
        if self.ray_world is None:
            self.ray_world = WorldModel([SimGroundTruthSource(self.model, self.d, self.task_cfg)])   # stance-time check: keeps simulator truth under the perception switch (Job 13 step 2)
        self.ray_world.refresh(self.d.time)
        inp = occlusion_inputs(self.model, self.d, self.ray_world)
        infl = OCCLUSION_RAY_CFG["inflate_mm"] / 1000.0
        out = {"arm_frac": None, "hand_frac": None}
        for name, shape in inp["targets"].items():
            others = [o for k, o in inp["objects"].items() if k != name] + inp["robot"] + inp["fixtures"] + list(self.extra_boxes)
            r = ro.visible_fraction(shape, others, inp["camera"], OCCLUSION_RAY_CFG["points"], infl)
            out[f"{name}_visible_frac"] = r["fraction"]
            out[f"{name}_hidden_frac"] = 1.0 - r["fraction"]
        return out

    def requirements(self, stance, req=STANCE_REQUIREMENTS, held=()):
        """All the requirements of the stance checks at a stance (not the reach tolerance, which comes from the finder), cheap ones first; later ones are skipped when an earlier one fails.

        Args:
            stance (tuple): (x, y, yaw, pedestal command), see place().
            req (dict): The limits. Defaults to STANCE_REQUIREMENTS.
            held (iterable of str): Objects in the gripper at this state, not counted by the occlusion requirement ("beaker" while it is held; the hotplate always counts;
                decision D5 of 2026-12-14, row M781). Defaults to none: the stance search places the beaker on the bench, so nothing is held there.

        Returns:
            dict: "home_clearance" (home_clearance's), "placed_beaker_mm" (the arms' distance to a beaker on the hotplate, millimetres, or None if the scene has none), "view" (view_margin's, or None
            if skipped), "occlusion" (or None), "ok" (every requirement met), "failed" (the names of the requirements not met or not reached: "home_clearance", "placed_beaker", "view", "occlusion").
        """
        out = {"home_clearance": self.home_clearance(stance), "placed_beaker_mm": None, "view": None, "occlusion": None, "failed": []}
        pb = self.beaker_on_hotplate_clearance(stance)
        out["placed_beaker_mm"] = None if pb is None else 1000 * pb
        if out["home_clearance"]["arms"] < req["home_min_clearance"]:
            out["failed"].append("home_clearance")
        if pb is not None and pb < req["placed_beaker_min_clearance"]:
            out["failed"].append("placed_beaker")
        if not out["failed"]:                                                    # the slow checks only where the cheap ones pass
            out["view"] = self.view_margin(stance)
            if out["view"]["margin"] < req["view_min_margin"]:
                out["failed"].append("view")
            else:
                out["occlusion"] = self.occlusion(stance)
                if not occlusion_ok(out["occlusion"], req["occlusion_max_hidden"], skip=tuple(held)):
                    out["failed"].append("occlusion")
        out["ok"] = not out["failed"]
        return out
