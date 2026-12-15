"""Hotplate location and stool location, before and after the item 5 change (Dec 14 run, David's list item 5; rows M820 to M826). Read-only.

Same scene and views as experiments/detector_kinds_study.py (the locator study's place_view; 3 distances x 3 bearings, pedestal 0.25 m, no tilt
offset). Each view: the stand-in camera's own capture (CameraFrames, one label per body: default_objects), then one draw with every error off
(geometry only) and K_DRAWS noise draws (a new detector per draw). For the hotplate the located point is taken two ways from the same detection:
  BEFORE: the mid-height ray on the bench plane (locate with the catalogue height, the code before row M822);
  AFTER: the flat-box fit (locator.locate_flat_box, row M822), as the source now records it.
For the stool (a fused loose object, row M824): its located point on the floor (the source's _sighting) against its body origin.
Truth is read here (this is a study script, not a robot path): the hotplate's and the stool's body origins (on the bench top and on the floor).

Two camera poses are used for each detection: the BELIEVED camera (what the robot would use; the camera stand-in's capture) and the ORACLE camera
(the true camera of the same frame, fr.oracle_cam_pos / oracle_cam_R). The ORACLE rows isolate the METHOD error (the fit or the ray against the
true camera); the BELIEVED rows add the camera error. The camera error is reported per view too. A box that touches the image edge is counted as
clipped (its centre is not the silhouette's centre), and the medians are given for the unclipped boxes and for all.

Outputs: data/detector_kinds/world_summary.json (git-ignored) and the table on the console.
Run (through the capped runner, in tmux):
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/detector_kinds_world_<stamp>.log python experiments/detector_kinds_world_study.py
"""

import dataclasses
import json
import math
import os
import sys
from pathlib import Path

import mujoco

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
    os.environ["MUJOCO_GL"] = "egl"          # headless shell

import numpy as np  # noqa: E402

import detector_kinds_study as dks  # noqa: E402  (the views, the quiet config)
import locator_uncertainty_study as lus  # noqa: E402
import perception_bias_diagnosis as pbd  # noqa: E402
from src.perception import source as psrc_mod  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.locator import locate  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

OUT_DIR = PROJECT_ROOT / "data" / "detector_kinds"
K_DRAWS = 10
QUIET = dks.QUIET
OBJECTS = ("hotplate", "lab_stool")                                # the two objects this study reports


def _errs_for(fr, det, psrc, world, truth_xy, bench_z):
    """(after error m, before error m) of one detection for one camera (fr), horizontal, against the truth (None when the ray misses).
    after: the source's own located point (the fit for the hotplate, the floor ray for the stool); before: the mid-height ray on the bench (hotplate only)."""
    if det.label == "hotplate":
        rec = psrc._kind_record(world, det, fr, 0.0)
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        ray = locate(det.center_uv, det.sigma_px, *cam, bench_z, 2 * 0.03, 0.0, float(PERCEPTION_CFG["box_bias_coef"]))
        before = None if ray is None else float(np.linalg.norm(np.asarray(ray[0], float)[:2] - truth_xy))
        after = None if rec["located"] is None else float(np.linalg.norm(np.asarray(rec["located"], float)[:2] - truth_xy))
        return after, before
    s = psrc._sighting(world, det, fr)
    if s is None:
        return None, None
    return float(np.linalg.norm(np.asarray(s.pos, float)[:2] - truth_xy)), None


def _clipped(box, width, height):
    """True when the detected box touches the image edge (its centre is then not the silhouette's centre)."""
    u0, v0, u1, v1 = box[0], box[1], box[2], box[3]
    return bool(u0 <= 0.0 or v0 <= 0.0 or u1 >= width or v1 >= height)


def _full_box(model, data, body, cam, R, fovy, width, height):
    """The image box (u0, v0, u1, v1) of the FULL silhouette of a body: the bounding box of the projected corners of every geom's box (a cylinder or
    a capsule as its box; a diagnostic approximation of the unoccluded silhouette). Truth, read here (study only)."""
    from src.perception.locator import _project
    bid = model.body(body).id
    us, vs = [], []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] != bid:
            continue
        gc = np.array(data.geom_xpos[g], float)
        Rg = np.array(data.geom_xmat[g], float).reshape(3, 3)
        half = np.array(model.geom_size[g], float)
        if int(model.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
            half = np.array([half[0], half[0], half[1] + half[0]])
        elif int(model.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            half = np.array([half[0], half[0], half[1]])
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    uv = _project(gc + Rg @ np.array([sx * half[0], sy * half[1], sz * half[2]]), cam, R, fovy, width, height)
                    if uv is None:
                        return None
                    us.append(uv[0]); vs.append(uv[1])
    return (min(us), min(vs), max(us), max(vs))


def _complete(seg_box, full, tol=2.0):
    """True when the detected box matches the full silhouette on every edge (no occlusion, no clipping) within tol px."""
    if full is None:
        return False
    return all(abs(a - b) <= tol for a, b in zip(seg_box[:4], full))


def _camera_error(fr):
    """(position error m, orientation error deg) of the believed camera against the true camera of the frame."""
    dp = float(np.linalg.norm(np.asarray(fr.cam_pos, float) - np.asarray(fr.oracle_cam_pos, float)))
    fb, fo = -np.asarray(fr.cam_R, float)[:, 2], -np.asarray(fr.oracle_cam_R, float)[:, 2]
    ang = math.degrees(math.acos(float(np.clip(np.dot(fb, fo), -1.0, 1.0))))
    return dp, ang


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    pbd.BENCH_TOP = bench_top_z(model)
    cam_id = model.camera("eagle_cam").id
    objects = psrc_mod.default_objects(PERCEPTION_CFG, BEAKER_CFG, model)
    kinds = {label: info.kind for label, info in objects.items()}
    frames = CameraFrames(model, data, {label: info.body for label, info in objects.items()})
    psrc = psrc_mod.PerceptionSource(frames, None, None, PERCEPTION_CFG, BEAKER_CFG, model=model, data=data, objects=objects)
    arms = pbd.HANDOFF[1]
    base_world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG, BEAKER_CFG, objects=False)])
    base_world.refresh(0.0)
    bench_z = float(bench_top_z(model))
    rows = []
    for v in dks.views():
        lus.place_view(model, data, cam_id, v, arms)
        truth = {"hotplate": np.array(data.body("task_hotplate").xpos, float)[:2], "lab_stool": np.array(data.body("lab_stool").xpos, float)[:2]}
        believed = pbd.believed_pose((float(TASK_CFG["beaker_xy"][0]), float(TASK_CFG["beaker_xy"][1] + v["dist"]), -90.0 - v["bearing"]))
        frames._last = None
        fr = frames.capture(pbd._BelievedWorld(base_world, believed), 0.0)
        fwd = -np.asarray(fr.cam_R, float)[:, 2]
        oracle_fr = dataclasses.replace(fr, cam_pos=fr.oracle_cam_pos, cam_R=fr.oracle_cam_R)
        cam_dp, cam_ang = _camera_error(fr)
        px = {k: (int(fr.boxes[k][4]) if k in fr.boxes else 0) for k in OBJECTS}
        clip = {k: (_clipped(fr.boxes[k], fr.width, fr.height) if k in fr.boxes else None) for k in OBJECTS}
        quiet_b, quiet_o = {}, {}
        for d in StandInDetector(QUIET, 0, glass_objects=("beaker",), label_kinds=kinds).detect(fr.boxes, fr.cam_pos, fwd, 0.0, 0.0):
            if d.label in OBJECTS:
                quiet_b[d.label] = _errs_for(fr, d, psrc, base_world, truth[d.label], bench_z)
                quiet_o[d.label] = _errs_for(oracle_fr, d, psrc, base_world, truth[d.label], bench_z)
        full_hp = _full_box(model, data, "task_hotplate", oracle_fr.cam_pos, oracle_fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        full_st = _full_box(model, data, "lab_stool", oracle_fr.cam_pos, oracle_fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        full = {"hotplate": full_hp, "lab_stool": full_st}
        hits = {k: 0 for k in OBJECTS}
        errs = {k: {"after_b": [], "before_b": [], "after_o": [], "before_o": [], "clipped": 0, "complete_after_o": [], "complete_before_o": [],
                    "occluded_after_o": [], "occluded_before_o": [], "complete_n": 0, "occluded_n": 0} for k in OBJECTS}
        for draw in range(K_DRAWS):
            for d in StandInDetector(PERCEPTION_CFG, draw + 1, glass_objects=("beaker",), label_kinds=kinds).detect(fr.boxes, fr.cam_pos, fwd, 0.0, 0.0):
                if d.label not in OBJECTS:
                    continue
                hits[d.label] += 1
                e = errs[d.label]
                if clip[d.label]:
                    e["clipped"] += 1
                ab, bb = _errs_for(fr, d, psrc, base_world, truth[d.label], bench_z)
                ao, bo = _errs_for(oracle_fr, d, psrc, base_world, truth[d.label], bench_z)
                done = _complete(fr.boxes[d.label], full[d.label]) if full[d.label] is not None else False
                e["complete_n" if done else "occluded_n"] += 1
                if ao is not None:
                    e["complete_after_o" if done else "occluded_after_o"].append(ao)
                if bo is not None:
                    e["complete_before_o" if done else "occluded_before_o"].append(bo)
                for key, val in (("after_b", ab), ("before_b", bb), ("after_o", ao), ("before_o", bo)):
                    if val is not None and not clip[d.label]:
                        e[key].append(val)
                    if val is not None and clip[d.label]:
                        e.setdefault("clip_" + key, []).append(val)
        def med(key, kind):
            return _cm(errs[kind][key])
        row = {"view": v["name"], "px": px, "clipped": clip, "detected_share": {k: hits[k] / K_DRAWS for k in OBJECTS},
               "camera_error_cm": round(100 * cam_dp, 2), "camera_angle_deg": round(cam_ang, 3),
               "hotplate_split_cm": {"complete_draws": errs["hotplate"]["complete_n"], "occluded_draws": errs["hotplate"]["occluded_n"],
                                     "before_complete": _cm(errs["hotplate"]["complete_before_o"]), "after_complete": _cm(errs["hotplate"]["complete_after_o"]),
                                     "before_occluded": _cm(errs["hotplate"]["occluded_before_o"]), "after_occluded": _cm(errs["hotplate"]["occluded_after_o"])},
               "hotplate_cm": {"before_believed": med("before_b", "hotplate"), "after_believed": med("after_b", "hotplate"),
                               "before_oracle": med("before_o", "hotplate"), "after_oracle": med("after_o", "hotplate"),
                               "geometry_before_oracle": _cm1(quiet_o.get("hotplate", (None, None))[1]),
                               "geometry_after_oracle": _cm1(quiet_o.get("hotplate", (None, None))[0]),
                               "geometry_after_believed": _cm1(quiet_b.get("hotplate", (None, None))[0])},
               "lab_stool_cm": {"after_believed": med("after_b", "lab_stool"), "after_oracle": med("after_o", "lab_stool"),
                                "geometry_oracle": _cm1(quiet_o.get("lab_stool", (None, None))[0]), "geometry_believed": _cm1(quiet_b.get("lab_stool", (None, None))[0])},
               "clipped_draws": {k: errs[k]["clipped"] for k in OBJECTS},
               "full_box": {k: (None if full[k] is None else [round(float(x), 1) for x in full[k]]) for k in OBJECTS},
               "seg_box": {k: (None if k not in fr.boxes else [round(float(x), 1) for x in fr.boxes[k][:4]]) for k in OBJECTS}}
        rows.append(row)
        print(f"{row['view']}: px {px}; clipped {clip}; camera error {row['camera_error_cm']} cm / {row['camera_angle_deg']} deg; "
              f"hotplate {row['hotplate_cm']}; stool {row['lab_stool_cm']}", flush=True)
    summary = {"k_draws": K_DRAWS, "views": rows}
    tmp = OUT_DIR / "world_summary.json.tmp"                       # written to a temporary file, then renamed (the rule for outputs)
    tmp.write_text(json.dumps(summary, indent=2))
    os.replace(tmp, OUT_DIR / "world_summary.json")
    return 0


def _located(psrc, world, det, fr):
    """The source's own record (hotplate, row M825) or sighting (stool, row M824) for one detection, as the source computes it."""
    if det.label == "hotplate":
        return psrc._kind_record(world, det, fr, 0.0)
    return psrc._sighting(world, det, fr)


def _cm(vals):
    return None if not vals else round(100.0 * float(np.median(vals)), 3)


def _cm1(v):
    return None if v is None else round(100.0 * v, 3)



if __name__ == "__main__":
    sys.exit(main())
