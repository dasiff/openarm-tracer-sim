"""Hotplate location and stool location, before and after the item 5 change (Dec 14 run, David's list item 5; rows M820 to M826). Read-only.

Same scene and views as experiments/detector_kinds_study.py (the locator study's place_view; 3 distances x 3 bearings, pedestal 0.25 m, no tilt
offset). Each view: the stand-in camera's own capture (CameraFrames, one label per body: default_objects), then one draw with every error off
(geometry only) and K_DRAWS noise draws (a new detector per draw). For the hotplate the located point is taken two ways from the same detection:
  BEFORE: the mid-height ray on the bench plane (locate with the catalogue height, the code before row M822);
  AFTER: the flat-box fit (locator.locate_flat_box, row M822), as the source now records it.
For the stool (a fused loose object, row M824): its located point on the floor (the source's _sighting) against its body origin.
Truth is read here (this is a study script, not a robot path): the hotplate's and the stool's body origins (on the bench top and on the floor).

Outputs: data/detector_kinds/world_summary.json (git-ignored) and the table on the console.
Run (through the capped runner, in tmux):
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/detector_kinds_world_<stamp>.log python experiments/detector_kinds_world_study.py
"""

import json
import os
import sys
from pathlib import Path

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


def _errs_for(fr, det, rec_after, truth_xy, bench_z):
    """(after error m, before error m) of one detection, horizontal, against the truth (None when the ray misses)."""
    if det.label == "hotplate":
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        ray = locate(det.center_uv, det.sigma_px, *cam, bench_z, 2 * 0.03, 0.0, float(PERCEPTION_CFG["box_bias_coef"]))
        before = None if ray is None else float(np.linalg.norm(np.asarray(ray[0], float)[:2] - truth_xy))
        after = None if rec_after["located"] is None else float(np.linalg.norm(np.asarray(rec_after["located"], float)[:2] - truth_xy))
        return after, before
    # the stool: the fused path's sighting (the ray on the floor), no before value
    s = rec_after
    if s is None:
        return None, None
    return float(np.linalg.norm(np.asarray(s.pos, float)[:2] - truth_xy)), None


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
        px = {k: (int(fr.boxes[k][4]) if k in fr.boxes else 0) for k in OBJECTS}
        quiet = {}
        for d in StandInDetector(QUIET, 0, glass_objects=("beaker",), label_kinds=kinds).detect(fr.boxes, fr.cam_pos, fwd, 0.0, 0.0):
            if d.label in OBJECTS:
                quiet[d.label] = _errs_for(fr, d, _located(psrc, base_world, d, fr), truth[d.label], bench_z)
        hits = {k: 0 for k in OBJECTS}
        after = {k: [] for k in OBJECTS}
        before = {k: [] for k in OBJECTS}
        for draw in range(K_DRAWS):
            for d in StandInDetector(PERCEPTION_CFG, draw + 1, glass_objects=("beaker",), label_kinds=kinds).detect(fr.boxes, fr.cam_pos, fwd, 0.0, 0.0):
                if d.label not in OBJECTS:
                    continue
                hits[d.label] += 1
                a, b = _errs_for(fr, d, _located(psrc, base_world, d, fr), truth[d.label], bench_z)
                if a is not None:
                    after[d.label].append(a)
                if b is not None:
                    before[d.label].append(b)
        row = {"view": v["name"], "px": px, "detected_share": {k: hits[k] / K_DRAWS for k in OBJECTS},
               "hotplate_before_median_cm": _cm(before["hotplate"]), "hotplate_after_median_cm": _cm(after["hotplate"]),
               "hotplate_before_geometry_cm": _cm1(quiet.get("hotplate", (None, None))[1]), "hotplate_after_geometry_cm": _cm1(quiet.get("hotplate", (None, None))[0]),
               "stool_median_cm": _cm(after["lab_stool"]), "stool_geometry_cm": _cm1(quiet.get("lab_stool", (None, None))[0])}
        rows.append(row)
        print(f"{row['view']}: px {px}; detected {row['detected_share']}; hotplate median (cm) before {row['hotplate_before_median_cm']} "
              f"after {row['hotplate_after_median_cm']}; geometry only before {row['hotplate_before_geometry_cm']} after {row['hotplate_after_geometry_cm']}; "
              f"stool median {row['stool_median_cm']} geometry {row['stool_geometry_cm']}", flush=True)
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
