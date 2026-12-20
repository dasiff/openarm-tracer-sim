"""Known-kinds measurement (item 2c, Dec 14 run; rows M720 to M723): per-kind detection counts and position errors on the locator study's setup (read-only).

Same scene and views as experiments/locator_uncertainty_study.py (load_task, place_view: the base at a distance from the beaker, the beaker at a
relative bearing, the head aimed at the beaker's mid-height). A few of its views only (3 distances x 3 bearings, pedestal 0.25 m, no tilt offset).
Each view: the stand-in camera's own capture (CameraFrames, labelled beaker and the scene's known kinds: PERCEPTION_CFG kind_bodies), then
K_DRAWS detector draws (a new StandInDetector per draw, the run's error values), each detection located by the source's own code
(PerceptionSource._sighting for the beaker, PerceptionSource._kind_locate for the other kinds: bench plane, known height). One draw with every
error switched off gives the geometry-only error.

Reported per view and kind: the visible pixels (from the segmentation), the share of draws in which the kind is detected, and the median horizontal
error of the located point against the truth (beaker: the beaker_base site; hotplate: the body origin, which is on the bench top; the located point
is the bench-top point under the box centre, so its truth is the same plane). Truth is read here (this is a study script, not a robot path).

Outputs: data/detector_kinds/summary.json (git-ignored) and the table on the console.
Run (through the capped runner, in tmux):
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/detector_kinds_<stamp>.log python experiments/detector_kinds_study.py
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

import locator_uncertainty_study as lus  # noqa: E402
import perception_bias_diagnosis as pbd  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.source import PerceptionSource  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

OUT_DIR = PROJECT_ROOT / "data" / "detector_kinds"
K_DRAWS = 10                                                       # detector draws per view (each a new detector: new offset, wobble, misses)
DIST_M = (0.5, 0.8, 1.2)                                           # m: base distance from the beaker (a subset of the locator study's)
BEARING_DEG = (-30.0, 0.0, 30.0)                                   # deg: the beaker's bearing from the robot's heading
PEDESTAL_M = 0.25                                                  # m: pedestal height (the study's middle value)
QUIET = {**PERCEPTION_CFG, "per_kind": {}, "wobble_px": 0.0, "offset_px": 0.0, "blur_px_per_mps": 0.0}   # every error off (geometry only)


def views():
    """The study's views used here: distance x bearing, pedestal PEDESTAL_M, no tilt offset."""
    return [dict(name=f"d{d:.2f}_b{b:+.0f}", dist=d, bearing=b, pedestal=PEDESTAL_M, tilt_off=0.0) for d in DIST_M for b in BEARING_DEG]


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    pbd.BENCH_TOP = bench_top_z(model)
    cam_id = model.camera("eagle_cam").id
    kinds = dict({"beaker": BEAKER_CFG["body"]}, **PERCEPTION_CFG["kind_bodies"])
    frames = CameraFrames(model, data, kinds)
    psrc = PerceptionSource(frames, None, None, PERCEPTION_CFG, BEAKER_CFG, model=model, data=data)
    arms = pbd.HANDOFF[1]
    base_world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG, BEAKER_CFG, objects=False)])
    base_world.refresh(0.0)
    rows = []
    for v in views():
        lus.place_view(model, data, cam_id, v, arms)
        truth = {"beaker": np.array(data.site("beaker_base").xpos, float)[:2],
                 "hotplate": np.array(data.body(kinds["hotplate"]).xpos, float)[:2]}
        believed = pbd.believed_pose((float(TASK_CFG["beaker_xy"][0]), float(TASK_CFG["beaker_xy"][1] + v["dist"]), -90.0 - v["bearing"]))
        frames._last = None
        fr = frames.capture(pbd._BelievedWorld(base_world, believed), 0.0)
        fwd = -np.asarray(fr.cam_R, float)[:, 2]
        px = {k: (int(fr.boxes[k][4]) if k in fr.boxes else 0) for k in kinds}
        # the geometry-only draw (every error off)
        quiet = {}
        for d in StandInDetector(QUIET, 0, glass_objects=("beaker",)).detect(fr.boxes, fr.cam_pos, fwd, 0.0, 0.0):
            quiet[d.label] = _error(psrc, base_world, d, fr, truth)
        # the noise draws
        hits = {k: 0 for k in kinds}
        errs = {k: [] for k in kinds}
        for draw in range(K_DRAWS):
            for d in StandInDetector(PERCEPTION_CFG, draw + 1, glass_objects=("beaker",)).detect(fr.boxes, fr.cam_pos, fwd, 0.0, 0.0):
                hits[d.label] += 1
                e = _error(psrc, base_world, d, fr, truth)
                if e is not None:
                    errs[d.label].append(e)
        row = {"view": v["name"], "px": px, "detected_share": {k: hits[k] / K_DRAWS for k in kinds},
               "median_err_cm": {k: (100.0 * float(np.median(errs[k])) if errs[k] else None) for k in kinds},
               "quiet_err_cm": {k: (100.0 * quiet[k] if quiet.get(k) is not None else None) for k in kinds}}
        rows.append(row)
        print(f"{row['view']}: px {px}; detected {row['detected_share']}; median error (cm) {row['median_err_cm']}; geometry only {row['quiet_err_cm']}", flush=True)
    total = {k: sum(r["detected_share"][k] * K_DRAWS for r in rows) for k in kinds}
    print(f"detections over {len(rows)} views x {K_DRAWS} draws: {total}")
    summary = {"k_draws": K_DRAWS, "views": rows, "detections_total": total}
    tmp = OUT_DIR / "summary.json.tmp"                              # written to a temporary file, then renamed (the rule for outputs)
    tmp.write_text(json.dumps(summary, indent=2))
    os.replace(tmp, OUT_DIR / "summary.json")
    return 0


def _error(psrc, world, det, fr, truth):
    """Horizontal error (m) of the located point against the truth of that kind, or None when the ray misses."""
    if det.label == "beaker":
        s = psrc._sighting(world, det, fr)
        if s is None:
            return None
        return float(np.linalg.norm(np.asarray(s.pos, float)[:2] - truth["beaker"]))
    rec = psrc._kind_locate(world, det, fr, 0.0)[0]
    if rec["located"] is None:
        return None
    return float(np.linalg.norm(np.asarray(rec["located"], float)[:2] - truth[det.label]))


if __name__ == "__main__":
    sys.exit(main())
