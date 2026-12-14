"""Locator mid-height check (item 2a, decided by David 2026-12-14; row M700): does the beaker estimate land within 0.3 to 1.5 cm now? (read-only; no src/ or config value is changed).

Reuses the diagnosis's views and placement (experiments/perception_bias_diagnosis.py: the handoff rows of the Shabbat reference seeds 1 to 3, the
believed camera, the detector's draws) and the what-if's sight() helper (experiments/ray_whatif_study.py). Two estimates per detection:
  before  the support-plane ray through the box centre (the locator as it was: object_height 0), via the what-if's sight(lift 0)
  after   PerceptionSource._sighting, the code as now (the box centre, the plane raised by half the beaker's catalogue height, base = hit dropped by h/2)
Noise off: the exact box (as the diagnosis). Noise on: K draws of the stand-in detector (draw k uses seed k), as the diagnosis.

Checks (exit 1 if one fails):
  - after equals the what-if's b_mid (sight with the plane lifted by h/2) in every view and draw: the same horizontal point to 1e-9 m, and the
    height 1e-9 m below it by h/2 (the what-if reports the hit on the raised plane; the code drops the base to the support surface);
  - after, noise off, is within 1.5 cm of the truth (the beaker_base site) in every view.
Output: data/locator_midheight/summary.json (git-ignored); the table is printed.

Run (through the capped runner, in tmux):
    CAP_GB=4 bash experiments/run_capped.sh data/logs/locator_midheight_<stamp>.log python experiments/locator_midheight_check.py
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

import perception_bias_diagnosis as pbd  # noqa: E402
import ray_whatif_study as rw  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.source import PerceptionSource, _forward  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

OUT_DIR = PROJECT_ROOT / "data" / "locator_midheight"
SEEDS = (1, 2, 3)                                       # the Shabbat reference seeds (the diagnosis's handoff views)
K_DRAWS = pbd.K_DRAWS
TARGET_CM = 1.5                                         # cm: the brief's upper end of the expected range (0.3 to 1.5 cm); a check, not a tuned value
TOL_M = 1e-9
BEAKER_H = float(BEAKER_CFG["height"])                  # m, the catalogue height the code uses (equal to known_height("beaker"))


def b_mid_diff(after, bmid):
    """The largest difference (m) between the code's base and the what-if's raised-plane hit: horizontal difference, and the height difference
    from the raised plane (the code's base must sit exactly H_BEAKER / 2 below it)."""
    dxy = float(np.max(np.abs(np.asarray(after, float)[:2] - np.asarray(bmid, float)[:2])))
    dz = abs((float(bmid[2]) - float(after[2])) - BEAKER_H / 2.0)
    return max(dxy, dz)


def horiz_cm(p, truth):
    return 100.0 * float(np.hypot(*(np.asarray(p, float)[:2] - np.asarray(truth, float)[:2])))


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    pbd.BENCH_TOP = bench_top_z(model)
    cam_id = model.camera("eagle_cam").id
    frames = CameraFrames(model, data, {"beaker": BEAKER_CFG["body"]})
    psrc = PerceptionSource(frames, None, None, PERCEPTION_CFG, BEAKER_CFG, model=model, data=data)
    base_world = None
    views = [dict(name=f"handoff_seed{s}", base=h["base"], pedestal=h["pedestal"], left=h["left"], right=h["right"])
             for s, h in pbd.HANDOFF.items() if s in SEEDS]

    summary, max_b_mid_diff, fails = [], 0.0, []
    print(f"{'view':>15s} | noise off: before cm  after cm | noise on ({K_DRAWS} draws): before median  after median  after max  misses")
    for v in views:
        pbd.place(model, data, v["base"], v["pedestal"], v["left"], v["right"])
        if base_world is None:
            base_world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG, BEAKER_CFG, objects=False)])
            base_world.refresh(float(data.time))
        truth = np.array(data.site("beaker_base").xpos, float)
        cam_t = np.array(data.cam_xpos[cam_id], float)
        frames._last = None
        fr = frames.capture(pbd._BelievedWorld(base_world, pbd.believed_pose(v["base"])), 0.0)
        u0, v0, u1, v1, px = fr.boxes["beaker"]
        cu, cv = (u0 + u1) / 2.0, (v0 + v1) / 2.0

        # noise off: the exact box
        det_off = pbd.Detection(label="beaker", box=(u0, v0, u1, v1), center_uv=(cu, cv), px=int(px), t_capture=0.0, t_ready=0.0,
                                sigma_px=0.0, offset_sigma_px=0.0)
        before_p, _ = rw.sight(base_world, (cu, cv), fr, 0.0)
        s_off = psrc._sighting(base_world, det_off, fr)
        after_p = np.asarray(s_off.pos, float)
        bmid_p, _ = rw.sight(base_world, (cu, cv), fr, rw.MID_LIFT_M)
        max_b_mid_diff = max(max_b_mid_diff, b_mid_diff(after_p, bmid_p))
        off_before, off_after = horiz_cm(before_p, truth), horiz_cm(after_p, truth)
        if off_after > TARGET_CM:
            fails.append(f"{v['name']} noise off after {off_after:.3f} cm")

        # noise on: K draws
        on_before, on_after = [], []
        misses = 0
        for k in range(K_DRAWS):
            dets = [d for d in StandInDetector(PERCEPTION_CFG, k).detect(fr.boxes, fr.cam_pos, _forward(fr.cam_R), 0.0, 0.0) if d.label == "beaker"]
            if not dets:
                misses += 1
                continue
            d = dets[0]
            b, _ = rw.sight(base_world, tuple(float(x) for x in d.center_uv), fr, 0.0)
            s = psrc._sighting(base_world, d, fr)
            if s is None or b is None:
                misses += 1
                continue
            a = np.asarray(s.pos, float)
            bm, _ = rw.sight(base_world, tuple(float(x) for x in d.center_uv), fr, rw.MID_LIFT_M)
            max_b_mid_diff = max(max_b_mid_diff, b_mid_diff(a, bm))
            on_before.append(horiz_cm(b, truth))
            on_after.append(horiz_cm(a, truth))
        row = dict(view=v["name"], px=int(px), off_before_cm=off_before, off_after_cm=off_after,
                   on_before_median_cm=float(np.median(on_before)) if on_before else None,
                   on_after_median_cm=float(np.median(on_after)) if on_after else None,
                   on_after_max_cm=float(np.max(on_after)) if on_after else None, on_misses=misses, on_draws=K_DRAWS)
        summary.append(row)
        print(f"{v['name']:>15s} | {off_before:14.3f} {off_after:9.3f} | {row['on_before_median_cm']:18.3f} {row['on_after_median_cm']:12.3f} "
              f"{row['on_after_max_cm']:10.3f} {misses:6d}", flush=True)

    if max_b_mid_diff > TOL_M:
        fails.append(f"after differs from the what-if's b_mid by {max_b_mid_diff:.3e} m")
    print(f"max |after - what-if b_mid| over all views and draws: {max_b_mid_diff:.3e} m")
    (OUT_DIR / "summary.json").write_text(json.dumps(dict(target_cm=TARGET_CM, rows=summary, max_b_mid_diff_m=max_b_mid_diff), indent=2))
    print("PASS" if not fails else f"FAIL: {fails}")
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
