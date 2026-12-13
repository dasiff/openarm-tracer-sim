"""Ray what-if (F7): would a different image point or ray plane fix the beaker estimate? (read-only study; no src/ or config value is changed).

Follows experiments/perception_bias_diagnosis.py (its report: docs/reports/20261213_0326_perception_bias_diagnosis.md). The same 12 views
(handoff_seed1..3 and the 3 x 3 grid), the same believed camera, the same detector draws (noise on: draw k = StandInDetector(PERCEPTION_CFG, k),
20 draws per view; noise off: the exact box, as the diagnosis did). The views and the helpers (place, the believed-world wrapper, the
believed base pose, the along / side split) are imported from that script, not copied.

Three estimates of the beaker's base position, each from the same detection box, with the locator's own ray and plane logic
(hotplate top when the hit is inside its footprint, else the bench top, as PerceptionSource._sighting does):
  today    the box centre, the ray meets the plane (the stand-in as it is)
  a_bottom the centre of the box's bottom edge (u = box centre column, v = bottom edge row), the ray meets the plane
  b_mid    the box centre, the ray meets the plane raised by half the beaker's height (BEAKER_CFG["height"] / 2 = 50 mm above the
           plane): the ray's point at the beaker's mid-height. The beaker's axis is vertical, so its mid-height point has the base
           centre's horizontal position. Equivalent to moving the hit back toward the camera by (h/2) / tan(alpha) along the ground.

Checks (the script fails, exit 1, if one fails):
  - today, noise off, equals the diagnosis's recorded noise-off error (views.csv E_pipe_off_norm_cm) to half its rounding unit (0.0005 cm), in every view;
  - today, noise on, equals the diagnosis's recorded per-draw error (draws.csv err_cm) in every draw, and the same draws miss;
  - today's locator path equals PerceptionSource._sighting for every detection (position difference below 1e-9 m).

The detections were NOT recorded per draw (the diagnosis kept only the errors), so they are regenerated here: the same scene, views and
seeds, so the checks above confirm the regeneration. The boxes and the estimate of each method go to
data/ray_whatif/draws.csv (git-ignored); the summary to data/ray_whatif/summary.json.

Run (through the capped runner, in tmux):
    CAP_GB=4 SIM_MAX_JOBS=2 bash experiments/run_capped.sh data/logs/ray_whatif_<stamp>.log python experiments/ray_whatif_study.py
"""

import csv
import json
import math
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
    os.environ["MUJOCO_GL"] = "egl"          # headless shell

import numpy as np  # noqa: E402

import perception_bias_diagnosis as pbd  # noqa: E402  (its module-level setup pins the world's base pose, as the diagnosis did)
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.locator import locate  # noqa: E402
from src.perception.source import PerceptionSource, _forward, _in_plate_footprint  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

OUT_DIR = PROJECT_ROOT / "data" / "ray_whatif"
DIAG_DIR = PROJECT_ROOT / "data" / "perception_bias_diagnosis"
K_DRAWS = pbd.K_DRAWS
BEAKER_H = float(BEAKER_CFG["height"])                  # m, 0.100 (src/task_config.py BEAKER_CFG["height"])
MID_LIFT_M = BEAKER_H / 2.0                             # m, the plane lift for method b_mid (the beaker's mid-height above its base)
METHODS = ("today", "a_bottom", "b_mid")
TOL_NOISE_ON_CM = 1e-6                                  # the diagnosis's draws.csv keeps full precision
TOL_NOISE_OFF_CM = 0.0005                               # its views.csv rounds the noise-off error to 0.001 cm: half a unit


def sight(world, uv, fr, lift_m):
    """The locator's hit for an image point, with the plane lifted by lift_m. Same plate-then-bench rule as PerceptionSource._sighting.
    Returns (pos (3,), on_plate: bool), or (None, None) if the ray misses both planes."""
    plate = world.get("hotplate")
    plate_z = float(world.plate_top_z())
    bench_z = float(world.get("bench").properties["top_z"])
    cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
    hit = locate(uv, 0.0, *cam, plate_z + lift_m)
    on_plate = hit is not None and _in_plate_footprint(hit[0], plate.position)
    if not on_plate:
        hit = locate(uv, 0.0, *cam, bench_z + lift_m)
    if hit is None:
        return None, None
    return np.asarray(hit[0], float), bool(on_plate)


def estimates(world, box, uv_centre, fr):
    """The three methods for one detection: box = (u0, v0, u1, v1) in pixels; uv_centre = the box centre as today's locator takes it."""
    u0, v0, u1, v1 = box
    uv_bottom = ((u0 + u1) / 2.0, v1)
    out = {}
    out["today"] = sight(world, uv_centre, fr, 0.0)
    out["a_bottom"] = sight(world, uv_bottom, fr, 0.0)
    out["b_mid"] = sight(world, uv_centre, fr, MID_LIFT_M)
    return out


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    pbd.BENCH_TOP = bench_top_z(model)                  # pbd.place() puts the beaker on this height
    cam_id = model.camera("eagle_cam").id
    frames = CameraFrames(model, data, {"beaker": BEAKER_CFG["body"]})
    psrc = PerceptionSource(frames, None, None, PERCEPTION_CFG, BEAKER_CFG, model=model, data=data)
    W, H, FOVY = frames.width, frames.height, frames.fovy_deg

    # the same views as the diagnosis (its main() builds them the same way)
    views = [dict(name=f"handoff_seed{s}", kind="handoff", seed=s, base=h["base"], pedestal=h["pedestal"], left=h["left"], right=h["right"])
             for s, h in pbd.HANDOFF.items()]
    ref = pbd.HANDOFF[1]
    B = np.array(TASK_CFG["beaker_xy"], float)
    for dist in pbd.GRID_DIST_M:
        for bearing in pbd.GRID_BEARING_DEG:
            base_xy = (B[0], B[1] + dist)
            heading = -90.0 - bearing
            views.append(dict(name=f"grid_d{dist:.2f}_b{bearing:+.0f}", kind="grid", seed="", base=(base_xy[0], base_xy[1], heading),
                              pedestal=ref["pedestal"], left=ref["left"], right=ref["right"]))

    # the diagnosis's recorded numbers, for the checks
    rec_views = {r["view"]: r for r in csv.DictReader(open(DIAG_DIR / "views.csv"))}
    rec_draws = {}
    for r in csv.DictReader(open(DIAG_DIR / "draws.csv")):
        rec_draws[(r["view"], int(r["draw"]))] = float(r["err_cm"])

    rows, summary_views = [], []
    max_diff_off = 0.0
    max_diff_on = 0.0
    max_diff_psrc = 0.0
    n_draw_mismatch = 0
    base_world = None
    for v in views:
        pbd.place(model, data, v["base"], v["pedestal"], v["left"], v["right"])
        if base_world is None:
            base_world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG, BEAKER_CFG, objects=False)])
            base_world.refresh(float(data.time))
        truth = np.array(data.site("beaker_base").xpos, float)
        assert abs(truth[2] - pbd.BENCH_TOP) < 1e-9, truth
        cam_t = np.array(data.cam_xpos[cam_id], float)

        frames._last = None
        fr = frames.capture(pbd._BelievedWorld(base_world, pbd.believed_pose(v["base"])), 0.0)
        u0, v0, u1, v1, px = fr.boxes["beaker"]
        cu, cv = (u0 + u1) / 2.0, (v0 + v1) / 2.0

        def record(noise, draw, box, uv_c, est, psrc_pos=None):
            nonlocal max_diff_psrc
            out = {}
            for m in METHODS:
                pos, on_plate = est[m]
                if pos is None:
                    out[m] = None
                    rows.append(dict(view=v["name"], noise=noise, draw=draw, method=m, along_cm="", side_cm="", total_cm="", on_plate="",
                                     box_u0=round(box[0], 2), box_v0=round(box[1], 2), box_u1=round(box[2], 2), box_v1=round(box[3], 2), uv_u=round(uv_c[0], 2), uv_v=round(uv_c[1], 2), px=int(px)))
                    continue
                e = pos[:2] - truth[:2]
                along, side = pbd.along_side(e, cam_t, truth)
                total = float(np.hypot(*e))
                out[m] = (along, side, total)
                rows.append(dict(view=v["name"], noise=noise, draw=draw, method=m, along_cm=round(100 * along, 6), side_cm=round(100 * side, 6),
                                 total_cm=round(100 * total, 6), on_plate=int(on_plate), box_u0=round(box[0], 2), box_v0=round(box[1], 2),
                                 box_u1=round(box[2], 2), box_v1=round(box[3], 2), uv_u=round(uv_c[0], 2), uv_v=round(uv_c[1], 2), px=int(px)))
            if psrc_pos is not None and est["today"][0] is not None:
                max_diff_psrc = max(max_diff_psrc, float(np.max(np.abs(psrc_pos - est["today"][0]))))
            return out

        # noise off: the exact box (the same as the diagnosis's noise-off estimate)
        box_off = (u0, v0, u1, v1)
        est_off = estimates(base_world, box_off, (cu, cv), fr)
        s_off = psrc._sighting(base_world, pbd.Detection(label="beaker", box=box_off, center_uv=(cu, cv), px=int(px), t_capture=0.0, t_ready=0.0,
                                                          sigma_px=0.0, offset_sigma_px=0.0), fr)
        res_off = record("off", -1, box_off, (cu, cv), est_off, psrc_pos=np.asarray(s_off.pos, float) if s_off is not None else None)
        rec = rec_views[v["name"]]
        if est_off["today"][0] is None:
            raise RuntimeError(f"{v['name']}: the noise-off locator missed")
        max_diff_off = max(max_diff_off, abs(100 * float(np.hypot(*(est_off["today"][0][:2] - truth[:2]))) - float(rec["E_pipe_off_norm_cm"])))

        # noise on: K draws of the real detector (draw k uses seed k), as the diagnosis did
        on_draws = {}
        for k in range(K_DRAWS):
            det = StandInDetector(PERCEPTION_CFG, k)
            for d in det.detect(fr.boxes, fr.cam_pos, _forward(fr.cam_R), 0.0, 0.0):
                if d.label != "beaker":
                    continue
                box = tuple(float(x) for x in d.box)
                uv_c = tuple(float(x) for x in d.center_uv)
                est = estimates(base_world, box, uv_c, fr)
                s = psrc._sighting(base_world, d, fr)
                res = record("on", k, box, uv_c, est, psrc_pos=np.asarray(s.pos, float) if s is not None else None)
                on_draws[k] = res
                if (v["name"], k) in rec_draws:
                    e_today = res["today"][2] if res["today"] is not None else float("nan")
                    max_diff_on = max(max_diff_on, abs(100 * e_today - rec_draws[(v["name"], k)]))
                else:
                    n_draw_mismatch += 1
        recorded_detected = sum(1 for (vn, k) in rec_draws if vn == v["name"])
        if recorded_detected != len(on_draws):
            n_draw_mismatch += abs(recorded_detected - len(on_draws))

        def med(method, comp):
            vals = [on_draws[k][method][comp] for k in on_draws if on_draws[k][method] is not None]
            return 100 * float(np.median(vals)) if vals else float("nan")

        def sd_total(method):
            vals = [on_draws[k][method][2] for k in on_draws if on_draws[k][method] is not None]
            return 100 * float(np.std(vals)) if len(vals) > 1 else float("nan")

        sv = dict(view=v["name"], seed=v["seed"], px=int(px), detected=len(on_draws))
        for m in METHODS:
            o = res_off[m]
            sv[f"off_{m}_along"] = round(100 * o[0], 3) if o else None
            sv[f"off_{m}_side"] = round(100 * o[1], 3) if o else None
            sv[f"off_{m}_total"] = round(100 * o[2], 3) if o else None
            sv[f"on_{m}_along_med"] = round(med(m, 0), 3)
            sv[f"on_{m}_side_med"] = round(med(m, 1), 3)
            sv[f"on_{m}_total_med"] = round(med(m, 2), 3)
            sv[f"on_{m}_total_sd"] = round(sd_total(m), 3)
        summary_views.append(sv)
        print(f"{v['name']:>16s} px {px:4d} off: today {sv['off_today_total']:6.3f} a {sv['off_a_bottom_total']:6.3f} b {sv['off_b_mid_total']:6.3f} cm | "
              f"on (median total, {len(on_draws)} draws): today {sv['on_today_total_med']:6.3f} a {sv['on_a_bottom_total_med']:6.3f} "
              f"b {sv['on_b_mid_total_med']:6.3f} cm", flush=True)

    # outputs: written to temporary files, checked, then renamed over the old ones
    for name, data_rows in (("draws.csv", rows), ("summary_views.csv", summary_views)):
        tmp = OUT_DIR / (name + ".tmp")
        with open(tmp, "w", newline="") as fh:
            wr = csv.DictWriter(fh, fieldnames=list(data_rows[0].keys()))
            wr.writeheader()
            wr.writerows(data_rows)
        os.replace(tmp, OUT_DIR / name)
    checks = dict(max_diff_noise_off_vs_diagnosis_cm=max_diff_off, max_diff_noise_on_vs_diagnosis_cm=max_diff_on,
                  max_diff_today_vs_psrc_sighting_m=max_diff_psrc, draw_count_mismatches=n_draw_mismatch, lift_m=MID_LIFT_M)
    tmp = OUT_DIR / "summary.json.tmp"
    with open(tmp, "w") as fh:
        json.dump(dict(views=summary_views, checks=checks), fh, indent=2)
    os.replace(tmp, OUT_DIR / "summary.json")
    print("\nchecks:", json.dumps(checks))
    ok = max_diff_off <= TOL_NOISE_OFF_CM and max_diff_on < TOL_NOISE_ON_CM and max_diff_psrc < 1e-9 and n_draw_mismatch == 0
    print("CHECKS", "PASS" if ok else "FAIL")
    print(f"wrote {(OUT_DIR / 'draws.csv').relative_to(PROJECT_ROOT)}, summary_views.csv, summary.json")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
