"""Locator uncertainty study (item 2b, Dec 14 run; decided by David 2026-12-14): is the locator's reported sigma honest? (read-only; no src/ or config value is changed).

The question: over distances and viewing angles (grazing angle), does the true error of a beaker sighting fall inside the reported sigma? The test is
the 2-D Mahalanobis error of the estimate against the truth (beaker_base site), with the 95 % line at 2.45 sd (chi-square, 2 degrees of freedom).

Views (kinematic only, as experiments/perception_bias_diagnosis.py and experiments/locator_midheight_check.py): the robot's base at distance d (m, horizontal)
from the beaker, the beaker at relative bearing b (deg, left +) from the robot's heading, the pedestal (camera height) at p (m), and the eagle camera's
head tilt aimed at the beaker's mid-height point plus an offset o (deg) that moves the beaker up and down the image. The neck pan stays at home.
Each view: the believed camera is the true one (no localizer error; encoder rounding as the stand-in does), the stand-in's own CameraFrames.capture,
the noise-off box (the exact box) and K_DRAWS detector draws (draw k = a new StandInDetector, so each draw has its own steady offset, wobble and misses),
then PerceptionSource._sighting, the code as it is.

Per sighting (noise on and off):
  e_along, e_across   the horizontal error (estimate minus truth) split along the line of sight from the camera to the beaker and across it (m)
  sigma               the reported sigma (1-D, fusion's sigma_m, m)
  alpha               the grazing angle of the ray to the traced plane, from the sighting's own geometry (deg)
  R                   the range from the camera to the traced (raised) point (m)
Two tests per sighting (pass if the 2-D Mahalanobis value is at most 2.45):
  iso    the reported 1-D sigma taken as the sd in both horizontal directions (the fusion's form today): d = |e| / sigma
  form2  a 2-D form: sd along the line of sight = sigma; sd across = sigma x sin(alpha) (the pixel error's
         across part is R * sd_px / f, the along part R * sd_px / (f sin alpha): see src/perception/locator.py). d^2 = (e_along/sigma)^2 + (e_across/(sigma sin a))^2

Outputs (git-ignored): data/locator_uncertainty/samples.csv, bins.json, summary.json; the tables are printed.
Run (through the capped runner, in tmux):
    CAP_GB=4 bash experiments/run_capped.sh data/logs/locator_uncertainty_<stamp>.log python experiments/locator_uncertainty_study.py [--tag before]
"""

import argparse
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

import perception_bias_diagnosis as pbd  # noqa: E402
from src import head  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import Detection, StandInDetector  # noqa: E402
from src.perception.locator import known_height  # noqa: E402
from src.perception.source import PerceptionSource, _forward  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

OUT_DIR = PROJECT_ROOT / "data" / "locator_uncertainty"
K_DRAWS = 20                                  # detector draws per view (each draw: new steady offset, wobble, misses)
GATE_2D = 2.45                                # the 95 % line of a 2-D Gaussian (chi-square, 2 dof: sqrt(-2 ln 0.05) = 2.448)
DIST_M = (0.3, 0.5, 0.8, 1.2, 1.8)            # m: horizontal distance from the base to the beaker
BEARING_DEG = (-30.0, 0.0, 30.0)              # deg: the beaker's bearing from the robot's heading (left +)
PEDESTAL_M = (0.05, 0.25, 0.41)               # m: pedestal height (sets the camera height; the range is 0 to 0.418)
TILT_OFFSET_DEG = (-8.0, 0.0, 8.0)            # deg: head tilt offset from aiming at the beaker's mid-height (moves it up/down the image)
R_BINS = (0.0, 0.6, 1.0, 1.5, 99.0)           # m: range bins (camera to traced point)
A_BINS = (0.0, 15.0, 25.0, 40.0, 91.0)        # deg: grazing-angle bins (ray to the traced plane)
BEAKER_H = float(BEAKER_CFG["height"])
MID_H = BEAKER_H / 2.0


def view_list():
    """Every (name, d, bearing, pedestal, tilt offset) of the study."""
    out = []
    for d in DIST_M:
        for b in BEARING_DEG:
            for p in PEDESTAL_M:
                for o in TILT_OFFSET_DEG:
                    out.append(dict(name=f"d{d:.2f}_b{b:+.0f}_p{p:.2f}_o{o:+.0f}", dist=d, bearing=b, pedestal=p, tilt_off=o))
    return out


def place_view(model, data, cam_id, v, arms):
    """Places the robot for a view: base at distance dist from the beaker, heading so the beaker is at relative bearing b, pedestal p, and the
    head tilt aimed at the beaker's mid-height point plus the offset. Returns nothing; the scene is left posed (mj_forward done)."""
    B = np.array(TASK_CFG["beaker_xy"], float)
    heading = -90.0 - v["bearing"]
    base = (float(B[0]), float(B[1] + v["dist"]), heading)
    saved_tilt = pbd.HEAD_TILT_BELOW_LEVEL_DEG
    pbd.place(model, data, base, v["pedestal"], arms["left"], arms["right"])        # first pass: to find where the beaker is
    cam = np.array(data.cam_xpos[cam_id], float)
    mid = np.array(data.site("beaker_base").xpos, float) + np.array([0.0, 0.0, MID_H])
    dx, dy = mid[0] - cam[0], mid[1] - cam[1]
    aim = math.degrees(math.atan2(cam[2] - mid[2], math.hypot(dx, dy)))              # below level, to the beaker's mid-height point
    pbd.HEAD_TILT_BELOW_LEVEL_DEG = float(min(max(aim + v["tilt_off"], 0.0), 82.0))  # the neck's tilt range (HEAD_CFG)
    pbd.place(model, data, base, v["pedestal"], arms["left"], arms["right"])
    pbd.HEAD_TILT_BELOW_LEVEL_DEG = saved_tilt


def sighting_geometry(pos, sigma, cam_p, h_obj):
    """The locator's own geometry for a sighting: range R to the traced (raised) point, the grazing angle, and the 2-D sd pieces (m).
    The traced point is the base position raised by half the object's height (the raised plane of row M700)."""
    mid = np.array([pos[0], pos[1], pos[2] + h_obj / 2.0], float)
    v = mid - np.asarray(cam_p, float)
    R = float(np.linalg.norm(v))
    sin_a = max(-(v[2]) / R, 1e-9)
    alpha = math.asin(min(1.0, sin_a))
    return R, math.degrees(alpha), float(sigma) * sin_a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="now", help="a label for the output files (before or after the change)")
    ap.add_argument("--max-views", type=int, default=0, help="smoke test only: the first N views (0 = all)")
    args = ap.parse_args()
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    pbd.BENCH_TOP = bench_top_z(model)
    cam_id = model.camera("eagle_cam").id
    frames = CameraFrames(model, data, {"beaker": BEAKER_CFG["body"]})
    psrc = PerceptionSource(frames, None, None, PERCEPTION_CFG, BEAKER_CFG, model=model, data=data)
    arms = pbd.HANDOFF[1]
    base_world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG, BEAKER_CFG, objects=False)])
    base_world.refresh(0.0)
    h_obj = known_height("beaker")
    assert abs(h_obj - BEAKER_H) < 1e-12

    rows, missing_views = [], []
    views = view_list()
    if args.max_views:
        views = views[:args.max_views]
    for vi, v in enumerate(views):
        place_view(model, data, cam_id, v, arms)
        truth = np.array(data.site("beaker_base").xpos, float)
        cam_true = np.array(data.cam_xpos[cam_id], float)
        frames._last = None
        believed = pbd.believed_pose((float(TASK_CFG["beaker_xy"][0]), float(TASK_CFG["beaker_xy"][1] + v["dist"]), -90.0 - v["bearing"]))
        fr = frames.capture(pbd._BelievedWorld(base_world, believed), 0.0)     # no localizer error: the believed base is the true one
        if "beaker" not in fr.boxes:
            missing_views.append(v["name"])
            continue
        u0, v0, u1, v1, px = fr.boxes["beaker"]
        cu, cv = (u0 + u1) / 2.0, (v0 + v1) / 2.0
        scale_px = max(u1 - u0, v1 - v0)
        horiz_cam_to_truth = truth[:2] - cam_true[:2]
        dh = float(np.linalg.norm(horiz_cam_to_truth))
        u_los = horiz_cam_to_truth / dh                        # unit vector along the line of sight (horizontal)
        u_perp = np.array([-u_los[1], u_los[0]])

        def record(kind, k, box_px, sigma_px, off_px, s):
            pos = np.asarray(s.pos, float)
            e = pos[:2] - truth[:2]
            e_a, e_c = float(e @ u_los), float(e @ u_perp)
            R, alpha_deg, sig_c = sighting_geometry(pos, s.sigma_m, fr.cam_pos, h_obj)
            sig = float(s.sigma_m)
            rows.append(dict(view=v["name"], dist=v["dist"], bearing=v["bearing"], pedestal=v["pedestal"], tilt_off=v["tilt_off"], kind=kind,
                             draw=k, px=int(px), scale_px=round(scale_px, 3), sigma_px=round(sigma_px, 4), offset_sigma_px=round(off_px, 4),
                             sigma_m=sig, sigma_across_m=sig_c, floor_m=float(s.floor_m), err_m=float(np.hypot(*e)), err_along_m=e_a,
                             err_across_m=e_c, R_m=R, alpha_deg=alpha_deg, dh_m=dh,
                             iso=float(np.hypot(*e)) / sig, form2=math.hypot(e_a / sig, e_c / max(sig_c, 1e-12))))

        # noise off: the exact box
        det_off = Detection(label="beaker", box=(u0, v0, u1, v1), center_uv=(cu, cv), px=int(px), t_capture=0.0, t_ready=0.0,
                            sigma_px=0.0, offset_sigma_px=0.0)
        s_off = psrc._sighting(base_world, det_off, fr)
        if s_off is not None:
            record("off", -1, px, 0.0, 0.0, s_off)
        # noise on: K draws, each a new detector (its own steady offset)
        for k in range(K_DRAWS):
            seed = 100000 * (vi + 1) + k
            dets = [d for d in StandInDetector(PERCEPTION_CFG, seed).detect(fr.boxes, fr.cam_pos, _forward(fr.cam_R), 0.0, 0.0) if d.label == "beaker"]
            if not dets:
                rows.append(dict(view=v["name"], dist=v["dist"], bearing=v["bearing"], pedestal=v["pedestal"], tilt_off=v["tilt_off"], kind="miss",
                                 draw=k, px=int(px)))
                continue
            d = dets[0]
            s = psrc._sighting(base_world, d, fr)
            if s is None:
                rows.append(dict(view=v["name"], dist=v["dist"], bearing=v["bearing"], pedestal=v["pedestal"], tilt_off=v["tilt_off"], kind="nohit",
                                 draw=k, px=int(px)))
                continue
            record("on", k, px, d.sigma_px, d.offset_sigma_px, s)
        if vi % 15 == 0:
            print(f"view {vi + 1}/{len(views)} {v['name']} px {int(px)}", flush=True)

    fields = list(dict.fromkeys(k for r in rows for k in r))
    tmp = OUT_DIR / f"samples_{args.tag}.csv.tmp"
    with open(tmp, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    os.replace(tmp, OUT_DIR / f"samples_{args.tag}.csv")

    bins = summarize(rows)
    (OUT_DIR / f"bins_{args.tag}.json").write_text(json.dumps(bins, indent=2))
    print_tables(bins, rows, missing_views)
    return 0


def _bin_index(x, edges):
    for i in range(len(edges) - 1):
        if edges[i] <= x < edges[i + 1]:
            return i
    return None


def summarize(rows):
    """Per (range bin, grazing bin): counts, |error|/sigma (median, p90), 2-D coverage of the two tests, and the bias pieces (noise on and off)."""
    on = [r for r in rows if r["kind"] == "on"]
    off = [r for r in rows if r["kind"] == "off"]
    out = {"n_on": len(on), "n_off": len(off), "n_miss": sum(1 for r in rows if r["kind"] == "miss"), "n_nohit": sum(1 for r in rows if r["kind"] == "nohit"),
           "cells": {}, "by_range": {}, "by_angle": {}}

    def stats(rs):
        if not rs:
            return None
        iso = np.array([r["iso"] for r in rs])
        f2 = np.array([r["form2"] for r in rs])
        ratio = np.array([r["err_m"] / r["sigma_m"] for r in rs])
        ea = np.array([r["err_along_m"] for r in rs])
        ec = np.array([r["err_across_m"] for r in rs])
        return dict(n=len(rs), sigma_med_cm=100 * float(np.median([r["sigma_m"] for r in rs])),
                    err_med_cm=100 * float(np.median([r["err_m"] for r in rs])),
                    ratio_med=float(np.median(ratio)), ratio_p90=float(np.percentile(ratio, 90)),
                    cov_iso=float(np.mean(iso <= GATE_2D)), cov_form2=float(np.mean(f2 <= GATE_2D)),
                    along_ratio_rms=float(np.sqrt(np.mean((ea / np.array([r["sigma_m"] for r in rs])) ** 2))),
                    across_ratio_rms=float(np.sqrt(np.mean((ec / np.array([r["sigma_across_m"] for r in rs])) ** 2))),
                    bias_along_cm=100 * float(np.mean(ea)), bias_across_cm=100 * float(np.mean(ec)))

    out["all_on"] = stats(on)
    out["all_off"] = stats(off)
    nR, nA = len(R_BINS) - 1, len(A_BINS) - 1
    for i in range(nR):
        rs = [r for r in on if _bin_index(r["R_m"], R_BINS) == i]
        out["by_range"][f"{R_BINS[i]:.1f}-{R_BINS[i + 1]:.1f} m"] = stats(rs)
    for j in range(nA):
        rs = [r for r in on if _bin_index(r["alpha_deg"], A_BINS) == j]
        out["by_angle"][f"{A_BINS[j]:.0f}-{A_BINS[j + 1]:.0f} deg"] = stats(rs)
    for i in range(nR):
        for j in range(nA):
            rs = [r for r in on if _bin_index(r["R_m"], R_BINS) == i and _bin_index(r["alpha_deg"], A_BINS) == j]
            out["cells"][f"R{i}A{j}"] = dict(range=f"{R_BINS[i]:.1f}-{R_BINS[i + 1]:.1f} m", angle=f"{A_BINS[j]:.0f}-{A_BINS[j + 1]:.0f} deg", stats=stats(rs))
    return out


def print_tables(bins, rows, missing_views):
    print(f"\nnoise on: {bins['n_on']} sightings, misses {bins['n_miss']}, no hit {bins['n_nohit']}; noise off: {bins['n_off']} sightings")
    print(f"views with no beaker in frame: {missing_views if missing_views else 'none'}")
    hdr = f"{'bin':>16s} {'n':>5s} {'sig med cm':>10s} {'err med cm':>10s} {'|e|/s med':>9s} {'p90':>6s} {'iso cov':>8s} {'form2 cov':>9s} {'bias a cm':>9s} {'bias c cm':>9s}"
    print(hdr)

    def line(name, s):
        if s is None:
            print(f"{name:>16s}  (no sightings)")
            return
        print(f"{name:>16s} {s['n']:5d} {s['sigma_med_cm']:10.2f} {s['err_med_cm']:10.2f} {s['ratio_med']:9.2f} {s['ratio_p90']:6.2f} "
              f"{100 * s['cov_iso']:7.1f}% {100 * s['cov_form2']:8.1f}% {s['bias_along_cm']:9.2f} {s['bias_across_cm']:9.2f}")

    for k, s in bins["by_range"].items():
        line(k, s)
    print()
    for k, s in bins["by_angle"].items():
        line(k, s)
    print()
    line("all, noise on", bins["all_on"])
    line("all, noise off", bins["all_off"])


if __name__ == "__main__":
    sys.exit(main())
