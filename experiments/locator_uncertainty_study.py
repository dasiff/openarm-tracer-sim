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
from src.perception.locator import expected_box_px, known_height, known_radius, occlusion_px  # noqa: E402
from src.perception.source import PerceptionSource, _forward  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

OUT_DIR = PROJECT_ROOT / "data" / "locator_uncertainty"
BEAKER_R = float(BEAKER_CFG["outer_diameter"]) / 2.0   # m: the beaker's radius (0.035), the radius the bias term uses (src/perception/locator.py known_radius)
K_DRAWS = 20                                  # detector draws per view (each draw: new steady offset, wobble, misses)
GATE_2D = 2.45                                # the 95 % line of a 2-D Gaussian (chi-square, 2 dof: sqrt(-2 ln 0.05) = 2.448)
DIST_M = (0.3, 0.5, 0.8, 1.2, 1.8)            # m: horizontal distance from the base to the beaker
DIST_FAR_M = (2.5, 3.2)                       # m: extra distances with --far (far shallow views: the beaker seen from across the room; row M900 check)
BEARING_DEG = (-30.0, 0.0, 30.0)              # deg: the beaker's bearing from the robot's heading (left +)
PEDESTAL_M = (0.05, 0.25, 0.41)               # m: pedestal height (sets the camera height; the range is 0 to 0.418)
TILT_OFFSET_DEG = (-8.0, 0.0, 8.0)            # deg: head tilt offset from aiming at the beaker's mid-height (moves it up/down the image)
KAPPA_SWEEP = (0.0, 0.10, 0.25, 0.40)         # the box-centre bias coefficient (row M710) tried offline on the same sightings (0 = pixel only)
R_BINS = (0.0, 0.6, 1.0, 1.5, 99.0)           # m: range bins (camera to traced point)
A_BINS = (0.0, 15.0, 25.0, 40.0, 91.0)        # deg: grazing-angle bins (ray to the traced plane)
BEAKER_H = float(BEAKER_CFG["height"])
MID_H = BEAKER_H / 2.0


def view_list(far=False):
    """Every (name, d, bearing, pedestal, tilt offset) of the study (with far: also the DIST_FAR_M distances)."""
    out = []
    for d in DIST_M + (DIST_FAR_M if far else ()):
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


def alpha_sin(pos, h_obj, cam_p):
    """sin of the grazing angle of the ray to the traced (raised) point of a sighting at base position pos."""
    mid = np.array([pos[0], pos[1], pos[2] + h_obj / 2.0], float)
    v = mid - np.asarray(cam_p, float)
    return max(-(v[2]) / float(np.linalg.norm(v)), 1e-9)


def sighting_geometry(pos, sigma, cam_p, h_obj):
    """The locator's own geometry for a sighting: range R to the traced (raised) point, the grazing angle, and the 2-D sd pieces (m).
    The traced point is the base position raised by half the object's height (the raised plane of row M700)."""
    mid = np.array([pos[0], pos[1], pos[2] + h_obj / 2.0], float)
    v = mid - np.asarray(cam_p, float)
    R = float(np.linalg.norm(v))
    sin_a = max(-(v[2]) / R, 1e-9)
    alpha = math.asin(min(1.0, sin_a))
    return R, math.degrees(alpha), float(sigma) * sin_a


def sighting_with_coef(psrc, world, det, fr, coef):
    """The sighting of the same detection with the box-centre bias coefficient set to coef (row M710). coef 0 is the pre-change formula exactly
    (the position does not depend on the coefficient; only the sigma does). The config value is restored afterwards."""
    saved, saved_occ = psrc.cfg["box_bias_coef"], psrc.cfg.get("occlusion_coef", 0.0)
    psrc.cfg["box_bias_coef"], psrc.cfg["occlusion_coef"] = coef, 0.0             # BEFORE has neither the bias term (M710) nor the occlusion term (M900)
    try:
        return psrc._sighting(world, det, fr)
    finally:
        psrc.cfg["box_bias_coef"], psrc.cfg["occlusion_coef"] = saved, saved_occ


def load_rows(path):
    """The samples CSV back as rows: numbers as floats, the names as strings, blanks left out (the same rows as the run made)."""
    rows = []
    with open(path, newline="") as fh:
        for raw in csv.DictReader(fh):
            row = {}
            for k, v in raw.items():
                if v in ("", None):
                    continue
                try:
                    row[k] = float(v)
                except ValueError:
                    row[k] = v
            for k in ("draw", "px"):
                if k in row:
                    row[k] = int(row[k])
            rows.append(row)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="now", help="a label for the output files (before or after the change)")
    ap.add_argument("--far", action="store_true", help="also the far distances (DIST_FAR_M)")
    ap.add_argument("--max-views", type=int, default=0, help="smoke test only: the first N views (0 = all)")
    ap.add_argument("--from-csv", default="", help="only summarise an existing samples CSV (no simulator; used when a run wrote its samples and then failed in the summary)")
    args = ap.parse_args()
    if args.from_csv:
        rows = load_rows(args.from_csv)
        bins = summarize(rows)
        (OUT_DIR / f"bins_{args.tag}.json").write_text(json.dumps(bins, indent=2))
        print_tables(bins, rows, [])
        return 0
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
    views = view_list(args.far)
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

        def record(kind, k, box_px, sigma_px, off_px, det, s):
            pos = np.asarray(s.pos, float)
            e = pos[:2] - truth[:2]
            e_a, e_c = float(e @ u_los), float(e @ u_perp)
            R, alpha_deg, _ = sighting_geometry(pos, s.sigma_m, fr.cam_pos, h_obj)
            sig = float(s.sigma_m)                                   # AFTER: the code as it is now (row M710)
            s_old = sighting_with_coef(psrc, base_world, det, fr, 0.0)   # BEFORE: the pre-change formula, same detection
            sig_old = float(s_old.sigma_m)
            sig_c_old = sig_old * alpha_sin(pos, h_obj, fr.cam_pos)     # the across sd: R sigma_px / f = the pixel part x sin alpha
            exp_box = expected_box_px(pos, fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, h_obj, known_radius("beaker"))
            occ_raw = occlusion_px(det.box, exp_box)                    # row M900: the raw occlusion pixels (coefficient 1), swept offline
            row = dict(view=v["name"], dist=v["dist"], bearing=v["bearing"], pedestal=v["pedestal"], tilt_off=v["tilt_off"], kind=kind,
                       draw=k, px=int(px), scale_px=round(scale_px, 3), sigma_px=round(sigma_px, 4), offset_sigma_px=round(off_px, 4),
                       sigma_m=sig, sigma_before_m=sig_old, err_m=float(np.hypot(*e)), err_along_m=e_a, err_across_m=e_c,
                       R_m=R, alpha_deg=alpha_deg, dh_m=dh, occ_raw_px=occ_raw,
                       box_w=det.box[2] - det.box[0], box_h=det.box[3] - det.box[1],
                       exp_w=float("nan") if exp_box is None else exp_box[0], exp_h=float("nan") if exp_box is None else exp_box[1])
            if sig_old > 0.0:                       # the noise-off rows have no sd (sigma_px 0): they give the bias only
                row["iso_before"] = float(np.hypot(*e)) / sig_old
                row["form2_before"] = math.hypot(e_a / sig_old, e_c / max(sig_c_old, 1e-12))
                row["iso_after"] = float(np.hypot(*e)) / sig
                pix_after = math.sqrt(max(sig * sig - (float(PERCEPTION_CFG["box_bias_coef"]) * BEAKER_R / R) ** 2, 0.0))   # the pixel part (with the occlusion term), no bias
                row["form2_after"] = math.hypot(e_a / sig, e_c / max(pix_after * alpha_sin(pos, h_obj, fr.cam_pos), 1e-12))
            rows.append(row)

        # noise off: the exact box
        det_off = Detection(label="beaker", box=(u0, v0, u1, v1), center_uv=(cu, cv), px=int(px), t_capture=0.0, t_ready=0.0,
                            sigma_px=0.0, offset_sigma_px=0.0)
        s_off = psrc._sighting(base_world, det_off, fr)
        if s_off is not None:
            record("off", -1, px, 0.0, 0.0, det_off, s_off)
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
            record("on", k, px, d.sigma_px, d.offset_sigma_px, d, s)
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
    nR, nA = len(R_BINS) - 1, len(A_BINS) - 1
    out = {"n_on": len(on), "n_off": len(off), "n_miss": sum(1 for r in rows if r["kind"] == "miss"), "n_nohit": sum(1 for r in rows if r["kind"] == "nohit"),
           "cells": {}, "by_range": {}, "by_angle": {}}

    def stats(rs):
        if not rs:
            return None
        if "iso_before" not in rs[0]:           # noise off: bias only (no sd)
            return dict(n=len(rs), err_med_cm=100 * float(np.median([r["err_m"] for r in rs])),
                        bias_along_cm=100 * float(np.mean([r["err_along_m"] for r in rs])),
                        bias_across_cm=100 * float(np.mean([r["err_across_m"] for r in rs])))
        ea = np.array([r["err_along_m"] for r in rs])
        ec = np.array([r["err_across_m"] for r in rs])
        out = dict(n=len(rs), err_med_cm=100 * float(np.median([r["err_m"] for r in rs])),
                   bias_along_cm=100 * float(np.mean(ea)), bias_across_cm=100 * float(np.mean(ec)))
        for tag in ("before", "after"):
            sg = np.array([r["sigma_m" if tag == "after" else "sigma_before_m"] for r in rs])
            iso = np.array([r[f"iso_{tag}"] for r in rs])
            f2 = np.array([r[f"form2_{tag}"] for r in rs])
            ratio = np.array([r["err_m"] for r in rs]) / sg
            out.update({f"sigma_med_cm_{tag}": 100 * float(np.median(sg)), f"ratio_med_{tag}": float(np.median(ratio)),
                        f"ratio_p90_{tag}": float(np.percentile(ratio, 90)), f"cov_iso_{tag}": float(np.mean(iso <= GATE_2D)),
                        f"cov_form2_{tag}": float(np.mean(f2 <= GATE_2D))})
        return out

    # the bias coefficient swept offline: sigma_k = sqrt(pixel^2 + (k r / R)^2) on the same sightings (pixel = sigma_before)
    def kappa_stats(rs, kappa):
        if not rs:
            return None
        ok = []
        for r in rs:
            sb, R = r["sigma_before_m"], r["R_m"]
            sk = math.sqrt(sb * sb + (kappa * BEAKER_R / R) ** 2)
            ok.append((math.hypot(r["err_along_m"], r["err_across_m"]) <= GATE_2D * sk,
                       math.hypot(r["err_along_m"] / sk, r["err_across_m"] / (sb * math.sin(math.radians(r["alpha_deg"])))) <= GATE_2D))
        ok = np.array(ok)
        return dict(n=len(rs), cov_iso=float(np.mean(ok[:, 0])), cov_form2=float(np.mean(ok[:, 1])))

    out["kappa_sweep"] = {}
    for kappa in KAPPA_SWEEP:
        out["kappa_sweep"][f"{kappa:.2f}"] = dict(
            all=kappa_stats(on, kappa),
            cells={f"R{i}A{j}": kappa_stats([r for r in on if _bin_index(r["R_m"], R_BINS) == i and _bin_index(r["alpha_deg"], A_BINS) == j], kappa)
                   for i in range(nR) for j in range(nA)})
    out["all_on"] = stats(on)
    out["all_off"] = stats(off)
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
    hdr = (f"{'bin':>16s} {'n':>5s} | {'before: sig cm':>14s} {'iso':>6s} {'2-D':>6s} | {'after: sig cm':>13s} {'iso':>6s} {'2-D':>6s} | "
           f"{'err med cm':>10s} {'bias a cm':>9s} {'bias c cm':>9s}")
    print(hdr)

    def pct(x):
        return f"{100 * x:5.1f}%"

    def line(name, s):
        if s is None:
            print(f"{name:>16s}  (no sightings)")
            return
        if "sigma_med_cm_after" not in s:
            print(f"{name:>16s} {s['n']:5d} | {'':14s} {'':6s} {'':6s} | {'':13s} {'':6s} {'':6s} | {s['err_med_cm']:10.2f} "
                  f"{s['bias_along_cm']:9.2f} {s['bias_across_cm']:9.2f}")
            return
        print(f"{name:>16s} {s['n']:5d} | {s['sigma_med_cm_before']:14.2f} {pct(s['cov_iso_before']):>6s} {pct(s['cov_form2_before']):>6s} | "
              f"{s['sigma_med_cm_after']:13.2f} {pct(s['cov_iso_after']):>6s} {pct(s['cov_form2_after']):>6s} | {s['err_med_cm']:10.2f} "
              f"{s['bias_along_cm']:9.2f} {s['bias_across_cm']:9.2f}")

    for k, s in bins["by_range"].items():
        line(k, s)
    print()
    for k, s in bins["by_angle"].items():
        line(k, s)
    print()
    line("all, noise on", bins["all_on"])
    line("all, noise off", bins["all_off"])
    print("\n2-D coverage by cell (range rows, grazing columns): before / after (n)")
    print(f"{'range \\ grazing':>16s} " + " ".join(f"{A_BINS[j]:.0f}-{A_BINS[j + 1]:.0f} deg".rjust(22) for j in range(len(A_BINS) - 1)))
    for i in range(len(R_BINS) - 1):
        cells = []
        for j in range(len(A_BINS) - 1):
            st = bins["cells"][f"R{i}A{j}"]["stats"]
            cells.append("-".rjust(22) if st is None else f"{100 * st['cov_form2_before']:5.1f} / {100 * st['cov_form2_after']:5.1f} ({st['n']})".rjust(22))
        print(f"{R_BINS[i]:6.1f}-{R_BINS[i + 1]:<5.1f} m   " + " ".join(cells))
    print("\nbias coefficient sweep (row M710; sigma_k = sqrt(pixel^2 + (k r / R)^2), same sightings): coverage at 2.45 sd")
    for k, d in bins["kappa_sweep"].items():
        cells = [c for c in d["cells"].values() if c is not None]
        worst_i = min(c["cov_iso"] for c in cells)
        worst_f = min(c["cov_form2"] for c in cells)
        print(f"  k {k}: all iso {100 * d['all']['cov_iso']:5.1f}%  2-D {100 * d['all']['cov_form2']:5.1f}%   worst cell iso {100 * worst_i:5.1f}%  2-D {100 * worst_f:5.1f}%")


if __name__ == "__main__":
    sys.exit(main())
