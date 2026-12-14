"""Certainty during the drive in (perception on): every fusion update of the beaker during DRIVE and CREEP_IN, for one or more run folders.

Reads, per run folder, perception_log.csv (the passive log: one row per detection frame; the beaker is the registered source's confirmed beaker, or
its first tentative one) and episode_log.csv (the policy phase, and the base pose as logged: base_x, base_y, base_yaw_deg). It runs no simulation.

An UPDATE is a log row where the beaker's claimed sightings went up (the fusion took a frame's sightings), or its estimate or sigma changed.
A BIRTH is the first row where the beaker exists (no before-values, not counted in the statistics). Rows with held = True are skipped (the pad sets
the estimate then). Only updates whose phase is DRIVE or CREEP_IN are reported; the viewpoint change is taken from the previous update of any phase.

Per update: time, phase, sightings added, sigma before and after, the shrink (%), the estimate shift (mm, 3-D), the viewpoint change since the
previous update (base moved m, heading change deg), the camera-to-beaker horizontal distance (m) and bearing (deg, 0 = straight ahead, + = left),
and whether it is a NEW viewpoint under the fusion's redraw thresholds (PERCEPTION_CFG redraw_move_m and redraw_angle_deg).
Approximations: the camera's offset from the base and its pitch are not in the logs, so the camera position is taken as the base position and the
viewing direction as the base heading. The base pose in episode_log.csv is the simulator's logged pose (the same as the robot's estimate to a few mm).
The ORACLE columns (beaker truth) are not read: no number below uses the truth.

Usage:
    source .venv/bin/activate
    python experiments/perception_drivein_changes.py <run folder> [<run folder> ...] [--csv <file>] [--list]
Prints Markdown tables to stdout. --csv writes every record (updates and births, all phases) to a CSV file; --list prints the per-update rows.
"""

import argparse
import csv
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from src.task_config import PERCEPTION_CFG  # noqa: E402

DRIVE_RE = re.compile(r"NAV: (DRIVE|CREEP_IN)")         # the drive in: the phase labels look like "1/3 NAV: DRIVE [running]"
THRESHOLDS_MM = (5.0, 10.0, 20.0)                        # mm: estimate-shift triggers (the values asked for)
SHRINK_PCT = (20.0, 50.0)                                # %: sigma-shrink triggers (the values asked for)


def _wrap_deg(a):
    """An angle in degrees wrapped to (-180, 180]."""
    return (float(a) + 180.0) % 360.0 - 180.0


def _f(s):
    """A float from a CSV cell, or None when the cell is empty."""
    return None if s in ("", None) else float(s)


def read_run(folder):
    """(perception rows, episode arrays) of one run folder. Rows are dicts with the parsed fields; the episode arrays are sorted by time."""
    folder = Path(folder)
    with open(folder / "perception_log.csv", newline="") as f:
        rows = []
        for r in csv.DictReader(f):
            status = r["status"]
            if status == "absent":
                rows.append({"t": float(r["sim_time_s"]), "status": status, "held": False})
                continue
            rows.append({"t": float(r["sim_time_s"]), "status": status, "held": r["held"] == "True",
                         "est": np.array([_f(r["beaker_est_x_m"]), _f(r["beaker_est_y_m"]), _f(r["beaker_est_z_m"])], float),
                         "sigma": _f(r["beaker_sigma_m"]), "n": int(float(r["beaker_sightings"])),
                         "moved": r["beaker_moved_flag"] or ""})
    with open(folder / "episode_log.csv", newline="") as f:
        el = list(csv.DictReader(f))
    ep = {"t": np.array([float(r["sim_time"]) for r in el]),
          "phase": [r["phase"] for r in el],
          "x": np.array([float(r["base_x"]) for r in el]),
          "y": np.array([float(r["base_y"]) for r in el]),
          "yaw": np.unwrap(np.deg2rad([float(r["base_yaw_deg"]) for r in el]))}
    return rows, ep


def _pose_at(ep, t):
    """(x, y, yaw in degrees) of the logged base at time t (linear interpolation; the logged rows are about 0.1 s apart)."""
    return (float(np.interp(t, ep["t"], ep["x"])), float(np.interp(t, ep["t"], ep["y"])), math.degrees(float(np.interp(t, ep["t"], ep["yaw"]))))


def _phase_at(ep, t):
    """The episode phase label of the last logged row at or before time t."""
    k = int(np.searchsorted(ep["t"], t, side="right")) - 1
    return ep["phase"][max(k, 0)]


def run_records(folder):
    """Every update and birth of one run, with the fields listed in the module docstring. Each record is a dict; 'kind' is 'update' or 'birth'."""
    rows, ep = read_run(folder)
    redraw_move = float(PERCEPTION_CFG["redraw_move_m"])
    redraw_angle = float(PERCEPTION_CFG["redraw_angle_deg"])
    records = []
    prev = None          # the last present, not-held state: t, est, sigma, n, pose
    used_vp = []         # the viewpoints the fusion would have used (x, y, yaw deg), new ones only
    for r in rows:
        if r["status"] == "absent":
            prev = None
            continue
        if r["held"]:
            continue
        x, y, yaw = _pose_at(ep, r["t"])
        phase = _phase_at(ep, r["t"])
        in_window = DRIVE_RE.search(phase) is not None
        if prev is None:                                                   # the beaker's first row
            used_vp.append((x, y, yaw))
            records.append({"kind": "birth", "t": r["t"], "phase": phase, "in_window": in_window, "k": r["n"], "sigma_before": None,
                            "sigma_after": r["sigma"], "shrink_pct": None, "shift_mm": None, "base_moved_m": None, "heading_deg": None,
                            "dist_m": math.hypot(r["est"][0] - x, r["est"][1] - y), "bearing_deg": _bearing(r["est"], x, y, yaw),
                            "new_vp": True, "moved": r["moved"], "status": r["status"]})
            prev = {"t": r["t"], "est": r["est"], "sigma": r["sigma"], "n": r["n"], "moved": r["moved"], "pose": (x, y, yaw)}
            continue
        changed = (r["n"] - prev["n"]) > 0 or float(np.linalg.norm(r["est"] - prev["est"])) > 1e-9 or abs(r["sigma"] - prev["sigma"]) > 1e-9
        if not changed:
            continue
        px, py, pyaw = prev["pose"]
        same = [v for v in used_vp if math.hypot(x - v[0], y - v[1]) <= redraw_move and abs(_wrap_deg(yaw - v[2])) <= redraw_angle]
        new_vp = not same
        if new_vp:
            used_vp.append((x, y, yaw))
        shift = float(np.linalg.norm(r["est"] - prev["est"]))
        records.append({"kind": "update", "t": r["t"], "phase": phase, "in_window": in_window, "k": r["n"] - prev["n"],
                        "sigma_before": prev["sigma"], "sigma_after": r["sigma"],
                        "shrink_pct": 100.0 * (prev["sigma"] - r["sigma"]) / prev["sigma"],
                        "shift_mm": 1000.0 * shift,
                        "state_changed": shift > 1e-9 or abs(r["sigma"] - prev["sigma"]) > 1e-9,   # the estimate or sigma moved (a sighting from a used viewpoint does neither)
                        "moved_event": r["moved"] != prev["moved"],                                  # the moved flag was set or cleared by this update
                        "base_moved_m": math.hypot(x - px, y - py), "heading_deg": _wrap_deg(yaw - pyaw),
                        "dist_m": math.hypot(r["est"][0] - x, r["est"][1] - y), "bearing_deg": _bearing(r["est"], x, y, yaw),
                        "new_vp": new_vp, "moved": r["moved"], "status": r["status"]})
        prev = {"t": r["t"], "est": r["est"], "sigma": r["sigma"], "n": r["n"], "moved": r["moved"], "pose": (x, y, yaw)}
    return records


def _bearing(est, x, y, yaw_deg):
    """The beaker's bearing from the base, in degrees relative to the heading (0 = straight ahead, positive = to the left)."""
    return _wrap_deg(math.degrees(math.atan2(est[1] - y, est[0] - x)) - yaw_deg)


def _stats(v):
    """(median, p90, max) of a list of numbers, or (nan, nan, nan) when empty."""
    if not v:
        return (float("nan"),) * 3
    a = np.asarray(v, float)
    return float(np.median(a)), float(np.percentile(a, 90)), float(np.max(a))


def _fmt(x, nd=1):
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"


def triggers(updates):
    """Counts of the in-window updates that each trigger fires on (see the thresholds table)."""
    out = {}
    for T in THRESHOLDS_MM:
        out[f"shift > {T:g} mm"] = sum(1 for u in updates if u["shift_mm"] > T)
    for S in SHRINK_PCT:
        out[f"sigma shrink >= {S:g} %"] = sum(1 for u in updates if u["shrink_pct"] >= S)
    out["sigma shrank at all (threshold 0)"] = sum(1 for u in updates if u["shrink_pct"] > 0)
    for T in THRESHOLDS_MM:
        out[f"shrank at all OR shift > {T:g} mm"] = sum(1 for u in updates if u["shrink_pct"] > 0 or u["shift_mm"] > T)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("runs", nargs="+", help="run folders (each holds perception_log.csv and episode_log.csv)")
    ap.add_argument("--csv", default=None, help="write every record of every run to this CSV file")
    ap.add_argument("--list", action="store_true", help="print the per-update rows and the births")
    args = ap.parse_args()

    per_run = []
    all_rec = []
    for folder in args.runs:
        recs = run_records(folder)
        name = Path(folder).name
        win = [r for r in recs if r["in_window"]]
        ups = [r for r in win if r["kind"] == "update"]
        changing = [u for u in ups if u["state_changed"]]
        births = [r for r in win if r["kind"] == "birth"]
        early = [r for r in recs if r["kind"] == "birth" and not r["in_window"]]
        per_run.append({"name": name, "folder": folder, "ups": ups, "changing": changing, "births": births, "early": early, "recs": recs})
        all_rec += [dict(r, run=name) for r in recs]

    print(f"Redraw thresholds (PERCEPTION_CFG): {PERCEPTION_CFG['redraw_move_m']} m, {PERCEPTION_CFG['redraw_angle_deg']} deg. "
          f"Shift is the 3-D estimate change; shrink is 100 x (sigma before - after) / before. "
          f"A 'sighting update' is any log row where the claimed sightings went up; a 'changing update' also moved the estimate or sigma.\n")
    print("## Per run (DRIVE and CREEP_IN only)\n")
    print("| run | sighting updates | changing updates | sigma shrank (= new viewpoint in the fusion) | moved events | births before the drive | shift mm med / p90 / max (changing) | "
          "shrink % med / p90 / max (changing) | sigma mm before to after, med (changing) |")
    print("|---|---|---|---|---|---|---|---|---|")
    for p in per_run:
        ch = p["changing"]
        sm = _stats([u["shift_mm"] for u in ch])
        kr = _stats([u["shrink_pct"] for u in ch])
        sb = _stats([1000 * u["sigma_before"] for u in ch])[0]
        sa = _stats([1000 * u["sigma_after"] for u in ch])[0]
        print(f"| {p['name']} | {len(p['ups'])} | {len(ch)} | {sum(u['shrink_pct'] > 0 for u in p['ups'])} | "
              f"{sum(u['moved_event'] for u in p['ups'])} | {len(p['early'])} | {_fmt(sm[0])} / {_fmt(sm[1])} / {_fmt(sm[2])} | "
              f"{_fmt(kr[0])} / {_fmt(kr[1])} / {_fmt(kr[2])} | {_fmt(sb)} to {_fmt(sa)} |")

    pooled = [u for p in per_run for u in p["changing"]]
    counts_all = [len(p["ups"]) for p in per_run]
    counts_ch = [len(p["changing"]) for p in per_run]
    print(f"\n## Pooled over {len(per_run)} run(s): {len(pooled)} changing updates\n")
    if per_run:
        print(f"Sighting updates per drive-in: median {np.median(counts_all):.1f}, range {min(counts_all)} to {max(counts_all)}.")
        print(f"Changing updates per drive-in: median {np.median(counts_ch):.1f}, range {min(counts_ch)} to {max(counts_ch)}.")
    sm = _stats([u["shift_mm"] for u in pooled])
    kr = _stats([u["shrink_pct"] for u in pooled])
    print(f"Estimate shift (mm), changing updates: median {_fmt(sm[0])}, p90 {_fmt(sm[1])}, max {_fmt(sm[2])}.")
    print(f"Sigma shrink (%), changing updates (a moved event can grow sigma: negative): median {_fmt(kr[0])}, p90 {_fmt(kr[1])}, max {_fmt(kr[2])}.")
    mismatch = sum(1 for u in pooled if (u["shrink_pct"] > 0) != u["new_vp"])
    print(f"Check of the base-pose viewpoint test (approximate, not used for any count): it disagrees with the fusion's sigma shrink on "
          f"{mismatch} of {len(pooled)} changing updates. The log has no camera pose and the newborn's viewpoints are unlogged (a moved event hands them over).")

    print("\n## Thresholds: changing updates that would trigger the fast check, per drive-in\n")
    print("| trigger | median | range (min to max) | per run |")
    print("|---|---|---|---|")
    keys = list(triggers([]).keys())
    table = {k: [] for k in keys}
    for p in per_run:
        t = triggers(p["changing"])
        for k in keys:
            table[k].append(t[k])
    for k in keys:
        v = table[k]
        med = f"{np.median(v):.1f}" if v else "-"
        rng = f"{min(v)} to {max(v)}" if v else "-"
        print(f"| {k} | {med} | {rng} | {', '.join(str(x) for x in v)} |")

    print("\n## Births (the beaker's first row; all phases)\n")
    print("| run | t (s) | phase | sigma (mm) | distance from base (m) | bearing (deg) | in drive |")
    print("|---|---|---|---|---|---|---|")
    for p in per_run:
        for b in [r for r in p["recs"] if r["kind"] == "birth"]:
            print(f"| {p['name']} | {b['t']:.1f} | {b['phase'].split('NAV: ')[-1].split(' [')[0]} | {1000 * b['sigma_after']:.1f} | "
                  f"{b['dist_m']:.3f} | {b['bearing_deg']:.1f} | {'yes' if b['in_window'] else 'no'} |")

    if args.list:
        for p in per_run:
            print(f"\n### {p['name']}: sighting updates in DRIVE and CREEP_IN\n")
            print("| t (s) | phase | added | sigma before to after (mm) | shrink % | shift (mm) | base moved (m) | heading (deg) | "
                  "camera-beaker dist (m) | bearing (deg) | new vp | moved event |")
            print("|---|---|---|---|---|---|---|---|---|---|---|---|")
            for u in p["ups"]:
                print(f"| {u['t']:.1f} | {u['phase'].split('NAV: ')[-1].split(' [')[0]} | {u['k']} | "
                      f"{1000 * u['sigma_before']:.1f} to {1000 * u['sigma_after']:.1f} | {u['shrink_pct']:.1f} | {u['shift_mm']:.2f} | "
                      f"{u['base_moved_m']:.3f} | {u['heading_deg']:.1f} | {u['dist_m']:.3f} | {u['bearing_deg']:.1f} | "
                      f"{'yes' if u['new_vp'] else 'no'} | {'yes' if u['moved_event'] else '-'} |")

    if args.csv:
        cols = ["run", "kind", "t", "phase", "in_window", "k", "sigma_before", "sigma_after", "shrink_pct", "shift_mm", "state_changed",
                "moved_event", "base_moved_m", "heading_deg", "dist_m", "bearing_deg", "new_vp", "moved", "status"]
        tmp = f"{args.csv}.tmp"
        with open(tmp, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
            w.writeheader()
            for r in all_rec:
                w.writerow(r)
        Path(tmp).replace(args.csv)


if __name__ == "__main__":
    main()
