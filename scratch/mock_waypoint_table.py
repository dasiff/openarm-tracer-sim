"""Waypoint table of a mock-policy run (scratch/mock_probe.py output): per waypoint the mock targets, the pad's error against the waypoint's planned pose
(the mock's own plan, PLAN_TRACE, read per tick) at the waypoint's end, the time the waypoint ended, and the trim's size (C_p, C_r norms) during it.
HOME is a joint move: its error is the joint error to home_q_left at the end.

    python scratch/mock_waypoint_table.py <mock_probe.csv> [reference mock_probe.csv]

With a reference run (the trim-on run, which completes every waypoint), each waypoint's target is the reference's planned pose at that waypoint's end:
the same waypoints in both runs, so a run that does not finish a waypoint is measured against the same target.
"""
import csv
import sys
import numpy as np

sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
from src.task_config import TASK_CFG  # noqa: E402

HOME = np.asarray(TASK_CFG["home_q_left"], float)
rows = list(csv.DictReader(open(sys.argv[1])))
REF = None
if len(sys.argv) > 2:
    REF = {}
    ref_rows = list(csv.DictReader(open(sys.argv[2])))
    for r in ref_rows:
        k = seg_key_ref = ("pick" if "PICK" in r["phase"] else "place" if "PLACE" in r["phase"] else None)
        if k is None or not r["label"] or r.get("plan_x") in ("", None):
            continue
        REF[(k, r["label"])] = (float(r["plan_x"]), float(r["plan_y"]), float(r["plan_z"]))
F = lambda r, c: float(r[c]) if r.get(c) not in ("", None) else float("nan")


def seg_key(r):
    ph = r["phase"]
    if "PICK" in ph:
        return "pick"
    if "PLACE" in ph:
        return "place"
    return None


# group consecutive rows by (phase group, label); a label run is one waypoint
runs = []
for r in rows:
    k = seg_key(r)
    if k is None or not r["label"]:
        continue
    key = (k, r["label"])
    if runs and runs[-1]["key"] == key:
        runs[-1]["rows"].append(r)
    else:
        runs.append({"key": key, "rows": [r]})

print(f"{'waypoint':16s} {'t_end':>7s}  {'pad err (mm) dx dy dz  |norm|':36s} {'joint err (deg)':>16s}  {'max |C_p| mm':>12s} {'max |C_r| deg':>13s}")
table = []
for run in runs:
    key, rs = run["key"], run["rows"]
    last = rs[-1]
    cp = max(F(r, "C_p_norm_m") for r in rs) * 1000
    cr = np.degrees(max(F(r, "C_r_norm_rad") for r in rs))
    name = f"{key[0]} {key[1]}"
    if key[1] == "HOME":
        q = np.array([F(last, f"q{j}") for j in range(7)])
        jerr = float(np.degrees(np.max(np.abs(q - HOME))))
        pe = "joint move"
        pad_str = f"{'':36s}"
        jstr = f"{jerr:16.2f}"
    else:
        plans = [r for r in rs if r.get("plan_x") not in ("", None)]
        if REF is not None and key in REF:
            tgt = REF[key]
            d = np.array([F(last, "pad_x") - tgt[0], F(last, "pad_y") - tgt[1], F(last, "pad_z") - tgt[2]]) * 1000
            pad_str = f"{d[0]:+7.1f} {d[1]:+7.1f} {d[2]:+7.1f}  {np.linalg.norm(d):7.1f}      "
        elif plans:
            p = plans[-1]
            d = np.array([F(last, "pad_x") - F(p, "plan_x"), F(last, "pad_y") - F(p, "plan_y"), F(last, "pad_z") - F(p, "plan_z")]) * 1000
            pad_str = f"{d[0]:+7.1f} {d[1]:+7.1f} {d[2]:+7.1f}  {np.linalg.norm(d):7.1f}      "
        else:
            pad_str = f"{'(no pose target)':36s}"
        jstr = f"{'-':>16s}"
    print(f"{name:16s} {F(last,'t'):7.2f}  {pad_str} {jstr}  {cp:12.2f} {cr:13.2f}")
    table.append({"name": name, "t_end": F(last, "t")})
