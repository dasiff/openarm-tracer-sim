"""Scratch runner for the point-4 loosening experiments (steps 1-3). Writes scratch/loosen_results.json as it goes."""
import json, math, os, sys
sys.path.insert(0, "scratch")
import numpy as np
from openpyxl import load_workbook
from loosen_lib import *
from src.grasp_rules import make_constraint

OUT = "scratch/loosen_results.json"
R_out = {}
def save():
    tmp = OUT + ".tmp"; json.dump(R_out, open(tmp, "w"), indent=1, default=float); os.replace(tmp, OUT)

fc, pts, nonplace = build()
remember_bounds(fc)
T = fc.to_torso(STANCE, np.array([p["p"] for p in nonplace], float))
S0 = starts25(fc)
pt4 = nonplace[4]
tp4, R_skill = fc._pose_target(STANCE, pt4, T[4], 0.0)
assert pt4["path"] == "over"
print("points", [(i, p["path"]) for i, p in enumerate(nonplace)], flush=True)

# ---- STEP 1: joint margin at point 4
R_out["step1"] = []
chosen_margin = None
for m_deg in (10, 7, 5, 3, 0):
    set_margin(fc, m_deg)
    Q, e, a, conv = solve_pose(fc, tp4, R_skill, S0)
    adm = np.zeros(len(Q), bool)
    if conv.any():
        adm[conv] = fc._admissible(STANCE, Q[conv], None, False)
    row = {"margin_deg": m_deg, "starts": len(S0)}
    row["off_converged"] = int(conv.sum()); row["off_best_err_mm"] = float(e.min()); row["off_best_ang_deg"] = float(a[np.argmin(e)])
    row["on_converged"] = int((conv & adm).sum())
    if conv.any():
        best = int(np.nonzero(conv)[0][np.argmin(e[conv])])
        row["off_best_q_deg"] = [round(math.degrees(v), 2) for v in Q[best]]
        row["off_best_joints"] = joint_report(fc, Q[best], m_deg)
    bi = int(np.argmin(e)); row["off_min_err_q_joints"] = joint_report(fc, Q[bi], m_deg)
    if conv.any() and not (conv & adm).any():
        row["contacts_of_best_off"] = pairs_within(fc, Q[best])
    if (conv & adm).any() and chosen_margin is None:
        chosen_margin = m_deg
    R_out["step1"].append(row); save()
    print("STEP1", row["margin_deg"], "off", row["off_converged"], "on", row["on_converged"], "best err", round(row["off_best_err_mm"],1), "ang", round(row["off_best_ang_deg"],1), flush=True)
restore_margin(fc)
R_out["step1_variant_margin_for_step3"] = chosen_margin
save()

# ---- STEP 2: approach direction at point 4 (margin 10), collisions ON
set_margin(fc, 10)
def rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
R_out["step2"] = []
conv_yaws = []
for yaw in range(0, 360, 5):
    R = rz(yaw) @ R_skill
    Q, e, a, conv = solve_pose(fc, tp4, R, S0)
    adm = np.zeros(len(Q), bool)
    if conv.any():
        adm[conv] = fc._admissible(STANCE, Q[conv], None, False)
    ok = bool((conv & adm).any())
    k = int(math.floor((yaw + 15.0) / 30.0)) % 12
    R_out["step2"].append({"yaw_deg": yaw, "converged_on": ok, "bin_by_centre_window": k, "best_err_mm": float(e.min()), "best_ang_deg": float(a[np.argmin(e)]),
                           "conv_off": int(conv.sum())})
    if ok:
        conv_yaws.append(yaw)
    print("STEP2 yaw", yaw, "ON" if ok else "--", round(float(e.min()),1), round(float(a[np.argmin(e)]),1), flush=True)
save()
R_out["step2_converging_yaws"] = conv_yaws
# grasp points 0..3 with the same direction (margin 10, collisions ON)
R_out["step2_grasp_check"] = []
for yaw in conv_yaws:
    R = rz(yaw) @ R_skill
    row = {"yaw_deg": yaw, "points": []}
    for i in range(4):
        Q, e, a, conv = solve_pose(fc, T[i], R, S0)
        adm = np.zeros(len(Q), bool)
        if conv.any():
            adm[conv] = fc._admissible(STANCE, Q[conv], None, False)
        row["points"].append({"index": i, "converged_on": bool((conv & adm).any()), "best_err_mm": float(e.min()), "best_ang_deg": float(a[np.argmin(e)])})
    R_out["step2_grasp_check"].append(row); save()
    print("STEP2 grasp", yaw, [p["converged_on"] for p in row["points"]], flush=True)

# ---- STEP 3: 49 geometry-clean stances, arm path test in three variants
wb = load_workbook("docs/reports/reach_inverse_spread_candidates.xlsx", read_only=True)
rows = list(wb["candidates standard"].iter_rows(values_only=True)); hdr = rows[0]; ix = {h: i for i, h in enumerate(hdr)}
sel = []
for r in rows[1:]:
    if r[ix["FULL CHECK passed"]] != "FAIL":
        continue
    geo = [r[ix[k]] for k in hdr if k and k.startswith("margin")]
    if any(v is not None and v < 0 for v in geo):
        continue
    sel.append((float(r[ix["base_x_m"]]), float(r[ix["base_y_m"]]), math.radians(float(r[ix["heading_deg"]])), float(r[ix["pedestal_m"]]), float(r[ix["rank (top 10 = 1..10)"]] or 0)))
R_out["step3_stances"] = len(sel)
print("STEP3 stances", len(sel), flush=True)
stripped = [{k: v for k, v in p.items() if k != "pose"} for p in nonplace]
variant_margin = chosen_margin if chosen_margin is not None else 0
R_out["step3_variant_ii_margin_deg"] = variant_margin
v1, v2, v3 = [], [], []
for (x, y, h, q) in sel:
    st = (x, y, h, q)
    restore_margin(fc)
    r1 = path_test(fc, st, nonplace); v1.append({"stance": [x, y, math.degrees(h), q], **r1})
    set_margin(fc, variant_margin)
    r2 = path_test(fc, st, nonplace); v2.append({"stance": [x, y, math.degrees(h), q], **r2})
    bins = []
    for k in range(12):
        rk = path_test(fc, st, stripped, approach_bin=k); bins.append({"bin": k, **rk})
    v3.append({"stance": [x, y, math.degrees(h), q], "any_bin_passes": any(b["ok"] for b in bins), "bins": bins})
    restore_margin(fc)
    R_out["step3_v1"], R_out["step3_v2"], R_out["step3_v3"] = v1, v2, v3
    save()
    print("STEP3", len(v1), r1.get("ok"), r1.get("stance"), r1.get("point"), "| v2", r2.get("ok"), r2.get("point"), "| v3", any(b["ok"] for b in bins), flush=True)
print("DONE", flush=True)
