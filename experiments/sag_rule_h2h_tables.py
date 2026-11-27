"""Head-to-head tables for the sag rule switch (SF-139, 2026-11-26): one table per scenario, columns off / nudge / measure.

Analysis only: it reads the saved run files under data/logs/h2h_20261126/ (no MuJoCo, numpy only) and prints markdown.
Definitions used (all "clip" counts are ticks where |C_p| >= 40 mm or |C_r| >= 100 mrad, the hand clip of PICK_PLACE_CFG):
  teleop (item 1): a stop is a reference unchanged for at least 1 s (as stage2_teleop_offset_analysis.pauses_from_ref); the hand error is
     the logged pad error err_m (reference pad minus measured pad), read 0.5, 1 and 2 s after each stop; the mean over the stops.
  held run (item 2): the four points are the first tick of WEIGH (weigh_state set), the first "pick: UP" tick (the weighed mass is mass_kg
     there), the first "place: OPEN" tick (before the ramp-out), and the first "place: LIFT" tick (at release); the hand error against the plan
     is err_m (pad error to the waypoint) over the 5 s after release.
  blocked arm (item 3): the JSON of experiments/sag_blocked_arm.py.
  move and stop (item 4): the hand error is move.npz herr (reference pad minus measured pad), read 0.5, 1 and 2 s after each of the 8 stops
     (schedule.json); mean over the stops and the largest value.
  five poses (item 5): experiments/climb_perturb_diag.py static, JSON (hand error 1 s and 2 s after each stop; target pad minus settled pad).
  bridge off (item 6): policy_stream_test CSV (C_p, C_r per tick) and herr.
  timing (item 7): sag_timing_probe JSON, per call, ms.

    python experiments/sag_rule_h2h_tables.py [--root data/logs/h2h_20261126] [--out PATH.md]
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

CASES = ["off", "nudge", "measure"]
CLIP_POS = 0.04
CLIP_ROT = 0.1


def nrm(v):
    return np.linalg.norm(np.asarray(v, float), axis=-1)


def clip_ticks(cp, cr):
    return int(np.sum((cp >= CLIP_POS * 0.999) | (cr >= CLIP_ROT * 0.999)))


def fmt(x, nd=2):
    if x is None or (isinstance(x, float) and not np.isfinite(x)):
        return "n/a"
    return f"{x:.{nd}f}"


def stops_from_ref(t, ref):
    """Reference unchanged for at least 1 s (finite samples only); the index of each stop (as stage2_teleop_offset_analysis)."""
    finite = np.all(np.isfinite(ref), axis=1)
    changed = np.r_[True, np.any(np.abs(np.diff(ref, axis=0)) > 0, axis=1)] | ~finite
    out = []
    i = 1
    while i < len(t):
        if changed[i - 1] and not changed[i]:
            j = i
            while j < len(t) and not changed[j]:
                j += 1
            if t[min(j, len(t) - 1)] - t[i] >= 1.0 and finite[i]:
                out.append(i)
            i = j
        else:
            i += 1
    return out


def move_stops(t, q, v_move=0.1, v_still=0.02, dwell=1.0):
    """Stops of a move-and-stop run from the measured joints: the end of a move, the first tick after the joint speed (max over joints) has
    fallen below v_still (rad/s) from above v_move, provided it stays below for dwell seconds. The schedule's own stop times are not used
    (they do not match the motion; see the report)."""
    dt = np.diff(t)
    v = np.r_[0.0, np.max(np.abs(np.diff(q, axis=0)), axis=1) / np.where(dt > 0, dt, np.nan)]
    v = np.nan_to_num(v)
    out = []
    moving = False
    for k in range(len(v)):
        if v[k] > v_move:
            moving = True
        elif moving and v[k] < v_still:
            j = k
            end = min(len(t) - 1, np.searchsorted(t, t[k] + dwell))
            if np.all(v[k:end + 1] < v_still):
                out.append(k)
                moving = False
    return out


def teleop(root):
    rows = {}
    for c in CASES:
        z = np.load(root / "s1_teleop" / c / "run.npz", allow_pickle=True)
        t, src, err = z["t"], z["src"], z["err_m"]
        cp, cr = nrm(z["C_p"]), nrm(z["C_r"])
        stops = stops_from_ref(t, src)            # the operator's source target unchanged for 1 s: the out-of-view pause (independent of the correction)
        r = {"stops": len(stops)}
        for dt in (0.5, 1.0, 2.0):
            vals = []
            for k in stops:
                k1 = int(np.searchsorted(t, t[k] + dt))
                if k1 < len(t) and np.all(np.isfinite(err[k1])):
                    vals.append(1e3 * float(nrm(err[k1])))
            r[f"e{dt}"] = float(np.mean(vals)) if vals else None
        r["maxCp"] = 1e3 * float(cp.max())
        r["maxCr"] = 1e3 * float(cr.max())
        r["clip"] = clip_ticks(cp, cr)
        rows[c] = r
    return rows


def held(root):
    rows = {}
    for ph in ["normal", "perturbed"]:
        for c in CASES:
            if c == "measure":
                d = root / "verify" / f"held_{ph}_measure"          # the post-switch measure runs (bit-identical to the pre-switch runs)
            else:
                d = root / "s2_held" / f"{ph}_{c}"
            info = {}
            try:
                info = json.loads((d / "run" / "run_info.json").read_text())
            except OSError:
                pass
            rd = list(csv.DictReader(open(d / "run" / "liftoff_ticks.csv")))

            def col(name):
                return np.array([float(r[name]) if r.get(name, "") not in ("", None) else np.nan for r in rd])
            t = col("t_sim")
            cp = nrm(np.c_[col("C_p_x"), col("C_p_y"), col("C_p_z")])
            cr = nrm(np.c_[col("C_r_x"), col("C_r_y"), col("C_r_z")])
            mass = col("mass_kg")
            labels = [r["label"] for r in rd]
            states = [r["weigh_state"] for r in rd]
            frozen = [r["frozen"] for r in rd]
            k_w0 = next((i for i, s in enumerate(states) if s.strip()), None)
            k_up = next((i for i, lab in enumerate(labels) if lab == "pick: UP"), None)
            k_ro = next((i for i, lab in enumerate(labels) if lab == "place: OPEN"), None)
            k_rel = next((i for i, lab in enumerate(labels) if lab == "place: LIFT"), None)
            pts = {}
            for name, k in [("before_weigh", k_w0), ("end_weigh", k_up), ("before_rampout", k_ro), ("at_release", k_rel)]:
                if k is None:
                    pts[name] = None
                else:
                    pts[name] = {"t": float(t[k]), "cp": 1e3 * float(cp[k]), "cr": 1e3 * float(cr[k]), "frozen": frozen[k]}
            r = {"outcome": info.get("outcome", "n/a"), "weighed_kg": float(mass[k_up]) if k_up is not None else None,
                 "pts": pts, "maxCp": 1e3 * float(np.nanmax(cp)), "maxCr": 1e3 * float(np.nanmax(cr)), "clip": clip_ticks(cp, cr)}
            if k_rel is not None:
                win = (t >= t[k_rel]) & (t <= t[k_rel] + 5.0)
                e = col("err_m")[win]
                ro = col("rot_err_deg")[win]
                r["post5_err_mean_mm"] = 1e3 * float(np.nanmean(e)) if np.any(np.isfinite(e)) else None
                r["post5_err_max_mm"] = 1e3 * float(np.nanmax(e)) if np.any(np.isfinite(e)) else None
                r["post5_rot_max_deg"] = float(np.nanmax(ro)) if np.any(np.isfinite(ro)) else None
            rows[(ph, c)] = r
    return rows


def blocked(root):
    rows = {}
    for kind in ["unreach", "zeromean"]:
        for c in CASES:
            p = root / "s3_blocked" / c / f"{kind}.json"
            rows[(kind, c)] = json.loads(p.read_text()) if p.exists() else None
    return rows


def move(root):
    rows = {}
    for ph in ["normal", "perturbed"]:
        for sp in ["0.1", "0.25", "0.5"]:
            for c in CASES:
                d = root / "s4_move" / f"{ph}_v{sp}_{c}"
                mv = np.load(d / "move.npz")
                ca = np.load(d / "calls.npz", allow_pickle=True)
                t = mv["t"]
                he = 1e3 * nrm(mv["herr"])
                stops = move_stops(t, mv["q"])
                errs = {0.5: [], 1.0: [], 2.0: []}
                for k0 in stops:
                    for dt in errs:
                        k = int(np.searchsorted(t, t[k0] + dt))
                        if k < len(t) and np.isfinite(he[k]):
                            errs[dt].append(float(he[k]))
                cp, cr = nrm(ca["left_C_p"]), nrm(ca["left_C_r"])
                rows[(ph, sp, c)] = {"e0.5": np.mean(errs[0.5]), "e1.0": np.mean(errs[1.0]), "e2.0": np.mean(errs[2.0]),
                                     "e2.0max": np.max(errs[2.0]), "maxCp": 1e3 * float(cp.max()), "clip": clip_ticks(cp, cr)}
    return rows


def static(root):
    rows = {}
    for c in CASES:
        p = root / "s5_static" / c / "static.json"
        rows[c] = json.loads(p.read_text()) if p.exists() else None
    return rows


def bridge_off(root):
    rows = {}
    for v in ["B", "D"]:
        for c in ["nudge", "measure"]:
            d = root / "s6_bridge_off" / f"{v}_{c}"
            csvp = next(d.glob("*_hold6.csv"), None)
            if csvp is None:
                rows[(v, c)] = None
                continue
            rd = list(csv.DictReader(open(csvp)))
            cp = nrm(np.array([[float(r["Cp_x"]), float(r["Cp_y"]), float(r["Cp_z"])] for r in rd]))
            cr = nrm(np.array([[float(r["Cr_x"]), float(r["Cr_y"]), float(r["Cr_z"])] for r in rd]))
            tt = np.array([float(r["t"]) for r in rd])
            herr = nrm(np.array([[float(r["herr_x"]), float(r["herr_y"]), float(r["herr_z"])] for r in rd]))
            last2 = tt >= tt[-1] - 2.0
            rows[(v, c)] = {"maxCp": 1e3 * float(cp.max()), "maxCr": 1e3 * float(cr.max()), "clip": clip_ticks(cp, cr),
                            "herr_last2_mm": 1e3 * float(herr[last2].mean()), "herr_max_mm": 1e3 * float(herr.max())}
    return rows


def timing(root):
    rows = {}
    for c in CASES:
        p = next((root / "s7_timing" / c).glob("*timing.json"), None)
        rows[c] = json.loads(p.read_text()) if p is not None else None
    return rows


def build(root):
    out = []
    w = out.append

    T = teleop(root)
    w("### 1. Teleop (synthetic operator), correction off / nudge / measure, bridge on")
    w("")
    w("| | off | nudge | measure |")
    w("|---|---|---|---|")
    w("| stops (reference unchanged 1 s or more) | " + " | ".join(str(T[c]["stops"]) for c in CASES) + " |")
    for dt in (0.5, 1.0, 2.0):
        w(f"| hand error {dt} s after the stop (mm, mean over stops) | " + " | ".join(fmt(T[c][f"e{dt}"], 1) for c in CASES) + " |")
    w("| largest correction, |C_p| (mm) | " + " | ".join(fmt(T[c]["maxCp"], 1) for c in CASES) + " |")
    w("| largest correction, |C_r| (mrad) | " + " | ".join(fmt(T[c]["maxCr"], 1) for c in CASES) + " |")
    w("| clip ticks (40 mm or 100 mrad) | " + " | ".join(str(T[c]["clip"]) for c in CASES) + " |")
    w("")

    H = held(root)
    for ph, title in [("normal", "normal physics"), ("perturbed", "deliberate mass error")]:
        w(f"### 2. Held run, {title} (bridge on), off / nudge / measure")
        w("")
        w("| | off | nudge | measure |")
        w("|---|---|---|---|")
        w("| outcome | " + " | ".join(H[(ph, c)]["outcome"] for c in CASES) + " |")
        w("| weighed mass (kg) | " + " | ".join(fmt(H[(ph, c)]["weighed_kg"], 4) for c in CASES) + " |")
        for name, label in [("before_weigh", "before weighing"), ("end_weigh", "end of weighing"), ("before_rampout", "before ramp-out"),
                            ("at_release", "at release")]:
            cells = []
            for c in CASES:
                p = H[(ph, c)]["pts"][name]
                cells.append("n/a" if p is None else f"t {p['t']:.2f} s, |C_p| {p['cp']:.2f} mm, |C_r| {p['cr']:.2f} mrad" + (" (frozen)" if p["frozen"] not in ("", "0", "False") else ""))
            w(f"| correction, {label} | " + " | ".join(cells) + " |")
        w("| largest correction, |C_p| (mm) / |C_r| (mrad) | " + " | ".join(f"{H[(ph, c)]['maxCp']:.2f} / {H[(ph, c)]['maxCr']:.2f}" for c in CASES) + " |")
        w("| clip ticks | " + " | ".join(str(H[(ph, c)]["clip"]) for c in CASES) + " |")
        w("| hand error vs plan, 5 s after release: mean / max (mm) | " + " | ".join(
            "n/a" if H[(ph, c)].get("post5_err_mean_mm") is None else f"{H[(ph, c)]['post5_err_mean_mm']:.2f} / {H[(ph, c)]['post5_err_max_mm']:.2f}" for c in CASES) + " |")
        w("")

    B = blocked(root)
    w("### 3. Blocked arm: held still with the unreachable target (10 s), then released (10 s); zero-mean control (10 s held)")
    w("")
    w("| | off | nudge | measure |")
    w("|---|---|---|---|")
    def bcell(kind, c, key, nd=2):
        j = B[(kind, c)]
        return "n/a" if j is None or key not in j else fmt(j[key], nd)
    w("| unreachable: |C_p| at end of hold (mm) | " + " | ".join(bcell("unreach", c, "hold_cp_end_mm") for c in CASES) + " |")
    w("| unreachable: |C_r| at end of hold (mrad) | " + " | ".join(bcell("unreach", c, "hold_cr_end_mrad") for c in CASES) + " |")
    w("| unreachable: largest |C_p| during hold (mm) | " + " | ".join(bcell("unreach", c, "hold_max_cp_mm") for c in CASES) + " |")
    w("| unreachable: grows in the last 2 s of the hold | " + " | ".join(
        "n/a" if B[("unreach", c)] is None or "hold_grows_in_last_2s" not in B[("unreach", c)] else str(B[("unreach", c)]["hold_grows_in_last_2s"]) for c in CASES) + " |")
    w("| unreachable: clip ticks during hold | " + " | ".join(bcell("unreach", c, "hold_clip_ticks", 0) for c in CASES) + " |")
    w("| release: target move (mm) | " + " | ".join(bcell("unreach", c, "release_target_move_mm") for c in CASES) + " |")
    w("| release: overshoot past the target (mm) | " + " | ".join(bcell("unreach", c, "release_overshoot_mm") for c in CASES) + " |")
    w("| release: time more than 1 mm past the target (s) | " + " | ".join(bcell("unreach", c, "release_time_over_1mm_s") for c in CASES) + " |")
    w("| release: largest hand error (mm) | " + " | ".join(bcell("unreach", c, "release_err_max_mm") for c in CASES) + " |")
    w("| release: largest |C_p| after release (mm) | " + " | ".join(bcell("unreach", c, "release_cp_max_mm") for c in CASES) + " |")
    w("| release: clip ticks | " + " | ".join(bcell("unreach", c, "release_clip_ticks", 0) for c in CASES) + " |")
    w("| zero-mean control: largest |C_p| (mm) / |C_r| (mrad) | " + " | ".join(
        "n/a" if B[("zeromean", c)] is None else f"{B[('zeromean', c)]['hold_max_cp_mm']:.2f} / {B[('zeromean', c)]['hold_max_cr_mrad']:.2f}" for c in CASES) + " |")
    w("| zero-mean control: grows in the last 2 s | " + " | ".join(
        "n/a" if B[("zeromean", c)] is None or "hold_grows_in_last_2s" not in B[("zeromean", c)] else str(B[("zeromean", c)]["hold_grows_in_last_2s"]) for c in CASES) + " |")
    w("")

    M = move(root)
    for ph, title in [("normal", "normal physics"), ("perturbed", "deliberate mass error")]:
        w(f"### 4. Controlled move and stop, joints 1 to 4, {title} (bridge on): hand error after each stop (mm, mean over the 8 stops; max in brackets for 2 s)")
        w("")
        w("| speed (rad/s) | off: 0.5 / 1 / 2 s | nudge: 0.5 / 1 / 2 s | measure: 0.5 / 1 / 2 s | off: largest \\|C_p\\| | nudge | measure |")
        w("|---|---|---|---|---|---|---|")
        for sp in ["0.1", "0.25", "0.5"]:
            cells = []
            cp_cells = []
            for c in CASES:
                m = M[(ph, sp, c)]
                cells.append(f"{m['e0.5']:.2f} / {m['e1.0']:.2f} / {m['e2.0']:.2f} ({m['e2.0max']:.2f})")
                cp_cells.append(f"{m['maxCp']:.2f}")
            w(f"| {sp} | " + " | ".join(cells) + " | " + " | ".join(cp_cells) + " |")
        w("")
        w("Clip ticks (40 mm or 100 mrad): " + "; ".join(f"{sp} rad/s: off {M[(ph, sp, 'off')]['clip']}, nudge {M[(ph, sp, 'nudge')]['clip']}, measure {M[(ph, sp, 'measure')]['clip']}" for sp in ["0.1", "0.25", "0.5"]) + ".")
        w("")

    S = static(root)
    w("### 5. Five poses with the mass error (static holds): hand error 1 s and 2 s after each stop (mm)")
    w("")
    if S["measure"] is not None:
        names = [p["name"] for p in S["measure"]["poses"]]
    else:
        names = []
    w("| pose | 1 s: off | 1 s: nudge | 1 s: measure | 2 s: off | 2 s: nudge | 2 s: measure |")
    w("|---|---|---|---|---|---|---|")
    for i, nm in enumerate(names):
        cells1 = []
        cells2 = []
        for c in CASES:
            s = S[c]
            if s is None:
                cells1.append("n/a")
                cells2.append("n/a")
                continue
            p = s["poses"][i]
            cells1.append(f"{p['hand_1s_mm']:.2f}")
            cells2.append(f"{p['hand_2s_mm']:.2f}")
        w(f"| {nm} | " + " | ".join(cells1) + " | " + " | ".join(cells2) + " |")
    w("| peak |C_p| over the holds (mm) | " + " | ".join("n/a" if S[c] is None else f"{S[c]['peak_C_p_mm']:.2f}" for c in CASES) + " | | | |")
    w("| ticks at the 40 mm clip | " + " | ".join("n/a" if S[c] is None else str(S[c]["ticks_at_clip"]) for c in CASES) + " | | | |")
    w("")

    BO = bridge_off(root)
    w("### 6. Bridge OFF, report only: policy B and D, seed 1, mass error, 6 s hold (no off column: correction off is not part of this item)")
    w("")
    w("| | B nudge | B measure | D nudge | D measure |")
    w("|---|---|---|---|---|")
    def ocell(v, c, key, nd=2):
        r = BO[(v, c)]
        return "n/a" if r is None else fmt(r[key], nd)
    w("| largest |C_p| (mm) | " + " | ".join(ocell(v, c, "maxCp") for v in ["B", "D"] for c in ["nudge", "measure"]) + " |")
    w("| largest |C_r| (mrad) | " + " | ".join(ocell(v, c, "maxCr") for v in ["B", "D"] for c in ["nudge", "measure"]) + " |")
    w("| clip ticks (40 mm or 100 mrad) | " + " | ".join(ocell(v, c, "clip", 0) for v in ["B", "D"] for c in ["nudge", "measure"]) + " |")
    w("| hand error, last 2 s (mm) | " + " | ".join(ocell(v, c, "herr_last2_mm") for v in ["B", "D"] for c in ["nudge", "measure"]) + " |")
    w("")

    TM = timing(root)
    w("### 7. Timing per tick (policy B seed 1, mass error, 6 s hold; the probe wraps the layer and the bridge, ms per call)")
    w("")
    w("| | off | nudge | measure |")
    w("|---|---|---|---|")
    def tcell(c, key, stat):
        j = TM[c]
        return "n/a" if j is None else fmt(j[key][stat], 4)
    w("| sag layer, mean (ms) | " + " | ".join(tcell(c, "sag_layer_call_ms", "mean") for c in CASES) + " |")
    w("| sag layer, 99th percentile (ms) | " + " | ".join(tcell(c, "sag_layer_call_ms", "p99") for c in CASES) + " |")
    w("| sag layer, calls | " + " | ".join("n/a" if TM[c] is None else str(TM[c]["sag_layer_call_ms"]["n"]) for c in CASES) + " |")
    w("| bridge, mean (ms) | " + " | ".join(tcell(c, "bridge_call_ms", "mean") for c in CASES) + " |")
    w("| bridge, 99th percentile (ms) | " + " | ".join(tcell(c, "bridge_call_ms", "p99") for c in CASES) + " |")
    w("")
    return "\n".join(out) + "\n"


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="data/logs/h2h_20261126")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    text = build(Path(a.root))
    if a.out:
        Path(a.out).write_text(text)
    print(text)


if __name__ == "__main__":
    main(sys.argv[1:])
