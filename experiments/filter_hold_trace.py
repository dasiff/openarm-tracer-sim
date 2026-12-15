"""Item 4a (Dec 14 run): which part of the safety filter holds the arm during PLACE OVER, traced per control tick.

Follow-up of docs/reports/20261213_1119_arm_lag_diagnosis.md and 20261213_2330_cross_arm_push.md. One pipeline episode per run
(the arm-lag episode, same seed, same script path), with wrappers installed in THIS process only. Nothing in src/ or config is changed:
the wrappers replace class methods at run time, read the values the layer computes, and pass the layer's own results through unchanged
(except --no-lookahead, the what-if, which replaces the look-ahead check with "no stop, no speed limit").

Run (pipeline episode: CAP_GB=6, alone; see experiments/run_capped.sh):
    CAP_GB=6 bash experiments/run_capped.sh <log> python experiments/filter_hold_trace.py --seed 1 --out data/logs/filter_hold/<stamp>_seed1
    ... --no-lookahead          the what-if: braking look-ahead OFF (the check returns no stop and no speed limit; the ramp, the hand cap,
                                the hard clamp and the resolver still act)
Compare with the original recording (tick by tick, joint columns):
    python experiments/filter_hold_trace.py --compare <original folder> <new folder>
Analysis of a written run (no simulator):
    python experiments/filter_hold_trace.py --analyze <new folder>

Per control tick, <out>/filter_trace.csv (one row per safety-filter call; the arm columns are L and R):
    t, status (resolver: PASS, STEP_SHORTENED, KONG_PUSH or HOLD), hold_reason, methods (the resolver's push categories),
    pushed (pairs pushed by the gap rule's sweeps), worst_pair (pair with the largest shortfall at the start, "a|b"),
    worst_gap_m (its gap at the raw command), worst_short_m (its shortfall, the gap rule's push size), sweeps
    per arm X in L, R:
    vs_X    commanded tool speed of the change last -> raw (m/s) = the whole distance to the command over one tick
    dist_X  the tool distance that the ramp's stop cap was asked about (vs x dt, m); nan if the cap was not computed this tick
    stopcap_X the stop cap (m/s): the fastest speed from which the ramp can still stop within dist_X (BrakingLayer._stoppable_speed)
    a0_X    the ramp's acceleration used in that cap (m/s^2)
    rtgt_X  the ramp's target speed after the hand cap, the stop cap and the speed limit (m/s)
    rv0_X, rv1_X  the ramp's speed before and after this tick (m/s)
    speed_X the layer's profile speed after the tick (the "brake_speed" of the filter record, m/s)
    limit_X the look-ahead's speed limit (m/s; inf = none)
    stop_X  the braking stop flag (look-ahead stop or HOLD), hold_X the HOLD trigger, hard_X the measured-overspeed clamp,
    ovr_X   the emergency override (the look-ahead failed)
    lapair_X the closest pair of the look-ahead ("a|b"), lagap_X its gap (m), laroom_X its room to the stop target (m), labrk_X its braking flag
    frac_X  share of the arm's commanded joint step that was sent (1 = not limited by the layer)
    cmd_X   1 when the source command moves this arm (raw differs from last), else 0
    kongv_X speed of the pushed command (the resolver's output, the layer's raw input) since the previous call, m/s at the tool
            (added after the seed 1 run of 20261214_1810: absent from that run's trace)
Also <out>/filter_trace_meta.json (the layer's derived constants: effective acceleration limit, tick, cushion, jerk limit, hand cap).
"""

import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
PROJECT_ROOT = HERE.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

SIDES = ("L", "R")
ARMS = (0, 1)
S = {}          # scratch of the tick in progress (filled by the wrappers, read when the layer returns)
ROWS = []       # one dict per safety-filter call
KONG_PREV = []  # the previous call's resolver output (the layer's input), for the pushed command's speed
META = {}


def install(no_lookahead):
    """Replaces the braking and plug-in methods with wrappers in this process. Every wrapper returns the wrapped result unchanged."""
    from src import safety_filter_plugin as P
    from src.safety_filter import braking as B
    from src.safety_filter import braking_math as BM

    orig_init = P.SafetyFilterPlugin.__init__

    def init(self, *a, **k):
        orig_init(self, *a, **k)
        fs = self.filter_step

        def filter_step(raw, last, state, world_objects, held):
            out = fs(raw, last, state, world_objects, held)
            st = out[1]
            S["status"] = st.status
            S["hold_reason"] = st.hold_reason or ""
            S["methods"] = ",".join(st.methods or ())
            S["pushed"] = int(st.pairs_pushed or 0)
            S["worst_pair"] = "|".join(st.worst_pair) if st.worst_pair else ""
            S["worst_gap"] = float(st.worst_gap) if st.worst_gap is not None else float("nan")
            S["worst_short"] = float(st.worst_shortfall) if st.worst_shortfall is not None else float("nan")
            S["sweeps"] = int(st.rounds or 0)
            return out

        self.filter_step = filter_step

    P.SafetyFilterPlugin.__init__ = init

    orig_process = P.SafetyFilterPlugin.process

    def process(self, arm_targets, holding, current_targets, t=0.0, *a, **k):
        S.clear()
        S["t"] = float(t)
        return orig_process(self, arm_targets, holding, current_targets, t, *a, **k)

    P.SafetyFilterPlugin.process = process

    orig_hard = B.BrakingLayer._hard_arms

    def hard_arms(self, state, last):
        r = orig_hard(self, state, last)
        S["hard"] = np.asarray(r, bool).copy()
        META.setdefault("layer", {"effective_accel_limit": float(self.d["effective_accel_limit"]), "tick_dt_s": float(self.dt),
                                  "tick_cushion_m": float(self.d["tick_cushion_m"]), "jerk_limit_m_s3": float(self.tun["jerk_limit_m_s3"]),
                                  "hand_speed_cap_m_s": float(self.tun["hand_speed_cap_m_s"]),
                                  "stop_speed_m_s": float(self.tun["stop_speed_m_s"])})
        return r

    B.BrakingLayer._hard_arms = hard_arms

    orig_stop = B.BrakingLayer._stoppable_speed

    def stoppable(self, i, dist):
        r = orig_stop(self, i, dist)
        S.setdefault("stopcap", {})[i] = (float(dist), float(r), float(self.a[i]))
        return r

    B.BrakingLayer._stoppable_speed = stoppable

    orig_ramp = BM.JerkRamp.step

    def ramp(self, v, a, v_target):
        r = orig_ramp(self, v, a, v_target)
        S.setdefault("ramp", []).append((float(v), float(a), float(v_target), float(r[0]), float(r[1])))
        return r

    BM.JerkRamp.step = ramp

    if no_lookahead:
        def check_off(self, last, raw, state, obstacle_fn, vel=None):
            self._track_source(np.asarray(raw, float))         # the source bookkeeping stays as in the layer
            self._emergency = np.zeros(2, bool)
            self._braking[:] = False
            self._ceiling[:] = False
            return np.zeros(2, bool), np.full(2, np.inf), [None, None]

        B.BrakingLayer.check = check_off

    orig_bproc = B.BrakingLayer.process

    def bproc(self, last, raw, state, obstacle_fn=None, hold=False, call_dt=None):
        last_a, raw_a = np.asarray(last, float), np.asarray(raw, float)
        vs = np.asarray(self.commanded_speed(last_a, raw_a, state), float)
        S["vs"] = vs
        S["hold"] = np.broadcast_to(np.asarray(hold, bool), (2,)).copy()
        S["ramp"] = []
        S["stopcap"] = {}
        S["hard"] = np.zeros(2, bool)
        out, binfo = orig_bproc(self, last, raw, state, obstacle_fn, hold, call_dt)
        out_a = np.asarray(out, float)
        # the speed of the pushed command (the resolver's output, the input of this layer) from one call to the next, m/s at the tool
        kongv = np.full(2, np.nan)
        if KONG_PREV:
            kongv = np.asarray(self.commanded_speed(KONG_PREV[0], raw_a, state), float)
        KONG_PREV[:] = [raw_a.copy()]
        row = {"t": S.get("t", float("nan")), "status": S.get("status", ""), "hold_reason": S.get("hold_reason", ""),
               "methods": S.get("methods", ""), "pushed": S.get("pushed", 0), "worst_pair": S.get("worst_pair", ""),
               "worst_gap_m": S.get("worst_gap", float("nan")), "worst_short_m": S.get("worst_short", float("nan")),
               "sweeps": S.get("sweeps", 0)}
        la = binfo["lookahead"]
        ramp = S.get("ramp", [])
        for i, X in zip(ARMS, SIDES):
            sc = S.get("stopcap", {}).get(i)
            rp = ramp[i] if i < len(ramp) else (float("nan"),) * 5
            lim = float(binfo["limit"][i]) if binfo["limit"] is not None else float("inf")
            moved = bool(np.any(raw_a[i] != last_a[i]))
            step_n = float(np.linalg.norm(out_a[i] - last_a[i]))
            cmd_n = float(np.linalg.norm(raw_a[i] - last_a[i]))
            info = la[i]
            row.update({
                f"vs_{X}": float(vs[i]),
                f"dist_{X}": sc[0] if sc else float("nan"),
                f"stopcap_{X}": sc[1] if sc else float("nan"),
                f"a0_{X}": sc[2] if sc else float("nan"),
                f"rtgt_{X}": rp[2],
                f"rv0_{X}": rp[0],
                f"rv1_{X}": rp[3],
                f"speed_{X}": float(binfo["speed"][i]),
                f"limit_{X}": lim,
                f"stop_{X}": int(bool(binfo["stop"][i])),
                f"hold_{X}": int(bool(S["hold"][i])),
                f"hard_{X}": int(bool(S["hard"][i])),
                f"ovr_{X}": int(bool(binfo["override"][i])),
                f"lapair_{X}": info["pair"] if info else "",
                f"lagap_{X}": float(info["gap"]) if info else float("nan"),
                f"laroom_{X}": float(info["room"]) if info else float("nan"),
                f"labrk_{X}": int(bool(info["braking"])) if info else 0,
                f"frac_{X}": (step_n / cmd_n) if cmd_n > 0 else float("nan"),
                f"cmd_{X}": int(moved),
                f"kongv_{X}": float(kongv[i]),
            })
        ROWS.append(row)
        return out, binfo

    B.BrakingLayer.process = bproc


def run_job(args):
    import arm_lag_diagnosis as ald                          # the arm-lag episode job (same tick columns as the original recording)

    install(args.no_lookahead)
    ald_args = argparse.Namespace(seed=args.seed, out=args.out, remove_at=None)
    ok = ald.run_episode_job(ald_args)
    out = Path(args.out)
    cols = ["t", "status", "hold_reason", "methods", "pushed", "worst_pair", "worst_gap_m", "worst_short_m", "sweeps"]
    for X in SIDES:
        cols += [f"{k}_{X}" for k in ("vs", "dist", "stopcap", "a0", "rtgt", "rv0", "rv1", "speed", "limit", "stop", "hold", "hard", "ovr",
                                       "lapair", "lagap", "laroom", "labrk", "frac", "cmd", "kongv")]
    tmp = out / "filter_trace.tmp.csv"
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in ROWS:
            w.writerow({k: r.get(k, "") for k in cols})
    os.replace(tmp, out / "filter_trace.csv")
    meta = {**META.get("layer", {}), "no_lookahead": bool(args.no_lookahead), "seed": args.seed, "calls": len(ROWS)}
    (out / "filter_trace_meta.json").write_text(json.dumps(meta, indent=1))
    print(f"[filter_hold_trace] {len(ROWS)} filter calls written to {out / 'filter_trace.csv'}", flush=True)
    return ok


# ---------------------------------------------------------------------------------------------------------------------------------
# Replay check (numpy only): the arm motion of a new run against the original recording, tick by tick
# ---------------------------------------------------------------------------------------------------------------------------------

def compare(orig, new):
    orig, new = Path(orig), Path(new)
    a = np.genfromtxt(orig / "tick.csv", delimiter=",", names=True, dtype=float)
    b = np.genfromtxt(new / "tick.csv", delimiter=",", names=True, dtype=float)
    n = min(len(a), len(b))
    res = {"rows_original": int(len(a)), "rows_new": int(len(b)), "rows_compared": int(n)}
    groups = {}
    for name in a.dtype.names:
        if name in ("time", "frame") or name not in b.dtype.names:
            continue
        d = np.abs(np.asarray(a[name][:n], float) - np.asarray(b[name][:n], float))
        d = d[np.isfinite(d)]
        if d.size:
            groups.setdefault(name.split("_")[0], []).append(float(d.max()))
    res["max_abs_diff_by_column_group"] = {k: max(v) for k, v in groups.items()}
    res["max_abs_diff_all"] = max((max(v) for v in groups.values()), default=float("nan"))
    res["tick_time_equal"] = bool(np.allclose(a["time"][:n], b["time"][:n], atol=1e-9))
    res["first_tick_differing"] = None
    for k in range(n):
        same = True
        for name in a.dtype.names:
            if name in b.dtype.names and not (a[name][k] == b[name][k] or (np.isnan(a[name][k]) and np.isnan(b[name][k]))):
                same = False
                break
        if not same:
            res["first_tick_differing"] = {"index": k, "time": float(a["time"][k]), "column": name}
            break
    ea = open(orig / "episode_log.csv").read().splitlines() if (orig / "episode_log.csv").exists() else []
    eb = open(new / "episode_log.csv").read().splitlines() if (new / "episode_log.csv").exists() else []
    res["episode_log_identical_text"] = bool(ea) and ea == eb
    print(json.dumps(res, indent=1))
    return res


# ---------------------------------------------------------------------------------------------------------------------------------
# Analysis (numpy only): which part acts, on which pair, at what distance, and what sets the release speed
# ---------------------------------------------------------------------------------------------------------------------------------

PHASES = ("PLACE: OVER", "PLACE: DOWN", "PLACE: OPEN", "PLACE: BACK", "PLACE: LIFT", "PLACE: HOME", "PICK: OVER")
TEXT = ("status", "hold_reason", "methods", "worst_pair", "lapair_L", "lapair_R")


def _load_trace(folder):
    rows = []
    with open(Path(folder) / "filter_trace.csv") as f:
        for r in csv.DictReader(f):
            rows.append({k: (v if k in TEXT else (float(v) if v not in ("", None) else float("nan"))) for k, v in r.items()})
    return rows


def _fin(x):
    return x is not None and not (isinstance(x, float) and (math.isnan(x) or math.isinf(x)))


def _binding(r, X, capv):
    """The part that sets the ramp's target this tick (the highest-priority reason first)."""
    if r[f"hard_{X}"] == 1:
        return "measured-overspeed clamp"
    if r[f"ovr_{X}"] == 1:
        return "emergency override"
    if r[f"stop_{X}"] == 1:
        return "look-ahead or HOLD stop" if r[f"hold_{X}"] == 0 else "HOLD stop"
    if r[f"cmd_{X}"] == 0:
        return "no command"
    cands = {"hand cap 0.20": capv, "commanded speed (last->raw)": r[f"vs_{X}"]}
    if _fin(r[f"stopcap_{X}"]):
        cands["stop cap (ramp, distance to command)"] = r[f"stopcap_{X}"]
    if _fin(r[f"limit_{X}"]):
        cands["look-ahead speed limit"] = r[f"limit_{X}"]
    return min(cands, key=cands.get)


def stop_cap_formula(dist, a0_raw, a_eff, jl, capv):
    """The layer's _stoppable_speed, re-derived from the same functions (bisection on the two-step stopping distance)."""
    from src.safety_filter.braking_math import stopping_distance
    a0 = min(max(a0_raw, 0.0), a_eff)
    if dist <= 0.0:
        return 0.0
    if stopping_distance(capv, a0, a_eff, jl, 0.0) <= dist:
        return capv
    lo, hi = 0.0, capv
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if stopping_distance(mid, a0, a_eff, jl, 0.0) <= dist:
            lo = mid
        else:
            hi = mid
    return lo


def analyze(folder):
    from src.safety_filter.braking_math import stopping_distance  # noqa: F401  (import check: the numba kernel loads)
    import arm_lag_diagnosis as ald

    folder = Path(folder)
    meta = json.loads((folder / "filter_trace_meta.json").read_text())
    rows = _load_trace(folder)
    t = np.array([r["t"] for r in rows])
    phases = ald.phase_of(t, ald.load_phases(folder))
    capv = 0.20
    a_eff, jl = float(meta["effective_accel_limit"]), float(meta["jerk_limit_m_s3"])
    out = {"folder": str(folder), "calls": len(rows), "layer": meta}
    lines = []

    def P(s=""):
        lines.append(s)
        print(s)

    P(f"# Trace analysis: {folder.name} (no lookahead: {meta.get('no_lookahead')})")
    P(f"calls {len(rows)}; a_eff {a_eff:.4f} m/s^2, jerk {jl} m/s^3, tick {meta['tick_dt_s']:.6f} s, hand cap {capv}")
    # ---- per phase: who acts ----
    P("\n## Per phase: which part acts (calls in the phase; shares of calls)")
    P("| phase | calls | t span (s) | PASS | STEP_SHORT | KONG_PUSH | HOLD | stop L | stop R | hard L/R | override | cmd L |")
    P("|---|---|---|---|---|---|---|---|---|---|---|---|")
    out["phases"] = {}
    for ph in PHASES:
        idx = [k for k, p in enumerate(phases) if p == ph]
        if not idx:
            continue
        R = [rows[k] for k in idx]
        n = len(R)
        st = {s_: sum(1 for r in R if r["status"] == s_) / n for s_ in ("PASS", "STEP_SHORTENED", "KONG_PUSH", "HOLD")}
        sl = sum(r["stop_L"] for r in R) / n
        sr = sum(r["stop_R"] for r in R) / n
        hl, hr = sum(r["hard_L"] for r in R), sum(r["hard_R"] for r in R)
        ov = sum(r["ovr_L"] + r["ovr_R"] for r in R)
        cl = sum(r["cmd_L"] for r in R) / n
        span = (R[0]["t"], R[-1]["t"])
        P(f"| {ph} | {n} | {span[0]:.2f}-{span[1]:.2f} | {st['PASS']:.2f} | {st['STEP_SHORTENED']:.2f} | {st['KONG_PUSH']:.2f} | "
          f"{sum(1 for r in R if r['status'] == 'HOLD')} | {sl:.2f} | {sr:.2f} | {hl}/{hr} | {ov} | {cl:.2f} |")
        out["phases"][ph] = {"calls": n, "t0": span[0], "t1": span[1], "share_KONG_PUSH": st["KONG_PUSH"], "HOLD_calls": sum(1 for r in R if r['status'] == 'HOLD'),
                             "stop_L_share": sl, "stop_R_share": sr, "hard_L": hl, "hard_R": hr, "override": ov}
    # ---- per phase and arm: the binding part of the ramp target, distances, speeds ----
    for X in ("L", "R"):
        P(f"\n## Arm {X}: what sets the ramp target (share of calls; commanded calls only)")
        P("| phase | binding part | calls | share |")
        P("|---|---|---|---|")
        for ph in PHASES:
            idx = [k for k, p in enumerate(phases) if p == ph]
            if not idx:
                continue
            cnt = {}
            for k in idx:
                lab = _binding(rows[k], X, capv)
                cnt[lab] = cnt.get(lab, 0) + 1
            for lab, c in sorted(cnt.items(), key=lambda kv: -kv[1]):
                P(f"| {ph} | {lab} | {c} | {c / len(idx):.3f} |")
        out.setdefault("binding", {})[X] = {}
    # ---- the release speed in PLACE: OVER ----
    P("\n## Arm L, PLACE: OVER: speed after the layer (brake_speed), its stop cap, distance asked, lag, pair, status")
    idx = [k for k, p in enumerate(phases) if p == "PLACE: OVER"]
    spd = np.array([rows[k]["speed_L"] for k in idx])
    P(f"speed_L median {np.median(spd):.4f} m/s; 10-90 % {np.percentile(spd, 10):.4f} to {np.percentile(spd, 90):.4f}; max {spd.max():.4f}")
    near = [k for k in idx if _fin(rows[k]["speed_L"]) and abs(rows[k]["speed_L"] - 0.022) < 0.002]
    P(f"calls with speed_L within 0.002 m/s of 0.022: {len(near)} of {len(idx)}")
    if near:
        labs = {}
        for k in near:
            lab = _binding(rows[k], "L", capv)
            labs[lab] = labs.get(lab, 0) + 1
        P(f"  binding part in those calls: {labs}")
        P(f"  median dist_L {np.nanmedian([rows[k]['dist_L'] for k in near]) * 1000:.3f} mm, median stopcap_L {np.nanmedian([rows[k]['stopcap_L'] for k in near]):.4f} m/s, "
          f"median vs_L {np.nanmedian([rows[k]['vs_L'] for k in near]):.4f} m/s, median a0_L {np.nanmedian([rows[k]['a0_L'] for k in near]):.4f}")
    # the formula check: the layer's stop cap against the re-derivation from (dist, a0)
    errs, pairs = [], []
    for k in idx:
        r = rows[k]
        if _fin(r["stopcap_L"]) and _fin(r["dist_L"]):
            f = stop_cap_formula(r["dist_L"], r["a0_L"], a_eff, jl, capv)
            errs.append(abs(f - r["stopcap_L"]))
            pairs.append((r["dist_L"], r["stopcap_L"]))
    if errs:
        P(f"formula check (stop cap re-derived from dist and a0, arm L, OVER): max abs error {max(errs):.2e} m/s over {len(errs)} calls")
        out["formula_check_max_err"] = max(errs)
    P("closed form used by the layer (a0 = 0, a = a_eff, j = jerk): v = (sqrt(2) d)^(2/3) for d <= a^2 (j-related) = (sqrt(2)*d)^(2/3) below v=a^2/j,"
      " else d = v^2/(2a) + v a/(2j); the cap is the larger of the two that fits d; d = vs x dt (distance to the command at the tool)")
    # ---- pairs ----
    P("\n## Pairs in PLACE: OVER (resolver worst pair, look-ahead pair with its stop flag)")
    for lab, key in (("resolver worst pair", "worst_pair"), ("look-ahead pair L", "lapair_L"), ("look-ahead pair R", "lapair_R")):
        cnt = {}
        for k in idx:
            v = rows[k][key]
            if v:
                cnt[v] = cnt.get(v, 0) + 1
        top = sorted(cnt.items(), key=lambda kv: -kv[1])[:4]
        P(f"- {lab}: " + "; ".join(f"{p} ({c})" for p, c in top))
    gaps = [rows[k]["worst_gap_m"] for k in idx if _fin(rows[k]["worst_gap_m"])]
    if gaps:
        P(f"- resolver worst gap (raw command) in OVER: min {min(gaps) * 1000:.1f} mm, median {np.median(gaps) * 1000:.1f} mm")
    lg = [rows[k]["lagap_L"] for k in idx if rows[k]["stop_L"] == 1 and _fin(rows[k]["lagap_L"])]
    if lg:
        P(f"- look-ahead gap of the arm-L stop calls in OVER: n {len(lg)}, median {np.median(lg) * 1000:.1f} mm")
    # ---- time series ----
    P("\n## PLACE: OVER, every 0.5 s (arm L)")
    P("| t | status | worst pair (gap mm) | short mm | stop L | rtgt L | speed L | stopcap L | dist mm | vs L | limit L | look-ahead pair (room mm) |")
    P("|---|---|---|---|---|---|---|---|---|---|---|---|")
    last_tick = -1
    for k in idx:
        r = rows[k]
        tick = int(round(r["t"] * 10))
        if tick % 5 != 0 or tick == last_tick:
            continue
        last_tick = tick
        P(f"| {r['t']:.2f} | {r['status']} | {r['worst_pair']} ({r['worst_gap_m'] * 1000:.1f}) | {r['worst_short_m'] * 1000:.2f} | {int(r['stop_L'])} | "
          f"{r['rtgt_L']:.4f} | {r['speed_L']:.4f} | {r['stopcap_L']:.4f} | {r['dist_L'] * 1000:.2f} | {r['vs_L']:.4f} | "
          f"{r['limit_L']:.3f} | {r['lapair_L']} ({r['laroom_L'] * 1000:.1f}) |")
    (folder / "filter_trace_analysis.json").write_text(json.dumps(out, indent=1, default=float))
    (folder / "filter_trace_analysis.md").write_text("\n".join(lines) + "\n")



def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int)
    ap.add_argument("--out", help="the run folder (created)")
    ap.add_argument("--no-lookahead", action="store_true", help="what-if: braking look-ahead OFF")
    ap.add_argument("--compare", nargs=2, metavar=("ORIGINAL", "NEW"), help="replay check of two run folders (no simulator)")
    ap.add_argument("--analyze", help="a run folder: tables of the trace (no simulator)")
    ap.add_argument("--set-braking", action="append", default=[], metavar="KEY=VALUE",
                    help="control run only: overwrite one BRAKING constant before the episode (e.g. accel_limit_m_s2=0.5); printed at start")
    args = ap.parse_args()
    if args.compare:
        compare(*args.compare)
        return True
    if args.analyze:
        analyze(args.analyze)
        return True
    if args.seed is None or not args.out:
        ap.error("--seed and --out are needed for a run")
    if args.set_braking:
        from src.safety_filter import config as sfcfg
        for kv in args.set_braking:
            k, v = kv.split("=", 1)
            if k not in sfcfg.BRAKING:
                ap.error(f"unknown BRAKING key {k}")
            sfcfg.BRAKING[k] = float(v)
            print(f"[set-braking] BRAKING[{k}] = {float(v)} (control run)", flush=True)
    return run_job(args)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
