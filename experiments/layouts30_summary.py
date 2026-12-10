"""Summary of the 30-layout batch (task brief section 6; decisions-log M402). Reads the runs folder (config LAYOUT30_CFG runs_dir) and writes one
dated report to docs/reports/ plus a candidates CSV into the runs folder (outside the repo).

usage: python experiments/layouts30_summary.py [--runs <folder>] [--report <md path>]

Outcome labels (brief section 4, exactly one per layout):
  no_stance_clear_path  the stance search stopped with "no stance with a clear path in"
  no_stance_gate_cap    the stance search stopped at the sampler's body-check gate cap (500 tries)
  no_stance_candidate_cap  the stance search stopped after 50 candidates reached the full check, none passed
  no_stance_other       any other stance-search stop; per-check counts are listed
  success_clean / success_near_miss   the episode succeeded; near miss when a recorded item below fired
  false_pass            the stance passed every check and the episode failed; step and cause listed
  timeout               the 30-minute limit of the runner (or a process that did not finish)
Near-miss items the pipeline does not record (safety filter stops, sag cap, weighed mass, drop at release, landing cue, ergonomics) are
listed in the report as not recorded; only the recorded items count toward near_miss.
"""
import argparse
import csv
import os
import json
import re
import statistics
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src.task_config import LAYOUT30_CFG as CFG  # noqa: E402

N_LAYOUTS = CFG["n_ranges"] * CFG["per_range"]
CLEAR_PATH = "no stance with a clear path in"


def jload(p):
    # A missing file, or one still being written by a running layout, reads as None.
    p = Path(p)
    if not p.exists():
        return None
    try:
        return json.loads(p.read_text())
    except ValueError:
        return None


def fmt(v, nd=3):
    if v is None:
        return "-"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def table(headers, rows):
    out = ["| " + " | ".join(headers) + " |", "|" + "|".join("---" for _ in headers) + "|"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def cause_of(outcome, failure_text=""):
    """The cause of a failed episode, from the outcome name and the failure text of the episode summary."""
    t = f"{outcome or ''} {failure_text or ''}".lower()
    if "timeout" in t or "time limit" in t:
        return "time limit"
    if "lean" in t:
        return "base lean limit with the arms out"
    if "gave up" in t or "give up" in t or "gave_up" in t:
        return "gave up"
    if "drop" in t:
        return "dropped"
    if "knock" in t:
        return "knocked over"
    if "safety" in t:
        return "safety filter stop"
    if "stall" in t:
        return "stall not recovered"
    return f"other ({outcome})"


def search_counts(cands):
    if not cands:
        return {}, []
    checked = [c for c in cands["candidates"] if c["status"] != "not_checked"]
    counts = {}
    for c in checked:
        counts[c["status"]] = counts.get(c["status"], 0) + 1
    reasons = []
    for c in checked:
        for name, ck in c["checks"].items():
            if ck.get("passed") is False:
                reasons.append((c["number"], name, ck.get("reason", "")[:120]))
                break
    return counts, reasons


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", default=str(Path(os.environ.get("LAYOUT30_RUNS_DIR", CFG["runs_dir"])).expanduser()))
    ap.add_argument("--report", default=None)
    args = ap.parse_args()
    RUNS = Path(args.runs)
    meta = jload(RUNS / "batch_meta.json") or {}
    stamp = time.strftime("%Y%m%d_%H%M")
    report = Path(args.report) if args.report else PROJECT_ROOT / "docs" / "reports" / f"{stamp}_layouts30_batch.md"
    doc = jload(PROJECT_ROOT / "data" / "layouts30" / f"layouts30_seed{CFG['seed']}.json") or {}
    lay_by_i = {i: l for i, l in enumerate(doc.get("layouts", []))}

    rows, false_passes, near, search_rows, ped_w, ped_r, calc_rows = [], [], [], [], [], [], []
    timing = {"search_wall": [], "search_cpu": [], "episode_wall": [], "total_cpu": [], "total_wall": []}
    oom, peaks = [], []
    for i in range(N_LAYOUTS):
        d = RUNS / f"layout_{i:02d}"
        res = jload(d / "result.json") or {}
        ep = jload(d / "episode" / "episode_summary.json") or {}
        cands = jload(d / "search" / "candidates_list.json")
        counts, reasons = search_counts(cands)
        lay = lay_by_i.get(i, {})
        rng = lay.get("range")
        gap = lay.get("edge_gap_m")
        runner_main = jload(d / "runner_main.json") or jload(d / "runner.json") or {}
        runner_retry = jload(d / "runner_retry.json")
        if runner_main.get("status") == "oom_deferred":
            oom.append({"layout": i, "cap_main_gb": runner_main.get("cap_gb"), "retry": None if not runner_retry else
                        f"{runner_retry.get('status')} (cap {runner_retry.get('cap_gb')} GB, outcome {runner_retry.get('outcome')})"})
        peak = res.get("peak_rss_mb") or runner_main.get("peak_rss_mb")
        peaks.append((i, "episode", runner_main.get("cap_gb"), peak))
        outcome = res.get("outcome")
        # the label
        if res.get("outcome") == "timeout" or runner_main.get("status") == "timeout":
            label = "timeout"
        elif outcome == "no_stance":
            stop = res.get("stop") or ""
            if stop == CLEAR_PATH:
                label = "no_stance_clear_path"
            elif "body-check gate failed" in stop:
                label = "no_stance_gate_cap"      # the sampler's body-check gate hit its 500-try cap
            elif "passed both the full check and the dry-run" in stop:
                label = "no_stance_candidate_cap"  # 50 candidates reached the full check; none passed
            else:
                label = "no_stance_other"
        elif ep:
            eo = ep.get("outcome")
            if eo == "SUCCESS":
                attempts_bad = [a for a in ep.get("attempts", []) if a.get("outcome") not in ("done", None)]
                drops = [m for m in ep.get("monitors", []) if "drop" in str(m.get("monitor", "")).lower() and m.get("fired", True)]
                nm = bool(attempts_bad or drops)
                label = "success_near_miss" if nm else "success_clean"
            else:
                label = "false_pass"
                fail_text = ep.get("failure") or ""                       # the episode summary keeps the failure as text: "failure segment 1/3 (...): ..."
                m = re.search(r"segment (\d+)/", fail_text)
                seg = int(m.group(1)) - 1 if m else None                    # the text numbers the segments from 1
                fail = {}
                segs = ep.get("segments") or []
                if seg is not None and seg < len(segs):
                    sg = segs[seg]
                    step = "drive (navigation)" if sg.get("type") == "navigation" else (sg.get("primitive") or sg.get("type") or "?")
                else:
                    step = "?"
                step = step if step != "?" else fail_text[:60]
                false_passes.append({"layout": i, "step": step, "cause": cause_of(eo, fail_text), "episode_outcome": eo,
                                     "replay": f"python experiments/replay_run.py {d / 'recording'}"})
        else:
            label = "unknown (no episode summary)"
        search_rows.append({"layout": i, "range": rng, "gap_m": gap, "label": label, "candidates_checked": sum(counts.values()) if counts else 0,
                            "status_counts": json.dumps(counts)})
        if label.startswith("success") or label == "false_pass":
            if ep:
                near.append({"layout": i, "label": label, "attempts_not_done": len([a for a in ep.get("attempts", []) if a.get("outcome") not in ("done", None)]),
                             "operator_assisted": ep.get("operator_assisted"), "wall_s": ep.get("wall_seconds"),
                             "replay": f"python experiments/replay_run.py {d / 'recording'}"})
        if res:
            timing["search_wall"].append(res.get("stance_search_wall_s") or res.get("search_wall_s"))
            timing["search_cpu"].append(res.get("search_cpu_s"))
            timing["episode_wall"].append(res.get("episode_wall_s"))
            timing["total_cpu"].append(res.get("cpu_s"))
            timing["total_wall"].append(res.get("wall_s"))
        # pedestal
        pw = jload(d / "pedestal_winner.json")
        pr = jload(d / "pedestal_rejected.json")
        if pw and not pw.get("error"):
            probes = {p.get("label"): p for p in pw.get("probes", [])}
            low = probes.get("lower edge: floor + 5 mm")
            calcp = probes.get("calculated height")
            ped_w.append({"layout": i, "drawn": pw.get("drawn_m"), "floor": pw.get("floor_m"), "best": pw.get("best_m"), "calc": pw.get("calc_m"),
                          "lower_pass": None if not low else low.get("passed"), "lower_reason": "" if not low else (low.get("reason") or "")[:60],
                          "upper": pw.get("upper_m"), "upper_rule": pw.get("upper_limit"),
                          "upper_fail": "" if not pw.get("fail_just_above") else f"{pw['fail_just_above'].get('failed_at')}",
                          "calc_pass": None if not calcp else calcp.get("passed"),
                          "probe_s": pw.get("probe_wall_s")})
            for c in pw.get("calc_all_candidates", []):
                calc_rows.append({"layout": i, **c})
        if pr and not pr.get("error"):
            pp = (pr.get("probes") or [{}])[0]
            ped_r.append({"layout": i, "number": pr.get("number"), "category": pr.get("category"), "drawn": pr.get("drawn_m"), "calc": pr.get("calc_m"),
                          "passed": pp.get("passed"), "failed_at": pp.get("failed_at"), "reason": (pp.get("reason") or "")[:70]})
        elif pr:
            ped_r.append({"layout": i, "number": None, "category": None, "drawn": None, "calc": None, "passed": None, "failed_at": None,
                          "reason": pr.get("error", "")})
        # peaks of the pedestal spots
        for spot in ("winner", "rejected"):
            rr = jload(d / f"pedestal_{spot}.json")
            if rr is not None:
                peaks.append((i, f"pedestal {spot}", None, rr.get("peak_rss_mb")))
        if cands:
            for c in cands["candidates"]:
                if c["status"] == "not_checked":
                    continue
                row = {"layout": i, "number": c["number"], "x": c["base_x"], "y": c["base_y"], "heading_deg": c["heading_deg"], "pedestal_m": c["pedestal_m"],
                       "status": c["status"]}
                failing = [(n, ck) for n, ck in c["checks"].items() if ck.get("passed") is False]
                row["first_failing_check"] = failing[0][0] if failing else ""
                row["reason"] = failing[0][1].get("reason", "")[:120] if failing else ""
                search_rows[-1].setdefault("_cands", []).append(row)

    # candidates CSV (outside the repo)
    cand_rows = [r for s in search_rows for r in s.pop("_cands", [])]
    out_dir = RUNS / "summary"
    out_dir.mkdir(parents=True, exist_ok=True)
    if cand_rows:
        with open(out_dir / "candidates.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(cand_rows[0].keys()))
            w.writeheader()
            w.writerows(cand_rows)

    labels = {}
    for s in search_rows:
        labels[s["label"]] = labels.get(s["label"], 0) + 1
    causes = {}
    for f in false_passes:
        causes[f["cause"]] = causes.get(f["cause"], 0) + 1
    no_stance_clear = labels.get("no_stance_clear_path", 0)
    pause_s = meta.get("pause_total_s")

    def med_max(xs):
        xs = [x for x in xs if x is not None]
        if not xs:
            return "-", "-"
        return f"{statistics.median(xs):.0f}", f"{max(xs):.0f}"

    # verdicts (report only)
    sc = [x for x in timing["search_cpu"] if x is not None]
    v1_b = bool(sc) and max(sc) > 600
    v1 = ("met" if v1_b else "not met") + f" (search CPU max {max(sc):.0f} s, limit 600 s; place-window share: not recorded apart from the full check, so not assessed)" if sc else "not assessable (no search CPU recorded)"
    rej_pass = [r for r in ped_r if r.get("passed") is True]
    near_drawn = [abs(p["drawn"] - p["calc"]) for p in ped_w if p.get("drawn") is not None and p.get("calc") is not None]
    v2 = (("met" if (near_drawn and statistics.median(near_drawn) <= 0.02 and len(rej_pass) >= 3) else "not met")
          + f" (winner drawn height minus calculated height: median |diff| {statistics.median(near_drawn):.3f} m; rejected candidates passing at their calculated height: {len(rej_pass)} of {len([r for r in ped_r if r.get('passed') is not None])})") if near_drawn else "not assessable (no winner pedestal results)"
    v3 = ("met" if no_stance_clear >= 3 else "not met") + f" ({no_stance_clear} layouts with no_stance_clear_path; limit 3)"
    top_cause = max(causes.values()) if causes else 0
    v4 = ("met" if top_cause >= 3 else "not met") + f" (false passes {len(false_passes)}; most common cause {top_cause} of them; causes {causes})"
    v5 = "not assessable (the ergonomic measures are not recorded by the pipeline yet)"

    L = []
    L.append(f"# 30-layout batch: report ({time.strftime('%Y-%m-%d %H:%M')})\n")
    L.append(f"Code: {meta.get('code')} (folder {meta.get('code_folder')}). Layout file: {meta.get('layout_file')}. Results: {RUNS} (not in the repo).\n")
    L.append("## 1. Outcome counts\n")
    L.append(table(["label", "layouts"], [[k, v] for k, v in sorted(labels.items())]) + "\n")
    L.append("## 2. Per-layout outcome\n")
    L.append(table(["layout", "range", "gap (m)", "label", "candidates checked", "status counts"],
                   [[s["layout"], s["range"], fmt(s["gap_m"]), s["label"], s["candidates_checked"], s["status_counts"]] for s in search_rows]) + "\n")
    L.append("## 3. False passes (step, cause, replay)\n")
    L.append(table(["layout", "step", "cause", "episode outcome", "replay command"],
                   [[f["layout"], f["step"], f["cause"], f["episode_outcome"], f"`{f['replay']}`"] for f in false_passes]) if false_passes else "None.")
    L.append("\n## 4. Near misses and successes (recorded items only)\n")
    L.append(table(["layout", "label", "attempts not done", "operator assisted", "episode wall (s)", "replay command"],
                   [[n["layout"], n["label"], n["attempts_not_done"], n["operator_assisted"], fmt(n["wall_s"], 0), f"`{n['replay']}`"] for n in near]) if near else "None.")
    L.append("\nNot recorded by the pipeline (listed as not recorded, not measured here): safety filter stops and closest approach, sag cap, weighed mass, drop at release, final tilt and distance, landing cue, ergonomic loads and joint-limit room.\n")
    L.append("## 5. Rejections by check (all checked candidates)\n")
    by_check = {}
    for r in cand_rows:
        if r["first_failing_check"]:
            by_check[r["first_failing_check"]] = by_check.get(r["first_failing_check"], 0) + 1
    L.append(table(["first failing check", "candidates"], sorted(by_check.items(), key=lambda kv: -kv[1])) if by_check else "None.")
    L.append("\n## 6. Timing (CPU = process time, children included; wall = elapsed)\n")
    sm, sx = med_max(timing["search_wall"])
    cm, cx = med_max(timing["search_cpu"])
    em, ex = med_max(timing["episode_wall"])
    tm_, tx = med_max(timing["total_cpu"])
    L.append(table(["stage", "median", "max"], [["stance search wall (s)", sm, sx], ["stance search CPU (s)", cm, cx],
                                                ["episode wall (s)", em, ex], ["total CPU per layout (s)", tm_, tx]]) + "\n")
    L.append(f"Total pause time (PAUSE file and memory waits): {fmt(pause_s, 0)} s; waits logged in pauses.jsonl. Place-window time is not recorded separately.\n")
    L.append("## 7. Memory: peak per process and the out-of-memory retries\n")
    L.append(table(["layout", "stage", "cap (GB)", "peak (MB)"], [[p[0], p[1], p[2] if p[2] is not None else "-", fmt(p[3], 0)] for p in peaks]) + "\n")
    L.append(table(["layout", "cap at main attempt (GB)", "retry result"], [[o["layout"], o["cap_main_gb"], o["retry"]] for o in oom]) if oom else "No layout was killed for memory.")
    L.append("\n## 8. Pedestal pass: winners (calculated height, lower edge, upper edge)\n")
    L.append(table(["layout", "drawn (m)", "floor (m)", "best (m)", "calc (m)", "floor+5mm passed", "upper (m)", "upper by", "fail just above", "calc passed", "probe s"],
                   [[p["layout"], fmt(p["drawn"]), fmt(p["floor"]), fmt(p["best"]), fmt(p["calc"]), fmt(p["lower_pass"]), fmt(p["upper"]), p["upper_rule"],
                     p["upper_fail"], fmt(p["calc_pass"]), fmt(p["probe_s"], 0)] for p in ped_w]) if ped_w else "None.")
    L.append("\n## 9. Pedestal pass: rejected candidates (one probe at the calculated height)\n")
    L.append(table(["layout", "candidate", "category", "drawn (m)", "calc (m)", "passed", "failed at", "reason"],
                   [[p["layout"], p["number"], p["category"], fmt(p["drawn"]), fmt(p["calc"]), fmt(p["passed"]), p["failed_at"], p["reason"]] for p in ped_r]) if ped_r else "None.")
    L.append("\n## 10. Free comparison: every checked candidate, drawn height minus calculated height, by its status\n")
    by_status = {}
    for c in calc_rows:
        by_status.setdefault(c["status"], []).append(c["drawn_minus_calc_m"])
    L.append(table(["status", "candidates", "median drawn minus calc (m)", "min", "max"],
                   [[k, len(v), f"{statistics.median(v):.3f}", f"{min(v):.3f}", f"{max(v):.3f}"] for k, v in sorted(by_status.items())]) if by_status else "None.")
    L.append("\n## 11. Decision-rule verdicts (report only)\n")
    L.append(f"1. Place-window speedup: {v1}\n")
    L.append(f"2. Calculated pedestal rule: {v2}\n")
    L.append(f"3. Angled approaches: {v3}\n")
    L.append(f"4. Check fix: {v4}\n")
    L.append(f"5. Ergonomic score: {v5}\n")
    L.append("## 12. Files\n")
    L.append(f"Result folder: {RUNS} (size {sum(p.stat().st_size for p in RUNS.rglob('*') if p.is_file()) / 1e6:.0f} MB). Candidates CSV: {out_dir / 'candidates.csv'}.\n")
    report.parent.mkdir(parents=True, exist_ok=True)
    tmp = Path(str(report) + ".tmp")
    tmp.write_text("\n".join(L))
    tmp.replace(report)
    print(f"wrote {report}", flush=True)


if __name__ == "__main__":
    main()
