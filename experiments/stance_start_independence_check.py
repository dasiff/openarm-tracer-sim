"""
N4 check (decision N4, David 2026-12-11; NAV-13: the stance search stays before the staging turn). Job 2c.

Confirms that the stance the search chooses, and the search's check results, do NOT depend on the base's start pose.
The same stance search runs twice on the MOVED layout (the layout of experiments/stance_select_moved_test.py), same seed, same maps, same config:

  A "remembered": base_pose_source setting "localizer". The search registers the remembered-start belief (NAV-12, src/localizer_setup.py):
     the stored parked pose, TASK_CFG's spawn plus a seeded error.
  B "true":      base_pose_source setting "sim_truth_stand_in". The base pose is the simulator's free joint (the scene's spawn).

Compared: the chosen stance (x, y, yaw, pedestal: exact float equality and the largest absolute difference), ok and stop, every sampler draw in order
(index, stance, score, weight, ok, failed, reason, seed, and the rest of the draw record), the body-check gate failures, the path-in counts, the dry-run verdict
and the null navigation steps. Not compared: wall-clock seconds, folder paths and record file names (these differ by run by construction).

Run from anywhere (it changes to the project root); use a fresh --out folder:

    MUJOCO_GL=egl .venv/bin/python experiments/stance_start_independence_check.py --out data/logs/job2_out/start_independence

Writes <out>/remembered/ and <out>/true/ (the search's three log files each), the say lines of each run in <out>/<name>_say.log, and
<out>/compare.json (both runs' records, the verdict and the first difference; written through a temporary file). Prints a table and IDENTICAL or DIFFERS.
Exit code 0: identical. 1: they differ (or a run raised, which also exits 1).

This is a measurement script, not a suite test: it is not in experiments/run_tests.sh. It builds one FullCheck at a time (inside apply_stance_selection)
and runs gc.collect() between the two searches.
"""

import argparse
import gc
import json
import math
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402

from src import base_pose_source  # noqa: E402
from src.localizer_setup import remembered_start, seeds_for  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.stance_select import apply_stance_selection  # noqa: E402
from src.task_config import BENCH_STANCE_CFG, TASK_CFG  # noqa: E402
from plans import PLAN4  # noqa: E402

# The same layout as experiments/stance_select_moved_test.py (the beaker and the hotplate shifted along the bench by moved_shift_x_m).
MOVED = {**TASK_CFG, "beaker_xy": (TASK_CFG["beaker_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["beaker_xy"][1]), "hotplate_xy": (TASK_CFG["hotplate_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["hotplate_xy"][1])}

# Values that differ between runs by construction or by timing: never compared.
EXCLUDED = {"seconds", "record_path", "caller", "stance_search_dir", "run_dir", "elapsed"}
# What the verdict compares (the keys of the run record below).
COMPARE_KEYS = ("ok", "stop", "stance", "chosen", "run_stance", "dryrun", "null_nav", "sampler")
DRYRUN_KEYS = ("ok", "failed", "reason", "pick_k", "place_theta_deg", "subtasks")


def plain(v):
    """A JSON-ready copy: numpy values become Python values, tuples become lists, keys in EXCLUDED are dropped."""
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items() if k not in EXCLUDED}
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    if isinstance(v, (np.ndarray, np.generic)):
        return v.tolist()
    return v


def _is_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def walk(a, b, path, acc):
    """Compares two plain structures. acc["first"] is the first difference (path and both values); acc["max_abs"] the largest |a - b| over numbers at equal paths.
    Two NaNs count as equal. Walks the whole structure even after a difference (the max is over all of it)."""
    if isinstance(a, dict) and isinstance(b, dict):
        if sorted(a) != sorted(b):
            acc["first"] = acc["first"] or (path, f"keys {sorted(a)}", f"keys {sorted(b)}")
            return
        for k in a:
            walk(a[k], b[k], f"{path}.{k}" if path else k, acc)
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            acc["first"] = acc["first"] or (path, f"length {len(a)}", f"length {len(b)}")
            return
        for i, (x, y) in enumerate(zip(a, b)):
            walk(x, y, f"{path}[{i}]", acc)
    elif _is_num(a) and _is_num(b):
        acc["numbers"] += 1
        if math.isnan(a) and math.isnan(b):
            return
        acc["max_abs"] = max(acc["max_abs"], abs(a - b))
        if a != b:
            acc["first"] = acc["first"] or (path, a, b)
    else:
        if a != b:
            acc["first"] = acc["first"] or (path, a, b)


def run_search(name, setting, seed, run_dir, say_path):
    """One stance search on the MOVED layout, as make_pipeline_task calls it (postprocess, then apply_stance_selection with the run's seed and folder)."""
    tagged = postprocess(PLAN4, False)                      # a fresh tagged plan per run (make_pipeline_task does the same)
    base_pose_source.set_setting(setting)
    if setting == base_pose_source.LOCALIZER:
        start = {"source": "remembered belief (NAV-12): remembered_start(seeds_for(seed)['remembered'])", "xy_yaw": [float(v) for v in remembered_start(seeds_for(seed)["remembered"])]}
    else:
        start = {"source": "sim truth (scene spawn: TASK_CFG spawn_xy, spawn_yaw)", "xy_yaw": [float(TASK_CFG["spawn_xy"][0]), float(TASK_CFG["spawn_xy"][1]), float(TASK_CFG["spawn_yaw"])]}
    registered_before = type(base_pose_source.registered()).__name__ if base_pose_source.registered() is not None else None
    t0 = time.perf_counter()
    with open(say_path, "w") as fh:
        def say(*a, **k):
            line = " ".join(str(x) for x in a)
            fh.write(line + "\n")
            fh.flush()
            print(f"[{name}] {line}", flush=True)

        out = apply_stance_selection(tagged, MOVED, run_dir=run_dir, seed=seed, say=say)
    seconds = time.perf_counter() - t0
    rep = out["report"]
    runs = rep.get("runs") or []
    dry = rep.get("dryrun")
    rec = {
        "label": name,
        "setting": setting,
        "start_pose": start,
        "registered_before": registered_before,
        "registered_after": type(base_pose_source.registered()).__name__ if base_pose_source.registered() is not None else None,
        "seconds": seconds,
        "ok": bool(out["ok"]),
        "stop": out["stop"],
        "stance": {"staging_xy": out["task_cfg"]["staging_xy"], "staging_yaw": out["task_cfg"]["staging_yaw"], "pedestal_q": out["task_cfg"]["pedestal_q"]},
        "chosen": rep.get("chosen"),
        "run_stance": runs[0]["stance"] if runs else None,
        "dryrun": None if dry is None else {k: dry.get(k) for k in DRYRUN_KEYS},
        "null_nav": rep.get("null_nav"),
        "sampler": rep.get("sampler"),
        "run_dir": str(run_dir),
    }
    gc.collect()
    out_rec = plain(rec)                        # drops the EXCLUDED keys (seconds among them) from the compared record
    out_rec["search_seconds_info"] = seconds    # for the table only; not in COMPARE_KEYS, so never compared
    return out_rec


def stance_of(rec):
    """[x, y, yaw, pedestal] of the chosen stance, or None when the search did not choose one."""
    if not rec["ok"]:
        return None
    s = rec["stance"]
    return [float(s["staging_xy"][0]), float(s["staging_xy"][1]), float(s["staging_yaw"]), float(s["pedestal_q"])]


def fmt(v, width=12):
    if v is None:
        return "-".ljust(width)
    if isinstance(v, float):
        return f"{v:.6f}".ljust(width)
    return str(v)[:width].ljust(width)


def print_table(a, b):
    sa, sb = stance_of(a), stance_of(b)
    rows = [("setting", a["setting"], b["setting"]),
            ("registered before", a["registered_before"], b["registered_before"]),
            ("registered after", a["registered_after"], b["registered_after"]),
            ("start pose x,y,yaw", [round(v, 4) for v in a["start_pose"]["xy_yaw"]], [round(v, 4) for v in b["start_pose"]["xy_yaw"]]),
            ("ok", a["ok"], b["ok"]),
            ("stop", a["stop"], b["stop"]),
            ("chosen x (m)", sa and sa[0], sb and sb[0]),
            ("chosen y (m)", sa and sa[1], sb and sb[1]),
            ("chosen yaw (rad)", sa and sa[2], sb and sb[2]),
            ("chosen pedestal (q)", sa and sa[3], sb and sb[3]),
            ("sampler draws", len(((a["sampler"] or {}).get("draws")) or []), len(((b["sampler"] or {}).get("draws")) or [])),
            ("gate failures", (a["sampler"] or {}).get("gate_failures"), (b["sampler"] or {}).get("gate_failures")),
            ("dry run ok", (a["dryrun"] or {}).get("ok"), (b["dryrun"] or {}).get("ok")),
            ("search seconds", round(a["search_seconds_info"], 1), round(b["search_seconds_info"], 1))]
    print(f"\n{'':22}{'remembered':>24}{'true':>24}")
    for name, x, y in rows:
        print(f"{name:22}{str(x)[:24]:>24}{str(y)[:24]:>24}")


def print_draws(a, b):
    da = ((a["sampler"] or {}).get("draws")) or []
    db = ((b["sampler"] or {}).get("draws")) or []
    print(f"\nsampler draws in order ({len(da)} remembered, {len(db)} true)")
    print(f"{'draw':>5} {'index':>6} {'x':>10} {'y':>10} {'ped':>9} | {'A ok':>5} {'B ok':>5} {'same':>5}  reason (A / B)")
    for i in range(max(len(da), len(db))):
        x = da[i] if i < len(da) else {}
        y = db[i] if i < len(db) else {}
        same = x == y and bool(x)
        reason = f"{str(x.get('reason', ''))[:40]} / {str(y.get('reason', ''))[:40]}" if (x or y) else ""
        print(f"{i + 1:>5} {str(x.get('index', '-')):>6} {fmt(x.get('x'), 10)} {fmt(x.get('y'), 10)} {fmt(x.get('pedestal'), 9)} | "
              f"{str(x.get('ok', '-')):>5} {str(y.get('ok', '-')):>5} {'yes' if same else 'NO':>5}  {reason}")


def main(argv=None):
    ap = argparse.ArgumentParser(description="N4 check: the stance search's choice and check results with the remembered start and with the true start.")
    ap.add_argument("--out", required=True, help="output folder (use a fresh one)")
    ap.add_argument("--seed", type=int, default=None,
                    help=f"sampler seed. Default: BENCH_STANCE_CFG run_seed ({BENCH_STANCE_CFG['run_seed']}), the seed stance_select_moved_test uses (it passes none)")
    args = ap.parse_args(argv)
    out_root = Path(args.out).resolve()
    seed = int(args.seed) if args.seed is not None else int(BENCH_STANCE_CFG["run_seed"])
    os.chdir(PROJECT_ROOT)                                  # the search's default maps folder (data/reach_map) is relative to the project root, as in the moved test
    out_root.mkdir(parents=True, exist_ok=True)

    previous = base_pose_source.setting()                   # restored below (the moved test pins sim truth for its run)
    try:
        print(f"seed {seed}; moved layout: beaker {MOVED['beaker_xy']}, hotplate {MOVED['hotplate_xy']}; output {out_root}", flush=True)
        print("\nRun A: remembered start (setting localizer)", flush=True)
        remembered = run_search("remembered", base_pose_source.LOCALIZER, seed, out_root / "remembered", out_root / "remembered_say.log")
        print("\nRun B: true start (setting sim_truth_stand_in)", flush=True)
        true = run_search("true", base_pose_source.SIM_TRUTH, seed, out_root / "true", out_root / "true_say.log")
    finally:
        base_pose_source.set_setting(previous)

    print_table(remembered, true)
    print_draws(remembered, true)

    acc = {"first": None, "max_abs": 0.0, "numbers": 0}
    walk({k: remembered[k] for k in COMPARE_KEYS}, {k: true[k] for k in COMPARE_KEYS}, "", acc)

    sa, sb = stance_of(remembered), stance_of(true)
    if sa is not None and sb is not None:
        stance_exact = sa == sb
        stance_max = max(abs(p - q) for p, q in zip(sa, sb))
        print(f"\nchosen stance: remembered {sa}, true {sb}")
        print(f"chosen stance exactly equal: {stance_exact}; largest absolute difference: {stance_max!r} (x, y in m, yaw in rad, pedestal in q)")
    elif sa is None and sb is None:
        stance_exact, stance_max = None, None
        print(f"\nno stance chosen in either run: remembered stop {remembered['stop']!r}, true stop {true['stop']!r}")
    else:
        stance_exact, stance_max = False, None
        print(f"\nONE run chose a stance and the other did not: remembered ok {remembered['ok']}, true ok {true['ok']}")

    identical = acc["first"] is None
    verdict = "IDENTICAL" if identical else "DIFFERS"
    print(f"\ncompared values: {acc['numbers']} numbers and all other values in {', '.join(COMPARE_KEYS)}; largest absolute difference over the numbers: {acc['max_abs']!r}")
    if identical:
        print("IDENTICAL: the chosen stance and the check results do not depend on the start pose.")
    else:
        path, va, vb = acc["first"]
        print(f"DIFFERS: first difference at {path}: remembered {va!r}, true {vb!r}")

    doc = {"verdict": verdict, "seed": seed, "layout": {"beaker_xy": MOVED["beaker_xy"], "hotplate_xy": MOVED["hotplate_xy"]},
           "compared_keys": list(COMPARE_KEYS), "excluded_keys": sorted(EXCLUDED),
           "first_difference": None if identical else {"path": acc["first"][0], "remembered": acc["first"][1], "true": acc["first"][2]},
           "max_abs_difference": acc["max_abs"], "numbers_compared": acc["numbers"],
           "chosen_stance_exactly_equal": stance_exact, "chosen_stance_max_abs_difference": stance_max,
           "runs": {"remembered": remembered, "true": true}}
    keep = out_root / "compare.json"
    tmp = keep.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=1, default=str))
    tmp.replace(keep)
    print(f"\nwrote {keep}")
    return identical


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
