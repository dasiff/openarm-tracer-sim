"""Targeted test of the group replay (M400, 2026-12-03): runs whole stance checks with the failure log on, takes one that reached the place group
(preferring one that passed), then replays it with experiments/stance_failure_replay.py --analysis. The replay runs the whole check again and each reached
check group alone, each from the generator state the whole check had at that group's start, and compares every saved field. Pass = the replay exits 0.

The log goes to data/logs/stance_group_replay_test_<time>/ (git-ignored). Nothing else is written.

usage: python experiments/stance_group_replay_test.py [number of overnight rows to try, default 8]
Exit 0 on pass.
"""
import json
import math
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

from src import bench_stance as bs  # noqa: E402
from src.full_check import FullCheck  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from stance_failure_six_run import MAPS, OVERNIGHT, build_points  # noqa: E402


def main():
    n_try = int(sys.argv[1]) if len(sys.argv) > 1 else 8
    out_dir = PROJECT_ROOT / "data" / "logs" / f"stance_group_replay_test_{time.strftime('%Y%m%d_%H%M%S')}"
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    fc = FullCheck(maps=bs.load_maps(MAPS), task_cfg=TASK_CFG, say=lambda *_: None, maps_dir=MAPS, failure_log_dir=str(out_dir))
    pts = build_points(fc)
    rows = [json.loads(line) for line in open(PROJECT_ROOT / OVERNIGHT)][:n_try]
    print(f"{len(pts)} points; trying {len(rows)} overnight rows; log {out_dir}", flush=True)
    for i, row in enumerate(rows):
        x, y, hd, q = row["stance"]
        t1 = time.time()
        r = fc.check((x, y, math.radians(hd), q), pts, use_cache=False, seed=1000 + i)
        print(f"row {i}: ok {r['ok']} failed {r['failed']} ({time.time() - t1:.1f} s)", flush=True)
    checks = out_dir / "checks.jsonl"
    recs = []
    for line in open(checks):
        rec = json.loads(line)
        if "group_generator_state_before" in rec and "place" in rec["group_generator_state_before"]:
            recs.append(rec)
    if not recs:
        print("FAIL: no recorded check reached the place group", flush=True)
        sys.exit(1)
    passed = [r for r in recs if r["result"]["ok"]]
    pick = (passed or recs)[0]
    print(f"replaying {pick['id']} (ok {pick['result']['ok']}, failed {pick['result']['failed']}, groups saved {list(pick['group_generator_state_before'])})", flush=True)
    proc = subprocess.run([sys.executable, "experiments/stance_failure_replay.py", str(checks), pick["id"], "--analysis"], cwd=PROJECT_ROOT, capture_output=True, text=True)
    print(proc.stdout, flush=True)
    if proc.stderr.strip():
        print(proc.stderr, flush=True)
    place_lines = [ln for ln in proc.stdout.splitlines() if ln.strip().startswith(("MATCH", "DIFFERENT")) and "place" in ln]
    print(f"place comparisons: {len(place_lines)} ({sum(ln.strip().startswith('MATCH') for ln in place_lines)} match)", flush=True)
    ok = proc.returncode == 0 and len(place_lines) >= 3
    print(f"group replay test {'PASS' if ok else 'FAIL'} in {time.time() - t0:.1f} s (exit {proc.returncode})", flush=True)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
