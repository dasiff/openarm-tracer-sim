"""Background runner of the 30-layout batch (task brief 2026-12-03, section 3; decisions-log M402).

Runs one layout after another, each in its own capped process (experiments/layouts30_episode.py), from the frozen code folder it is started in
(a git worktree at one committed hash). Results go to the runs folder (config LAYOUT30_CFG runs_dir), outside the repo.

Rules, all from the brief or David's answers of 2026-12-03:
  - before each layout: wait while the PAUSE file exists (check every pause_check_s) and while free memory (MemAvailable) is below mem_floor_gb
    (check every mem_check_s). Every wait is logged in pauses.jsonl; the total pause time is in batch_meta.json at the end.
  - a layout runs with a memory cap of layout_cap_gb and a wall-clock limit of layout_timeout_s (recorded as "timeout").
  - a layout killed by the memory cap is marked oom_deferred; each one is retried once at the END of the batch with retry_cap_gb.
  - resumable: a layout whose runner.json already holds a final status is skipped.
  - CPU time (children included) and wall time are recorded from /usr/bin/time -v for each run.

Run it from the worktree, in the tmux session layouts30, with nice and ionice:
    cd ~/runs/layouts30_code && source .venv/bin/activate && nice -n 19 ionice -c3 python experiments/layouts30_batch.py
Pause: touch ~/runs/layouts30/PAUSE (a running layout finishes first); resume: rm it.
"""
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src.task_config import LAYOUT30_CFG as CFG  # noqa: E402

RUNS = Path(CFG["runs_dir"]).expanduser()
PAUSE = RUNS / "PAUSE"
FINAL = {"ok", "timeout", "error", "oom_failed"}          # runner statuses that are not retried
TIME_KEYS = {"user": "User time (seconds)", "system": "System time (seconds)", "wall": "Elapsed (wall clock) time (h:mm:ss or m:ss)",
             "rss_kb": "Maximum resident set size (kbytes)", "exit": "Exit status"}


def stamp():
    return time.strftime("%Y%m%d_%H%M%S")


def log(msg):
    line = f"{time.strftime('%Y-%m-%d %H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(RUNS / "runner_log.txt", "a") as f:
        f.write(line + "\n")


def append_json(path, rec):
    with open(path, "a") as f:
        f.write(json.dumps(rec, default=str) + "\n")


def mem_available_gb():
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) / (1024 ** 2)            # kB to GB (GiB, as free -h shows)
    raise RuntimeError("no MemAvailable in /proc/meminfo")


def wait_gate(what):
    """Waits while PAUSE exists or free memory is below the floor. Every wait episode goes to pauses.jsonl (with its reasons).
    Returns the seconds waited."""
    start, reasons = None, []
    while True:
        if PAUSE.exists():
            now_reason = "PAUSE file"
        elif mem_available_gb() < CFG["mem_floor_gb"]:
            now_reason = f"memory {mem_available_gb():.2f} GB free, below {CFG['mem_floor_gb']} GB"
        else:
            break
        if start is None:
            start = time.time()
            log(f"WAIT start before {what}: {now_reason}")
        if not reasons or reasons[-1] != now_reason:
            reasons.append(now_reason)
            log(f"WAIT before {what}: {now_reason}")
        time.sleep(CFG["mem_check_s"] if now_reason.startswith("memory") else CFG["pause_check_s"])
    if start is None:
        return 0.0
    waited = time.time() - start
    log(f"WAIT end before {what}: waited {waited:.0f} s")
    append_json(RUNS / "pauses.jsonl", {"what": what, "seconds": round(waited, 1), "reasons": reasons,
                                        "end": time.strftime("%Y-%m-%d %H:%M:%S")})
    return waited


def parse_time(text):
    out = {}
    for key, label in TIME_KEYS.items():
        m = re.search(re.escape(label) + r"[:\s]*(.*)", text)
        out[key] = m.group(1).strip() if m else None
    def secs(hms):
        if not hms:
            return None
        parts = [float(p) for p in hms.split(":")]
        return sum(p * 60 ** i for i, p in enumerate(reversed(parts)))
    try:
        out["user_s"] = float(out.pop("user"))
    except (TypeError, ValueError):
        out["user_s"] = None
    try:
        out["system_s"] = float(out.pop("system"))
    except (TypeError, ValueError):
        out["system_s"] = None
    out["wall_s"] = secs(out.pop("wall"))
    out["cpu_s"] = None if out["user_s"] is None or out["system_s"] is None else round(out["user_s"] + out["system_s"], 2)
    out["peak_rss_mb"] = None if out["rss_kb"] in (None, "") else round(int(out["rss_kb"]) / 1024, 1)
    out.pop("rss_kb")
    try:
        out["exit"] = int(out["exit"])
    except (TypeError, ValueError):
        out["exit"] = None
    return out


def run_layout(i, cap_gb, attempt, code_hash, runner_dir):
    """One layout in one capped process. Returns the runner record (the status is decided here)."""
    d = RUNS / f"layout_{i:02d}"
    d.mkdir(parents=True, exist_ok=True)
    result = d / "result.json"
    if result.exists():
        result.unlink()                                             # a stale result from an earlier attempt must not be read as this one's
    unit = f"layouts30_{i:02d}_{attempt}_{stamp()}"
    log_path = d / f"run_{attempt}_{stamp()}.log"
    cmd = ["systemd-run", "--user", "--scope", "-q", f"--unit={unit}", "-p", f"MemoryMax={cap_gb}G", "-p", "ManagedOOMPreference=omit",
           "/usr/bin/time", "-v", sys.executable, "experiments/layouts30_episode.py", "--layout", str(i), "--out", str(d)]
    log(f"RUN layout {i} ({attempt}, cap {cap_gb} GB): unit {unit}, log {log_path.name}")
    t0 = time.perf_counter()
    timed_out = False
    with open(log_path, "w") as lf:
        lf.write(f"=== command: {' '.join(cmd)}\n=== code {code_hash} at {time.strftime('%H:%M:%S')}\n")
        lf.flush()
        proc = subprocess.Popen(cmd, cwd=PROJECT_ROOT, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            proc.wait(timeout=CFG["layout_timeout_s"])
        except subprocess.TimeoutExpired:
            timed_out = True
            subprocess.run(["systemctl", "--user", "stop", unit + ".scope"], capture_output=True)
            try:
                os.killpg(proc.pid, 9)
            except ProcessLookupError:
                pass
            proc.wait()
    wall_runner = time.perf_counter() - t0
    text = log_path.read_text(errors="replace")
    tm = parse_time(text)
    rec = {"layout": i, "attempt": attempt, "cap_gb": cap_gb, "code": code_hash, "unit": unit, "log": str(log_path),
           "runner_wall_s": round(wall_runner, 1), "time": tm, "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    if timed_out:
        status = "timeout"
        outcome = "timeout"
        result_data = {"layout": i, "outcome": "timeout", "code_commit": code_hash, "limit_s": CFG["layout_timeout_s"]}
        tmp = d / "result.json.tmp"
        tmp.write_text(json.dumps(result_data, indent=1))
        os.replace(tmp, result)
    elif result.exists():
        status = "ok"
        outcome = json.loads(result.read_text()).get("outcome")
    else:
        killed = tm["exit"] in (137, -9) or "signal 9" in text or "Killed" in text
        if killed and attempt == "main":
            status, outcome = "oom_deferred", None
        elif killed:
            status, outcome = "oom_failed", None
        else:
            status, outcome = "error", None
    rec.update(status=status, outcome=outcome, exit=tm["exit"])
    if status == "error":
        rec["log_tail"] = text.splitlines()[-15:]
    rec["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    (d / f"runner_{attempt}.json").write_text(json.dumps(rec, indent=1, default=str))       # one record per attempt (the retry keeps the first)
    (d / "runner.json").write_text(json.dumps(rec, indent=1, default=str))                 # the latest attempt
    log(f"DONE layout {i} ({attempt}): status {status}, outcome {outcome}, cpu {tm['cpu_s']} s, wall {tm['wall_s']} s, peak {tm['peak_rss_mb']} MB")
    return rec


def load_status(i):
    p = RUNS / f"layout_{i:02d}" / "runner.json"
    return json.loads(p.read_text()) if p.exists() else None


def main():
    RUNS.mkdir(parents=True, exist_ok=True)
    code_hash = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, capture_output=True, text=True).stdout.strip()
    layouts_file = PROJECT_ROOT / "data" / "layouts30" / f"layouts30_seed{CFG['seed']}.json"
    meta_path = RUNS / "batch_meta.json"
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else {"started": time.strftime("%Y-%m-%d %H:%M:%S")}
    meta.update(code=code_hash, code_folder=str(PROJECT_ROOT), layout_file=str(layouts_file), layout_file_bytes=layouts_file.stat().st_size,
                cfg={k: CFG[k] for k in ("mem_floor_gb", "mem_check_s", "pause_check_s", "layout_cap_gb", "retry_cap_gb", "layout_timeout_s")})
    meta.setdefault("pause_total_s", 0.0)
    log(f"BATCH start: code {code_hash}, layout file {layouts_file}")
    n = CFG["n_ranges"] * CFG["per_range"]
    for i in range(n):
        st = load_status(i)
        if st and st["status"] in FINAL:
            log(f"skip layout {i}: already {st['status']} ({st.get('outcome')})")
            continue
        if st and st["status"] == "oom_deferred":
            continue                                                 # retried at the end
        meta["pause_total_s"] = round(meta["pause_total_s"] + wait_gate(f"layout {i}"), 1)
        (RUNS / "batch_meta.json").write_text(json.dumps(meta, indent=1, default=str))
        run_layout(i, CFG["layout_cap_gb"], "main", code_hash, RUNS)
    retry = [i for i in range(n) if (load_status(i) or {}).get("status") == "oom_deferred"]
    log(f"RETRY at the end: {len(retry)} layout(s) killed for memory: {retry}")
    for i in retry:
        meta["pause_total_s"] = round(meta["pause_total_s"] + wait_gate(f"layout {i} retry"), 1)
        run_layout(i, CFG["retry_cap_gb"], "retry", code_hash, RUNS)
    meta["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    (RUNS / "batch_meta.json").write_text(json.dumps(meta, indent=1, default=str))
    log(f"BATCH done: total pause {meta['pause_total_s']} s")


if __name__ == "__main__":
    main()
