"""Background runner of the 30-layout batch (task brief 2026-12-03, sections 3 and 5; decisions-log M402).

Phase 1 (main batch): one layout after another, each in its own capped process (experiments/layouts30_episode.py through experiments/run_capped.sh).
Phase 2 (lean pedestal pass, queued after phase 1 in the same runner): for every layout with a stance, the winner spot, then (for every layout)
the rejected spot (experiments/layouts30_pedestal.py), each in its own capped process. Winners of all layouts run first, then the rejected spots.
Both phases run from the frozen code folder this runner is started in (a git worktree at one committed hash). Results go to the runs folder
(config LAYOUT30_CFG runs_dir), outside the repo.

Memory rule (David 2026-12-03): before each process starts, read MemAvailable. Its cap is min(cap_max_gb, MemAvailable - cap_headroom_gb).
Only when that cap would be below cap_min_gb, wait (check every mem_check_s). Every wait is logged in pauses.jsonl and counted in the pause time.
A process killed for memory is marked oom_deferred with the cap it had. At the end of each phase it is retried once, with
min(retry_cap_max_gb, MemAvailable - cap_headroom_gb) at that time.

Other rules (brief section 3): PAUSE file (checked every pause_check_s while waiting; a running process is never interrupted), resumable (a
process with a final status is skipped), layout_timeout_s wall-clock limit (recorded as "timeout"), and the peak memory (largest process, from
/usr/bin/time -v) and the CPU and wall time of every run are written to the result file.

Run it from the worktree, in the tmux session layouts30, under nice and ionice:
    cd ~/runs/layouts30_code && source .venv/bin/activate && nice -n 19 ionice -c3 python experiments/layouts30_batch.py
Pause: touch ~/runs/layouts30/PAUSE (the running process finishes first); resume: rm it.
"""
import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src.task_config import LAYOUT30_CFG as CFG  # noqa: E402

RUNS = Path(os.environ.get("LAYOUT30_RUNS_DIR", CFG["runs_dir"])).expanduser()     # the environment override lets a rerun keep its own folder (2026-12-08 neck rerun)
PAUSE = RUNS / "PAUSE"
FINAL = {"ok", "timeout", "error", "oom_failed"}          # runner statuses that are not retried
SPOTS = ("winner", "rejected")
TIME_LABELS = {"user": "User time (seconds)", "system": "System time (seconds)", "wall": "Elapsed (wall clock) time (h:mm:ss or m:ss)",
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


def write_json(path, rec):
    tmp = Path(str(path) + ".tmp")
    tmp.write_text(json.dumps(rec, indent=1, default=str))
    os.replace(tmp, path)


def mem_available_gb():
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) / (1024 ** 2)            # kB to GiB, as free -h shows
    raise RuntimeError("no MemAvailable in /proc/meminfo")


def cap_now(max_gb):
    """The cap a process would get now: the smaller of the max and MemAvailable minus the headroom (GB)."""
    return round(min(max_gb, mem_available_gb() - CFG["cap_headroom_gb"]), 2)


def wait_for_start(what, max_gb):
    """Waits while PAUSE exists or the cap would be below cap_min_gb. Returns (cap in GB, seconds waited)."""
    start, reasons = None, []
    while True:
        if PAUSE.exists():
            reason = "PAUSE file"
        else:
            cap = cap_now(max_gb)
            if cap >= CFG["cap_min_gb"]:
                break
            reason = f"memory: cap would be {cap} GB ({mem_available_gb():.2f} GB available), below {CFG['cap_min_gb']} GB"
        if start is None:
            start = time.time()
            log(f"WAIT start before {what}: {reason}")
        if not reasons or reasons[-1] != reason:
            reasons.append(reason)
            log(f"WAIT before {what}: {reason}")
        time.sleep(CFG["mem_check_s"] if reason.startswith("memory") else CFG["pause_check_s"])
    waited = 0.0 if start is None else time.time() - start
    if start is not None:
        log(f"WAIT end before {what}: waited {waited:.0f} s, cap {cap} GB")
        append_json(RUNS / "pauses.jsonl", {"what": what, "seconds": round(waited, 1), "reasons": reasons,
                                            "end": time.strftime("%Y-%m-%d %H:%M:%S")})
    return cap, waited


def parse_time(text):
    """The /usr/bin/time -v figures: CPU seconds (user + system, children included), wall seconds, peak resident memory (MB), exit status."""
    def field(label):
        m = re.search(re.escape(label) + r"[:\s]*(.*)", text)
        return m.group(1).strip() if m else None

    def to_float(s):
        try:
            return float(s)
        except (TypeError, ValueError):
            return None

    user, system = to_float(field(TIME_LABELS["user"])), to_float(field(TIME_LABELS["system"]))
    wall_txt = field(TIME_LABELS["wall"])
    wall = None
    if wall_txt:
        parts = [float(p) for p in wall_txt.split(":")]
        wall = sum(p * 60 ** i for i, p in enumerate(reversed(parts)))
    rss = field(TIME_LABELS["rss_kb"])
    exit_txt = field(TIME_LABELS["exit"])
    return {"cpu_s": None if user is None or system is None else round(user + system, 2), "user_s": user, "system_s": system,
            "wall_s": None if wall is None else round(wall, 1),
            "peak_rss_mb": None if not rss else round(int(rss) / 1024, 1),
            "exit": int(exit_txt) if exit_txt and exit_txt.lstrip("-").isdigit() else None}


def names(spot):
    """File names for one process: the episode (spot None) keeps the names of the main batch; a pedestal spot has its own."""
    if spot is None:
        return "result.json", "runner.json", "runner_{attempt}.json", "episode"
    return f"pedestal_{spot}.json", f"pedestal_{spot}_runner.json", f"pedestal_{spot}_runner_{{attempt}}.json", f"pedestal_{spot}"


def run_process(i, spot, max_gb, attempt, code_hash):
    """One layout (spot None) or one pedestal spot, in one capped process through run_capped.sh. Returns the runner record."""
    d = RUNS / f"layout_{i:02d}"
    d.mkdir(parents=True, exist_ok=True)
    out_name, latest_name, attempt_name, tag = names(spot)
    out_file = d / out_name
    if out_file.exists():
        out_file.unlink()                                           # a stale result must not be read as this attempt's
    cap, waited = wait_for_start(f"layout {i} {tag} ({attempt})", max_gb)
    log_path = d / f"run_{tag}_{attempt}_{stamp()}.log"
    if spot is None:
        inner = ["python", "experiments/layouts30_episode_p3h.py", "--layout", str(i), "--out", str(d)]
    else:
        inner = ["python", "experiments/layouts30_pedestal.py", "--layout", str(i), "--spot", spot, "--folder", str(d), "--out", str(out_file)]
    cmd = ["bash", "experiments/run_capped.sh", str(log_path)] + inner
    env = dict(os.environ, CAP_GB=str(cap))
    log(f"RUN layout {i} {tag} ({attempt}, cap {cap} GB): log {log_path.name}")
    t0 = time.perf_counter()
    timed_out = False
    proc = subprocess.Popen(cmd, cwd=PROJECT_ROOT, env=env, start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        proc.wait(timeout=CFG["layout_timeout_s"])
    except subprocess.TimeoutExpired:
        timed_out = True
        os.killpg(proc.pid, signal.SIGKILL)                          # the whole group: run_capped.sh, systemd-run and the python process
        proc.wait()
    wall_runner = round(time.perf_counter() - t0, 1)
    text = log_path.read_text(errors="replace") if log_path.exists() else ""
    tm = parse_time(text)
    rec = {"layout": i, "stage": tag, "attempt": attempt, "cap_gb": cap, "cap_wait_s": round(waited, 1), "code": code_hash, "log": str(log_path),
           "runner_wall_s": wall_runner, "time": tm, "peak_rss_mb": tm["peak_rss_mb"], "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    if timed_out:
        status, outcome = "timeout", "timeout"
        write_json(out_file, {"layout": i, "stage": tag, "outcome": "timeout", "error": "timeout", "code_commit": code_hash, "limit_s": CFG["layout_timeout_s"]})
    elif out_file.exists():
        status = "ok"
        outcome = json.loads(out_file.read_text()).get("outcome") if spot is None else None
    else:
        killed = tm["exit"] in (137, -9) or "signal 9" in text or "Killed" in text
        if killed:
            status, outcome = ("oom_deferred", None) if attempt == "main" or attempt == "pedestal" else ("oom_failed", None)
        else:
            status, outcome = "error", None
    if out_file.exists():                                            # the peak memory and the cap go into the result file too
        r = json.loads(out_file.read_text())
        r.update(peak_rss_mb=tm["peak_rss_mb"], cap_gb=cap, cpu_s=tm["cpu_s"], wall_s=tm["wall_s"], attempt=attempt)
        write_json(out_file, r)
    rec.update(status=status, outcome=outcome, exit=tm["exit"])
    if status == "error":
        rec["log_tail"] = text.splitlines()[-15:]
    rec["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    write_json(d / attempt_name.format(attempt=attempt), rec)        # one record per attempt (the retry keeps the first)
    write_json(d / latest_name, rec)                                # the latest attempt
    log(f"DONE layout {i} {tag} ({attempt}): status {status}, outcome {outcome}, cap {cap} GB, peak {tm['peak_rss_mb']} MB, "
        f"cpu {tm['cpu_s']} s, wall {tm['wall_s']} s")
    return rec


def load_status(i, spot=None):
    _, latest_name, _, _ = names(spot)
    p = RUNS / f"layout_{i:02d}" / latest_name
    return json.loads(p.read_text()) if p.exists() else None


def has_stance(i):
    """True when the main batch found a stance for layout i (its episode ran)."""
    st = load_status(i)
    if not st or st["status"] != "ok":
        return False
    res = RUNS / f"layout_{i:02d}" / "result.json"
    return json.loads(res.read_text()).get("outcome") != "no_stance"


def run_phase(label, items, max_gb, code_hash, meta, spot=None):
    """Runs the items (layout indexes) of one phase, then retries the ones killed for memory once with the largest cap."""
    for i in items:
        st = load_status(i, spot)
        if st and st["status"] in FINAL:
            log(f"skip layout {i} {label}: already {st['status']} ({st.get('outcome')})")
            continue
        if st and st["status"] == "oom_deferred":
            continue                                                 # retried at the end of the phase
        run_process(i, spot, max_gb, "main" if spot is None else "pedestal", code_hash)
        write_json(RUNS / "batch_meta.json", meta)
    retry = [i for i in items if (load_status(i, spot) or {}).get("status") == "oom_deferred"]
    log(f"RETRY at the end of {label}: {len(retry)} process(es) killed for memory: {retry}")
    for i in retry:
        run_process(i, spot, CFG["retry_cap_max_gb"], "retry", code_hash)
        write_json(RUNS / "batch_meta.json", meta)


def pause_total_s():
    """The sum of every wait episode (pauses.jsonl)."""
    p = RUNS / "pauses.jsonl"
    return round(sum(json.loads(x)["seconds"] for x in p.read_text().splitlines()), 1) if p.exists() else 0.0


def main():
    RUNS.mkdir(parents=True, exist_ok=True)
    code_hash = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, capture_output=True, text=True).stdout.strip()
    layouts_file = PROJECT_ROOT / "data" / "layouts30" / f"layouts30_seed{CFG['seed']}.json"
    meta_path = RUNS / "batch_meta.json"
    meta = json.loads(meta_path.read_text()) if meta_path.exists() else {"started": time.strftime("%Y-%m-%d %H:%M:%S")}
    meta.update(code=code_hash, code_folder=str(PROJECT_ROOT), layout_file=str(layouts_file), layout_file_bytes=layouts_file.stat().st_size,
                cfg={k: CFG[k] for k in ("cap_max_gb", "cap_headroom_gb", "cap_min_gb", "retry_cap_max_gb", "mem_check_s", "pause_check_s",
                                         "layout_timeout_s")})
    log(f"BATCH start: code {code_hash}, layout file {layouts_file}, MemAvailable {mem_available_gb():.2f} GB")
    n = CFG["n_ranges"] * CFG["per_range"]
    run_phase("main batch", range(n), CFG["cap_max_gb"], code_hash, meta)
    meta["pause_total_s"] = pause_total_s()
    write_json(meta_path, meta)
    # phase 2: the lean pedestal pass; the winners of all layouts first, then the rejected spots
    with_stance = [i for i in range(n) if has_stance(i)]
    log(f"PEDESTAL pass: {len(with_stance)} layouts with a stance")
    for spot in SPOTS:
        run_phase(f"pedestal {spot}", with_stance, CFG["cap_max_gb"], code_hash, meta, spot=spot)
        meta["pause_total_s"] = pause_total_s()
        write_json(meta_path, meta)
    meta["pause_total_s"] = pause_total_s()
    meta["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    write_json(meta_path, meta)
    log(f"BATCH done: total pause {meta['pause_total_s']} s")


if __name__ == "__main__":
    main()
