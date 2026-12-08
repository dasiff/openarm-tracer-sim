#!/usr/bin/env python3
"""Test for experiments/run_capped.sh admission: shared memory budget, job count, reject, slice and no swap.

Uses tiny caps (0.4 GB) and a temporary lock dir, so it does not touch the real budget state.
It does use the real systemd slice sim.slice (~/.config/systemd/user/sim.slice), which must exist.
Takes about 40 s. Exit 0 on pass.
"""
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
WRAP = ROOT / "experiments" / "run_capped.sh"
fails = []


def check(name, ok):
    print(("PASS " if ok else "FAIL ") + name, flush=True)
    if not ok:
        fails.append(name)


def start(tmp, name, cap, secs, budget, extra=None):
    env = dict(os.environ, SIM_LOCK_DIR=str(tmp / "lock"), SIM_OLD_JOB_GB="0",
               SIM_ADMIT_HEADROOM_GB="0.1", SIM_POLL_S="2",
               SIM_BUDGET_GB=str(budget), CAP_GB=str(cap))
    env.update(extra or {})
    log = tmp / f"{name}.log"
    proc = subprocess.Popen(["bash", str(WRAP), str(log), "sleep", str(secs)], env=env,
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return proc, log


def start_cmd(tmp, name, args, cap=0.4, budget=1.0):
    """Runs one job to its end and returns (the wrapper's exit code, its log)."""
    env = dict(os.environ, SIM_LOCK_DIR=str(tmp / "lock"), SIM_OLD_JOB_GB="0",
               SIM_ADMIT_HEADROOM_GB="0.1", SIM_POLL_S="2", SIM_BUDGET_GB=str(budget), CAP_GB=str(cap))
    log = tmp / f"{name}.log"
    r = subprocess.run(["bash", str(WRAP), str(log)] + args, env=env, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=60)
    return r.returncode, log


def text(log):
    return log.read_text() if log.exists() else ""


def wait_for(pred, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.5)
    return False


def sleepers(secs):
    out = subprocess.run(["pgrep", "-f", "-x", f"sleep {secs}"], capture_output=True, text=True).stdout
    return [int(p) for p in out.split()]


def main():
    tmp = pathlib.Path(tempfile.mkdtemp(prefix="run_capped_test_"))
    procs = []
    try:
        # Phase 1: budget 1.0 GB. Two 0.4 GB jobs fit; a third must wait for them.
        a, la = start(tmp, "a", 0.4, 12, 1.0); procs.append(a)
        b, lb = start(tmp, "b", 0.4, 12, 1.0); procs.append(b)
        check("two jobs of 0.4 GB run together in a 1.0 GB budget",
              wait_for(lambda: len(sleepers(12)) >= 2, 10))

        pids = sleepers(12)
        if pids:
            rel = pathlib.Path(f"/proc/{pids[0]}/cgroup").read_text().split("::", 1)[1].strip()
            swap_max = (pathlib.Path("/sys/fs/cgroup") / rel.lstrip("/") / "memory.swap.max").read_text().strip()
            check("job runs in sim.slice", "sim.slice" in rel)
            check("job has no swap (memory.swap.max = 0)", swap_max == "0")
        else:
            check("job runs in sim.slice", False)
            check("job has no swap (memory.swap.max = 0)", False)

        c, lc = start(tmp, "c", 0.4, 3, 1.0); procs.append(c)
        check("third job waits for the budget",
              wait_for(lambda: "=== waiting" in text(lc), 8))

        d, ld = start(tmp, "d", 0.4, 3, 1.0, extra={"SIM_MAX_WAIT_S": "3"}); procs.append(d)
        try:
            rc = d.wait(timeout=30)
        except subprocess.TimeoutExpired:
            rc = None
        check("job is rejected after SIM_MAX_WAIT_S (exit 75, REJECTED in log)",
              rc == 75 and "REJECTED" in text(ld))

        a.wait(timeout=60); b.wait(timeout=60)
        rc_c = c.wait(timeout=60)
        check("waiting job starts after the others finish and exits 0",
              rc_c == 0 and "=== exit 0" in text(lc) and "=== admitted" in text(lc))

        # Phase 2: budget ample (10 GB as a test value), but at most 2 jobs at once: a third job waits on the count.
        e, le = start(tmp, "e", 0.1, 13, 10, extra={"SIM_MAX_JOBS": "2"}); procs.append(e)
        f, lf = start(tmp, "f", 0.1, 13, 10, extra={"SIM_MAX_JOBS": "2"}); procs.append(f)
        check("two jobs run together with SIM_MAX_JOBS=2",
              wait_for(lambda: len(sleepers(13)) >= 2, 10))
        g, lg = start(tmp, "g", 0.1, 1, 10, extra={"SIM_MAX_JOBS": "2"}); procs.append(g)
        check("third job waits on the job count although the budget fits",
              wait_for(lambda: "=== waiting" in text(lg), 8))
        e.wait(timeout=60); f.wait(timeout=60)
        check("job after the count frees up exits 0",
              g.wait(timeout=60) == 0 and "=== exit 0" in text(lg))

        # Phase 3: a cap above the whole budget can never start; it is refused at once.
        h, lh = start(tmp, "h", 2, 1, 1.0); procs.append(h)
        try:
            rc_h = h.wait(timeout=20)
        except subprocess.TimeoutExpired:
            rc_h = None
        check("cap above the whole budget is refused at once (exit 2)",
              rc_h == 2 and "above the whole budget" in text(lh))

        # Phase 4: the wrapper exits with the job's exit code, so a failing job cannot look like a pass (Dec 8).
        rc3, l3 = start_cmd(tmp, "exit3", ["sh", "-c", "exit 3"])
        check("a job that exits 3 gives the wrapper exit 3 (its log says exit 3)",
              rc3 == 3 and "=== exit 3" in text(l3))
        rc0, l0 = start_cmd(tmp, "exit0", ["true"])
        check("a job that exits 0 gives the wrapper exit 0",
              rc0 == 0 and "=== exit 0" in text(l0))
    finally:
        for p in procs:
            if p.poll() is None:
                p.kill()
        shutil.rmtree(tmp, ignore_errors=True)

    if fails:
        print(f"FAILED: {len(fails)} check(s): " + "; ".join(fails))
        return 1
    print("ALL PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
