"""Environment record for the bench baselines (decision M534).

A baseline CSV is valid only in the environment it was made in (numerical results depend on the BLAS thread count, the CPU,
the libraries). Every baseline therefore has a record next to it, <name>.environment.txt, written by this script.

    python experiments/env_record.py write <path>   write the record of this environment to <path>
    python experiments/env_record.py diff <path>    compare this environment with the record in <path>:
                                                    prints what changed; exit 0 = same, 4 = changed, 2 = record unreadable

Format: one "key: value" line per item, sorted by key, so a diff is line by line. Keys starting with "info." are written
but not compared (the code commit and the date). Items: the math-library thread pins, the CPU (count, model, lscpu fields,
flags), MuJoCo and numpy versions, numpy's BLAS build info, the Python packages (pip freeze of this venv), glibc and its
package version, OS and kernel, MUJOCO_GL.
"""

import datetime
import os
import platform
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
THREAD_VARS = ["OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"]
# lscpu fields whose value changes with frequency scaling, not with the machine: not recorded
LSCPU_SKIP = {"CPU MHz", "CPU max MHz", "CPU min MHz"}
EXIT_SAME, EXIT_CHANGED, EXIT_UNREADABLE = 0, 4, 2


def _run(args, cwd=None):
    try:
        out = subprocess.run(args, cwd=cwd, capture_output=True, text=True, timeout=120)
        return out.stdout if out.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def _flatten(prefix, obj, out):
    if isinstance(obj, dict):
        for k, v in obj.items():
            _flatten(f"{prefix}.{k}" if prefix else str(k), v, out)
    else:
        out[prefix] = str(obj)


def collect():
    """The record of the running environment, as {key: value}."""
    rec = {}
    rec["info.date"] = datetime.date.today().isoformat()
    commit = _run(["git", "rev-parse", "HEAD"], cwd=ROOT)
    rec["info.commit"] = commit.strip() if commit else "unknown"
    rec["python.version"] = sys.version.split()[0]
    for v in THREAD_VARS:
        rec[f"threads.{v}"] = os.environ.get(v, "unset")
    rec["env.MUJOCO_GL"] = os.environ.get("MUJOCO_GL", "unset")

    rec["cpu.count_online"] = str(os.cpu_count())
    rec["cpu.count_affinity"] = str(len(os.sched_getaffinity(0))) if hasattr(os, "sched_getaffinity") else "unknown"
    lscpu = _run(["lscpu"]) or ""
    for line in lscpu.splitlines():
        if ":" not in line:
            continue
        key, value = (s.strip() for s in line.split(":", 1))
        if key in LSCPU_SKIP:
            continue
        rec[f"cpu.lscpu.{key}"] = value

    import mujoco
    rec["mujoco.version"] = mujoco.__version__
    rec["numpy.version"] = np.__version__
    # numpy's build info (BLAS name and version, compilers); the dict form is numpy 2.x
    cfg = {}
    try:
        info = np.show_config(mode="dicts")
        _flatten("numpy.config", info.get("Build Dependencies", {}), cfg)
        _flatten("numpy.config.compilers", info.get("Compilers", {}), cfg)
    except TypeError:
        cfg["numpy.config"] = "show_config(mode='dicts') not available"
    rec.update(cfg)

    pip = _run([sys.executable, "-m", "pip", "freeze"]) or ""
    count = 0
    for line in pip.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        m = re.match(r"^([A-Za-z0-9_.\-]+)==(.+)$", line)
        if m:
            rec[f"pip.{m.group(1)}"] = m.group(2)
        else:                       # editable installs, URLs: the whole line is the value
            rec[f"pip.{re.split(r'[ @]', line, maxsplit=1)[0]}"] = line
        count += 1
    rec["pip.count"] = str(count)

    rec["libc.glibc"] = os.confstr("CS_GNU_LIBC_VERSION") or "unknown"
    dpkg = _run(["dpkg-query", "-W", "-f=${Version}", "libc6"])
    rec["libc.package_libc6"] = dpkg.strip() if dpkg else "unknown"
    rel = {}
    try:
        with open("/etc/os-release") as f:
            for line in f:
                if "=" in line:
                    k, v = line.rstrip().split("=", 1)
                    rel[k] = v.strip('"')
    except OSError:
        pass
    rec["os.release"] = rel.get("PRETTY_NAME", "unknown")
    rec["os.kernel"] = platform.release()
    rec["os.machine"] = platform.machine()
    return rec


def format_record(rec):
    return "".join(f"{k}: {rec[k]}\n" for k in sorted(rec))


def parse_record(text):
    rec = {}
    for line in text.splitlines():
        if ": " in line:
            k, v = line.split(": ", 1)
            rec[k] = v
        elif line.endswith(":"):
            rec[line[:-1]] = ""
    return rec


def diff(recorded, current):
    """The compared items that differ: a list of (key, recorded value, current value); None means absent. info.* is not compared."""
    keys = sorted(k for k in set(recorded) | set(current) if not k.startswith("info."))
    return [(k, recorded.get(k), current.get(k)) for k in keys if recorded.get(k) != current.get(k)]


def describe(changes, limit=160):
    lines = []
    for k, old, new in changes:
        o = "(absent)" if old is None else old
        n = "(absent)" if new is None else new
        if len(o) > limit:
            o = o[:limit] + "..."
        if len(n) > limit:
            n = n[:limit] + "..."
        lines.append(f"  {k}: {o} -> {n}")
    return lines


def main(argv):
    if len(argv) != 2 or argv[0] not in ("write", "diff"):
        print(__doc__)
        return 2
    cmd, path = argv
    current = collect()
    if cmd == "write":
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            f.write(format_record(current))
        os.replace(tmp, path)
        print(f"wrote {path} ({len(current)} items)")
        return EXIT_SAME
    try:
        with open(path) as f:
            recorded = parse_record(f.read())
    except OSError as e:
        print(f"env_record: cannot read {path}: {e}", file=sys.stderr)
        return EXIT_UNREADABLE
    changes = diff(recorded, current)
    if not changes:
        print(f"environment matches {path}")
        return EXIT_SAME
    print(f"environment changed since {path} ({len(changes)} item(s)):")
    print("\n".join(describe(changes)))
    return EXIT_CHANGED


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
