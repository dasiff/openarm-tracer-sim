"""Facts for the test-suite audit (one row per test in experiments/run_tests.sh). Reads only; runs no test and no simulation.

usage: python experiments/test_suite_audit.py [--out PATH.csv] [--ovn-tag TAG] [--main-tag TAG]

For each test in the run list it collects: the command the runner gives it; the last exit code, wall time and peak RSS in the
suite logs (data/logs/suite_<tag>_*.log, with the rerun of timed-out tests taking precedence); the median wall time from
experiments/test_medians.csv; the src modules the test imports; its docstring's first sentence; the git commits that touch its
file; the commits whose message names it and that also mention a failure; and the docs/reports files that name it.
Judgments (what it protects, overlap, VLA impact, retirement) are not made here; they are written in the audit report.
"""
import argparse
import ast
import csv
import glob
import os
import re
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
MAIN_LOGS = "/home/vboxuser/projects/openarm-tracer-sim/data/logs"   # suite logs are git-ignored; they live in the main checkout (override with --logs)
FAIL_WORDS = re.compile(r"\bFAIL|fail|caught|catch|regress|broke|went red|wrong", re.I)


def parse_runner(path):
    """(ordered list of (name, command_args, group), big6 set, stray tokens) from experiments/run_tests.sh."""
    text = open(path).read()
    tests, seen = [], set()
    args_for = {}
    for m in re.finditer(r'(\w+(?:\|\w+)*)\) run "\$t" python experiments/\$t\.py ([^;]*);', text):
        for n in m.group(1).split("|"):
            args_for[n] = m.group(2).strip()
    lm = re.search(r"for t in (.*?); do(.*)", text, re.S)
    loop_names = [tok for tok in lm.group(1).split() if re.fullmatch(r"\w+", tok)]
    stray = re.match(r"\s*(\S+)", lm.group(2)).group(1)
    for n in loop_names:
        tests.append((n, args_for.get(n, ""), "loop"))
    for m in re.finditer(r"^run (\S+) python (\S+)(.*)$", text, re.M):
        name, script, rest = m.group(1), m.group(2), re.sub(r"\s+#.*$", "", m.group(3)).strip()
        tests.append((name, rest, "run:" + script))
    big = set(re.search(r'BIG6=" (.*?) "', text).group(1).split())
    out, names = [], set()
    for name, args, group in tests:
        if name in names:
            continue
        names.add(name)
        out.append((name, args, group))
    return out, big, stray


def script_of(name, group):
    if group.startswith("run:"):
        return group[4:]
    return f"experiments/{name}.py"


def wall_seconds(s):
    parts = [float(p) for p in s.split(":")]
    sec = 0.0
    for p in parts:
        sec = sec * 60 + p
    return sec


def log_facts(path):
    """(wall seconds or None, peak RSS in GB or None) from a /usr/bin/time -v block in a suite log."""
    if not os.path.exists(path):
        return None, None
    text = open(path, errors="replace").read()
    el = re.findall(r"Elapsed \(wall clock\) time .*?: (\S+)", text)
    rss = re.findall(r"Maximum resident set size \(kbytes\): (\d+)", text)
    wall = wall_seconds(el[-1]) if el else None
    peak = int(rss[-1]) / 1048576 if rss else None
    return wall, peak


def summary_exits(paths):
    """last 'exit N' line per test name over the given summary files, in order."""
    out = {}
    for p in paths:
        if not os.path.exists(p):
            continue
        for line in open(p, errors="replace"):
            m = re.match(r"=== (\S+) exit (\d+)(.*)", line)
            if m:
                out[m.group(1)] = (int(m.group(2)), m.group(3).strip()[:60])
            if "SKIPPED" in line:
                m2 = re.match(r"=== (\S+) SKIPPED", line)
                if m2:
                    out[m2.group(1)] = ("skipped", "")
    return out


def suite_facts(logs, tag, name, rerun_tag=None):
    """(exit, wall, peak, source) for one test in one suite; a rerun of a timed-out test replaces the first run."""
    summ = [os.path.join(logs, f"suite_{tag}_summary.txt")]
    if rerun_tag:
        summ.append(os.path.join(logs, f"suite_{rerun_tag}_summary.txt"))
    ex = summary_exits(summ)
    code = ex.get(name, (None, ""))[0]
    wall, peak = log_facts(os.path.join(logs, f"suite_{tag}_{name}.log"))
    src = "run"
    if rerun_tag:
        w2, p2 = log_facts(os.path.join(logs, f"suite_{rerun_tag}_{name}.log"))
        if w2 is not None:
            wall, peak, src = w2, p2, "rerun"
    return code, wall, peak, src


def read_medians(path):
    out = {}
    if os.path.exists(path):
        for row in csv.DictReader(open(path)):
            out[row["test"]] = (row["median_s"], row["n_runs"])
    return out


def src_imports(path):
    if not os.path.exists(path):
        return []
    text = open(path, errors="replace").read()
    mods = set()
    for m in re.finditer(r"^\s*from src\.(\w+) import|^\s*import src\.(\w+)", text, re.M):
        mods.add(m.group(1) or m.group(2))
    for m in re.finditer(r"^\s*from src import ([^\n(]+)", text, re.M):
        for part in m.group(1).split(","):
            name = part.strip().split(" as ")[0].strip()
            if re.fullmatch(r"\w+", name):
                mods.add(name)
    return sorted(mods)


def docstring_first(path):
    if not os.path.exists(path):
        return ""
    try:
        doc = ast.get_docstring(ast.parse(open(path, errors="replace").read())) or ""
    except SyntaxError:
        doc = ""
    if not doc:
        # no docstring: first comment line after the shebang / code header
        for line in open(path, errors="replace"):
            if line.startswith("#") and "Code generated" not in line and len(line) > 3:
                return line.lstrip("# ").strip()[:200]
        return ""
    first = " ".join(doc.split())
    m = re.match(r"(.+?[.!?])(\s|$)", first)
    return (m.group(1) if m else first)[:200]


def git(args):
    return subprocess.run(["git", "-C", REPO] + args, capture_output=True, text=True).stdout


def git_facts(script, name):
    hashes = git(["log", "--format=%h", "--", script]).split()
    msgs = git(["log", "-i", "--fixed-strings", f"--grep={name}", "--format=%x1e%h%x1f%s%x1f%b"]).split("\x1e")
    mention, fail_mention, fail_src = 0, 0, []
    for rec in msgs:
        if not rec.strip():
            continue
        parts = rec.split("\x1f")
        h, subj, body = parts[0].strip(), parts[1] if len(parts) > 1 else "", parts[2] if len(parts) > 2 else ""
        mention += 1
        if FAIL_WORDS.search(subj + " " + body):
            fail_mention += 1
            touched = git(["show", "--name-only", "--format=", h]).split()
            if any(t.startswith("src/") for t in touched):
                fail_src.append(f"{h} {subj[:70]}")
    return {
        "script_commits": len(hashes),
        "first_commit": hashes[-1] if hashes else "",
        "last_commit": hashes[0] if hashes else "",
        "mention_commits": mention,
        "fail_mentions": fail_mention,
        "fail_mentions_touching_src": len(fail_src),
        "fail_src_examples": " ; ".join(fail_src[:3]),
    }


def report_mentions(name):
    files = []
    for p in sorted(glob.glob(os.path.join(REPO, "docs", "reports", "*.md"))):
        if name in open(p, errors="replace").read():
            files.append(os.path.basename(p))
    return len(files), " ".join(files[:3])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", help="write the CSV here (default: print the summary only)")
    ap.add_argument("--ovn-tag", default="ovn_main3b3bf20")
    ap.add_argument("--main-tag", default="main84fdef2")
    ap.add_argument("--logs", default=MAIN_LOGS, help="directory with the suite logs")
    a = ap.parse_args()
    logs = a.logs

    tests, big, stray = parse_runner(os.path.join(REPO, "experiments", "run_tests.sh"))
    medians = read_medians(os.path.join(REPO, "experiments", "test_medians.csv"))
    rows = []
    for name, args, group in tests:
        script = script_of(name, group)
        spath = os.path.join(REPO, script)
        ovn_code, ovn_wall, ovn_peak, ovn_src = suite_facts(logs, a.ovn_tag, name, rerun_tag=a.ovn_tag + "_rerun6")
        m_code, m_wall, m_peak, _ = suite_facts(logs, a.main_tag, name)
        med, nruns = medians.get(name, ("", ""))
        row = {
            "test": name,
            "script": script,
            "args": args,
            "runner_group": "BIG6 (6 GB, alone)" if name in big else "4 GB",
            "file_exists": os.path.exists(spath),
            "ovn_exit": ovn_code,
            "ovn_wall_s": round(ovn_wall, 1) if ovn_wall is not None else "",
            "ovn_from": ovn_src,
            "ovn_peak_gb": round(ovn_peak, 2) if ovn_peak is not None else "",
            "median_s": med,
            "median_n": nruns,
            "main84_exit": m_code if m_code is not None else "",
            "main84_wall_s": round(m_wall, 1) if m_wall is not None else "",
            "main84_peak_gb": round(m_peak, 2) if m_peak is not None else "",
            "src_modules": " ".join(src_imports(spath)),
            "docstring": docstring_first(spath),
        }
        row.update(git_facts(script, name))
        nrep, rep_ex = report_mentions(name)
        row["report_files"] = nrep
        row["report_examples"] = rep_ex
        rows.append(row)

    total_ovn = sum(r["ovn_wall_s"] for r in rows if isinstance(r["ovn_wall_s"], float))
    print(f"tests in run_tests.sh: {len(rows)}  (loop + run lines; stray token after 'do' in the loop: {stray!r}, "
          f"file exists: {os.path.exists(os.path.join(REPO, 'experiments', stray + '.py'))})")
    print(f"sum of ovn wall times (single run each): {total_ovn/60:.1f} min; BIG6 count: {sum(1 for r in rows if r['runner_group'].startswith('BIG'))}")
    print(f"exit codes in {a.ovn_tag}: " + ", ".join(f"{k}={sum(1 for r in rows if r['ovn_exit']==k)}" for k in sorted({r['ovn_exit'] for r in rows}, key=str)))
    if a.out:
        with open(a.out, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"wrote {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
