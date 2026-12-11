#!/usr/bin/env python3
"""Split the test suite into one-alone jobs and two lanes, from a reference run's text logs.

Text only (standard library): this reads data/logs summaries and per-test logs. It never imports mujoco or src/.

usage: python experiments/suite_lanes.py --jobs JOBS --ref-tag REFTAG [--extra-ref TAG ...] --logs data/logs --out OUTDIR [--small-gb 3.3]

JOBS: the output of `LIST_ONLY=1 bash experiments/run_tests.sh`, one `name|command` line per test.
Durations: from data/logs/suite_<REFTAG>_summary.txt (start and exit times); if a test has no exit line
there, from the "Elapsed (wall clock) time" line of its log. Peak memory: "Maximum resident set size"
in data/logs/suite_<REFTAG>_<name>.log.
--extra-ref TAG (repeatable): another reference run, e.g. a rerun of tests that were killed by the cap. For a
job that has a peak in it, that peak and its duration replace the main reference's (a later --extra-ref wins).
Caps for ALONE (big) jobs: always 6 GB (M542). Lane jobs: measured peak x 1.25 + 0.5 GB, at most 4 GB.
Writes OUTDIR/alone.txt (JOBS order), OUTDIR/lane1.txt and OUTDIR/lane2.txt (longest first), each line
`name|cap|command`, and prints a table with the estimated totals.
"""
import argparse
import math
import os
import re
import sys

# Tests that always run alone, whatever their memory (a wall-time check, a real-time paced loop, a 6 GB test).
ALWAYS_ALONE = {"arm_collision_test", "cc_loop_tests", "command_bridge_test"}
# Tests whose cgroup was killed at 4 GB although one process's peak RSS is ~2.6 GB (suite ovn_main3b3bf20, 2026-12-11; the cgroup counts more than that RSS):
# always alone, at BIG_CAP_GB.
FORCE_BIG = {"safety_filter_spec_test", "safety_filter_sequential_push_test"}

# Tests that share a writable cache file and must NOT run at the same time. Members that are lane jobs
# are put into the same lane as one unit (summed duration), so they run one after another there.
SAME_LANE = [
    ["localization_map_test", "localizer_test", "self_orientation_test"],
    ["llm_calls_test", "vlm_checker_test", "grounding_test", "orchestrator_retry_test",
     "mpvi_postprocess_test", "mpvi_monitor_test"],
]

BIG_CAP_GB = 6.0          # GB: the cap of every ALONE (big) test, which runs with nothing beside it. David 2026-12-11 approved 6 GB for the big tests, run alone: at 4 GB the
                          # cgroup killed full_check, nav_pipeline_follow, mpvi_pipeline, safety_filter_spec, safety_filter_sequential_push and, once, stance_select_pipeline. [M542]
SMALL_GB_DEFAULT = 3.3    # GB: a test whose reference peak is at or below this runs in a lane (two at once, each capped at LANE_CAP_MAX_GB); above it the test is big and runs alone.
                          # David 2026-12-11: 3.0 -> 3.3 (estimated suite wall about 7967 s instead of 10338 s on the ovn_main3b3bf20 times). [M544]
LANE_CAP_MAX_GB = 4.0     # a lane job's cap never goes above 4 GB (house rule)
UNKNOWN_DUR_S = 300       # balancing estimate for a test with no duration in the reference run (as split.py)
DAY_S = 86400

START_RE = re.compile(r"^=== (\S+) start (\d+):(\d+):(\d+)")
EXIT_RE = re.compile(r"^=== (\S+) exit (\d+) at (\d+):(\d+):(\d+)")
RSS_RE = re.compile(r"Maximum resident set size \(kbytes\): (\d+)")
ELAPSED_RE = re.compile(r"Elapsed \(wall clock\) time \(h:mm:ss or m:ss\): (?:(\d+):)?(\d+):(\d+(?:\.\d+)?)")


def die(msg, code=2):
    print(f"suite_lanes: {msg}", file=sys.stderr)
    sys.exit(code)


def clock(h, m, s):
    return int(h) * 3600 + int(m) * 60 + int(s)


def summary_durations(path):
    """name -> seconds from its last complete start/exit pair in a run_tests summary."""
    dur, start = {}, {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = START_RE.match(line)
            if m:
                start[m[1]] = clock(m[2], m[3], m[4])
                continue
            m = EXIT_RE.match(line)
            if m and m[1] in start:
                d = clock(m[3], m[4], m[5]) - start.pop(m[1])
                if d < 0:  # crossed midnight
                    d += DAY_S
                dur[m[1]] = d
    return dur


def log_facts(path):
    """(peak RSS in GB or None, elapsed seconds or None) from a per-test log."""
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        return None, None
    rss = RSS_RE.findall(text)
    peak = int(rss[-1]) / 1048576 if rss else None
    el = ELAPSED_RE.findall(text)
    elapsed = None
    if el:
        h, m, s = el[-1]
        elapsed = (int(h) if h else 0) * 3600 + int(m) * 60 + float(s)
    return peak, elapsed


def read_jobs(path):
    jobs = []
    with open(path, encoding="utf-8") as f:
        for n, line in enumerate(f, 1):
            line = line.rstrip("\n")
            if not line.strip():
                continue
            if "|" not in line:
                die(f"{path} line {n}: expected name|command")
            name, cmd = line.split("|", 1)
            jobs.append((name.strip(), cmd.strip()))
    if not jobs:
        die(f"no jobs in {path}")
    return jobs


def load_ref(logs, tag):
    """name -> seconds from a reference run's summary; {} (with a warning) if the summary is missing."""
    path = os.path.join(logs, f"suite_{tag}_summary.txt")
    if os.path.exists(path):
        return summary_durations(path)
    print(f"suite_lanes: WARNING no reference summary {path}; its durations are not used", file=sys.stderr)
    return {}


def ref_facts(logs, tag, name, durations):
    """(peak GB or None, duration s or None) of one job in one reference run."""
    peak, elapsed = log_facts(os.path.join(logs, f"suite_{tag}_{name}.log"))
    dur = durations.get(name)
    if dur is None and elapsed is not None:
        dur = int(round(elapsed))
    return peak, dur


def alone_cap(name, peak):
    """cap for an ALONE (big) job: always BIG_CAP_GB, 6 GB (M542). The arguments stay for the call site."""
    return BIG_CAP_GB


def lane_cap(peak):
    """measured peak x 1.25 + 0.5 GB, rounded up to 0.1 GB, never above LANE_CAP_MAX_GB."""
    return min(LANE_CAP_MAX_GB, math.ceil(round((peak * 1.25 + 0.5) * 10, 6)) / 10)


def fmt_cap(c):
    return f"{c:g}"  # 4.0 -> "4", 1.9 -> "1.9"


def main():
    ap = argparse.ArgumentParser(description="Split suite jobs into alone / lane1 / lane2 from a reference run.")
    ap.add_argument("--jobs", required=True, help="file of name|command lines (LIST_ONLY=1 run_tests.sh output)")
    ap.add_argument("--ref-tag", required=True, help="TAG of the reference run in --logs")
    ap.add_argument("--logs", default="data/logs", help="directory with suite_<TAG>_* files")
    ap.add_argument("--out", required=True, help="directory to write alone.txt, lane1.txt, lane2.txt")
    ap.add_argument("--small-gb", type=float, default=SMALL_GB_DEFAULT, help="peak above this GB runs alone (default SMALL_GB_DEFAULT, M544)")
    ap.add_argument("--extra-ref", action="append", default=[], metavar="TAG",
                    help="another reference run (repeatable); a job it has a peak for takes that peak and duration (later ones win)")
    a = ap.parse_args()

    jobs = read_jobs(a.jobs)
    names = [n for n, _ in jobs]

    main_dur = load_ref(a.logs, a.ref_tag)
    extra_dur = {tag: load_ref(a.logs, tag) for tag in a.extra_ref}
    from_extra = {tag: [] for tag in a.extra_ref}   # extra TAG -> jobs whose numbers came from it

    group_of = {}
    for gi, group in enumerate(SAME_LANE):
        for n in group:
            group_of[n] = gi

    info = []
    for name, cmd in jobs:
        peak, dur = ref_facts(a.logs, a.ref_tag, name, main_dur)
        winner = None   # the last extra reference that has a peak for this job
        for tag in a.extra_ref:
            xpeak, xdur = ref_facts(a.logs, tag, name, extra_dur[tag])
            if xpeak is not None:
                peak, winner = xpeak, tag
                dur = xdur if xdur is not None else dur   # an extra with a peak but no duration keeps the main duration
        if winner is not None:
            from_extra[winner].append(name)
        if peak is None or peak > a.small_gb or name in ALWAYS_ALONE or name in FORCE_BIG:
            cls = "ALONE"
            cap = alone_cap(name, peak)
        else:
            cls = "LANE"
            cap = lane_cap(peak)
        info.append({"name": name, "cmd": cmd, "peak": peak, "dur": dur,
                     "dur_eff": dur if dur is not None else UNKNOWN_DUR_S, "cls": cls, "cap": cap, "lane": None})

    # lane units: a SAME_LANE group's lane jobs are one unit; other lane jobs are single units
    units, unit_of_group = [], {}
    for j in info:
        if j["cls"] != "LANE":
            continue
        gi = group_of.get(j["name"])
        if gi is None:
            units.append([j])
        elif gi in unit_of_group:
            unit_of_group[gi].append(j)
        else:
            unit_of_group[gi] = [j]
            units.append(unit_of_group[gi])

    def unit_dur(u):
        return sum(j["dur_eff"] for j in u)

    # longest unit first, each to the currently lighter lane
    load, lanes = [0, 0], [[], []]
    for u in sorted(units, key=lambda u: -unit_dur(u)):
        k = 0 if load[0] <= load[1] else 1
        lanes[k].extend(u)
        load[k] += unit_dur(u)
    for k in (0, 1):
        lanes[k].sort(key=lambda j: -j["dur_eff"])  # longest first within the lane (stable)
        for j in lanes[k]:
            j["lane"] = k + 1

    alone = [j for j in info if j["cls"] == "ALONE"]
    alone_lines = [f"{j['name']}|{fmt_cap(j['cap'])}|{j['cmd']}" for j in alone]
    lane_lines = {k + 1: [f"{j['name']}|{fmt_cap(j['cap'])}|{j['cmd']}" for j in lanes[k]] for k in (0, 1)}

    # checks before anything is written: every job exactly once
    all_lines = alone_lines + lane_lines[1] + lane_lines[2]
    out_names = [line.split("|", 1)[0] for line in all_lines]
    if len(all_lines) != len(jobs):
        die(f"wrote {len(all_lines)} lines for {len(jobs)} jobs")
    if len(set(out_names)) != len(out_names):
        die("a test name is in the output more than once (duplicate in --jobs?)")
    if set(out_names) != set(names):
        die("test names lost or added between --jobs and the output")

    os.makedirs(a.out, exist_ok=True)
    for fname, lines in (("alone.txt", alone_lines), ("lane1.txt", lane_lines[1]), ("lane2.txt", lane_lines[2])):
        path = os.path.join(a.out, fname)
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write("".join(line + "\n" for line in lines))
        os.replace(tmp, path)

    # table
    print(f"reference run: {a.ref_tag}   small-gb: {a.small_gb:g}   jobs: {len(jobs)}")
    for tag in a.extra_ref:
        print(f"numbers from extra reference {tag}: {', '.join(from_extra[tag]) if from_extra[tag] else 'none'}")
    print(f"{'name':<36} {'class':<6} {'peak GB':>8} {'dur s':>7} {'cap GB':>7} {'lane':>6}")
    for j in info:
        peak = f"{j['peak']:.2f}" if j["peak"] is not None else "?"
        dur = str(j["dur"]) if j["dur"] is not None else "?"
        lane = "alone" if j["cls"] == "ALONE" else str(j["lane"])
        print(f"{j['name']:<36} {j['cls']:<6} {peak:>8} {dur:>7} {fmt_cap(j['cap']):>7} {lane:>6}")
    alone_sum = sum(j["dur_eff"] for j in alone)
    lane1_sum = sum(j["dur_eff"] for j in lanes[0])
    lane2_sum = sum(j["dur_eff"] for j in lanes[1])
    est_wall = alone_sum + max(lane1_sum, lane2_sum)
    serial = sum(j["dur_eff"] for j in info)
    print()
    print(f"ALONE: {len(alone)} jobs   LANE: {len(lanes[0]) + len(lanes[1])} jobs "
          f"(lane1 {len(lanes[0])}, lane2 {len(lanes[1])})")
    print(f"alone sum      {alone_sum:>7} s")
    print(f"lane1 sum      {lane1_sum:>7} s")
    print(f"lane2 sum      {lane2_sum:>7} s")
    print(f"estimated wall {est_wall:>7} s   (alone + max(lane1, lane2))")
    print(f"serial sum     {serial:>7} s   (one test after another, same durations)")
    unknown_peak = [j["name"] for j in info if j["peak"] is None]
    unknown_dur = [j["name"] for j in info if j["dur"] is None]
    if unknown_peak:
        print(f"no peak in the reference run (run alone): {', '.join(unknown_peak)}")
    if unknown_dur:
        print(f"no duration in the reference run (counted as {UNKNOWN_DUR_S} s): {', '.join(unknown_dur)}")
    for j in alone:
        if j["peak"] is not None and j["peak"] > j["cap"]:
            print(f"WARNING: {j['name']} peaked at {j['peak']:.2f} GB, above its cap {fmt_cap(j['cap'])} GB")
    print(f"wrote {a.out}/alone.txt, lane1.txt, lane2.txt")


if __name__ == "__main__":
    main()
