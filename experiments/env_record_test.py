"""Test of the environment record and the baseline comparison's environment check (decision M534). Exit 0 = pass.

Checks: diff and format/parse round trip on synthetic records; cc_bench_compare.main with (a) a record matching this environment
and identical numbers -> exit 0, (b) a record with one changed item -> exit 4 and the change is listed, (c) no record -> exit 4.
"""

import contextlib
import io
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cc_bench_compare  # noqa: E402
import env_record  # noqa: E402

fails = []


def check(name, cond):
    print(("PASS " if cond else "FAIL ") + name)
    if not cond:
        fails.append(name)


# 1. diff on synthetic records
a = {"info.commit": "aaa", "threads.OMP_NUM_THREADS": "1", "cpu.count_online": "8"}
b = {"info.commit": "bbb", "threads.OMP_NUM_THREADS": "1", "cpu.count_online": "8"}
check("info.* keys are not compared", env_record.diff(a, b) == [])
c = dict(b, **{"cpu.count_online": "4"})
ch = env_record.diff(a, c)
check("a changed item is listed with both values", ch == [("cpu.count_online", "8", "4")])
d = {k: v for k, v in a.items() if k != "cpu.count_online"}
check("an absent item is listed as absent", env_record.diff(a, d) == [("cpu.count_online", "8", None)])
check("parse(format(rec)) == rec", env_record.parse_record(env_record.format_record(a)) == a)

# 2. comparison paths, on the current environment
tmp = tempfile.mkdtemp(prefix="env_record_test_")
try:
    csv_path = os.path.join(tmp, "baseline.csv")
    new_path = os.path.join(tmp, "new.csv")
    header = "sim_time,base_x,base_y\n"
    body = "".join(f"{0.1 * i:.2f},{0.001 * i:.9f},{-0.002 * i:.9f}\n" for i in range(1, 6))
    for p in (csv_path, new_path):
        with open(p, "w") as f:
            f.write(header + body)
    rec_path = os.path.join(tmp, "baseline.environment.txt")
    rec = env_record.collect()
    with open(rec_path, "w") as f:
        f.write(env_record.format_record(rec))

    def run(a_path, b_path):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            code = cc_bench_compare.main(a_path, b_path)
        return code, out.getvalue()

    code, text = run(csv_path, new_path)
    check("(a) matching environment, identical numbers: exit 0", code == 0)
    check("(a) output says the environment matches", "environment matches" in text)

    with open(os.path.join(tmp, "new_differs.csv"), "w") as f:
        f.write(header + body.replace("0.00100", "0.00200", 1))
    code, _ = run(csv_path, os.path.join(tmp, "new_differs.csv"))
    check("(a') matching environment, numbers differ: exit 1", code == 1)

    changed = dict(rec, **{"threads.OMP_NUM_THREADS": "not-the-real-value"})
    with open(rec_path, "w") as f:
        f.write(env_record.format_record(changed))
    code, text = run(csv_path, new_path)
    check("(b) changed environment: exit 4", code == 4)
    check("(b) output says 'environment changed, results not comparable' and lists the item",
          "environment changed, results not comparable" in text and "threads.OMP_NUM_THREADS" in text)

    os.remove(rec_path)
    code, text = run(csv_path, new_path)
    check("(c) no record: exit 4 and 'results not comparable'", code == 4 and "results not comparable" in text)
finally:
    shutil.rmtree(tmp, ignore_errors=True)

if fails:
    print(f"env_record_test: {len(fails)} FAILED: {fails}")
    sys.exit(1)
print("env_record_test: ALL PASS")
sys.exit(0)
