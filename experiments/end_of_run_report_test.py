"""END-OF-RUN REPORT and plan result (Step 2c-i, David Dec 20; row M943). Pure: no scene is loaded.

Checks:
  1. plan_result.make: a success and a failure carry the result, the reason, the skipped steps (empty) and the failed steps; any other result name is refused;
  2. the report's object list: beaker and hotplate first, then each entry the plan grounded, once each, in order;
  3. a found entry: its world position, its sd (Entry.position_sd_m), the horizontal error in mm against the ORACLE position, and the error in sd;
  4. an entry with sd 0 has no error in sd; an entry the world does not know has status "lost" and no position;
  5. an object with no ORACLE position has error None and a note;
  6. the text version names each object, its status and the result; write() puts both files in the folder and leaves no temporary file.

Run: python experiments/end_of_run_report_test.py   (exit 0 = pass).
"""

import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import end_of_run_report as rep  # noqa: E402
from src import plan_result  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    """Prints one check; a failed check is recorded for the exit code."""
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f"   ({detail})" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def entry(eid, pos, sd):
    """A world entry at pos with the position sd (the fused sigma of an estimate)."""
    return Entry(eid, eid, (eid,), "object", np.array(pos, float), None, {}, "detector", 1.0, position_sd_m=float(sd))


def main():
    print("1. plan results")
    ok = plan_result.make(plan_result.SUCCESS, skipped_steps=[], failed_steps=["a pick slipped"])
    check("success record", ok["result"] == "success" and ok["reason"] == "" and ok["skipped_steps"] == [] and ok["failed_steps"] == ["a pick slipped"])
    bad = plan_result.make(plan_result.FAILURE, "segment 3/9 (pick): no grasp", skipped_steps=[])
    check("failure record keeps the reason", bad["result"] == "failure" and bad["reason"].endswith("no grasp"))
    try:
        plan_result.make("maybe")
        refused = False
    except ValueError:
        refused = True
    check("other result names are refused", refused)

    print("2. the object list")
    grounded = [{"segment": 0, "manipulated": "beaker", "target": "hotplate"}, {"segment": 1, "manipulated": "beaker"}, {"segment": 2, "tool": "scoop"}]
    ids = rep.object_ids(grounded)
    check("beaker, hotplate, then the grounded entries once each", ids == ["beaker", "hotplate", "scoop"], f"{ids}")
    check("no grounding: the two task objects", rep.object_ids([]) == ["beaker", "hotplate"])

    print("3. a found entry")
    world = WorldModel([])
    world.upsert(entry("beaker", [0.5, 0.2, 0.9], 0.008))
    world.upsert(entry("hotplate", [0.9, -0.1, 0.1], 0.0))
    world.upsert(entry("scoop", [0.1, 0.1, 0.0], 0.004))
    oracle_pos = {"beaker": np.array([0.503, 0.204, 0.9]), "hotplate": np.array([0.9, -0.1, 0.1]), "scoop": None}
    r = rep.build(world, ids, oracle_pos, "success", "", 123.4)
    rows = {row["id"]: row for row in r["objects"]}
    b = rows["beaker"]
    expect = 1000 * math.hypot(0.5 - 0.503, 0.2 - 0.204)
    check("beaker status found and sd from the entry", b["status"] == "found" and abs(b["sd_m"] - 0.008) < 1e-12)
    check("beaker error in mm (horizontal)", b["error_xy_mm"] is not None and abs(b["error_xy_mm"] - expect) < 1e-9, f"{b['error_xy_mm']} vs {expect}")
    check("beaker error in sd", b["error_in_sd"] is not None and abs(b["error_in_sd"] - expect / 1000 / 0.008) < 1e-9)
    check("hotplate sd 0: no error in sd", rows["hotplate"]["error_in_sd"] is None and rows["hotplate"]["error_xy_mm"] < 1e-9)

    print("4. unknown entry and a missing sd")
    r2 = rep.build(world, ["beaker", "missing_thing"], {"beaker": None, "missing_thing": None}, "failure", "x", 1.0)
    m = {row["id"]: row for row in r2["objects"]}
    check("unknown entry is lost with no position", m["missing_thing"]["status"] == "lost" and m["missing_thing"]["world_position_m"] is None)

    print("5. no ORACLE position")
    check("beaker without ORACLE: error None and a note", m["beaker"]["error_xy_mm"] is None and "no ORACLE" in m["beaker"]["note"])

    print("6. the files")
    text = rep.to_text(r)
    check("text names each object and the result", "beaker: status found" in text and "hotplate: status found" in text and "result success" in text)
    with tempfile.TemporaryDirectory() as d:
        rep.write(d, r)
        files = sorted(p.name for p in Path(d).iterdir())
        check("json and txt written, no temporary file", files == ["end_of_run_report.json", "end_of_run_report.txt"], f"{files}")
        data = json.loads((Path(d) / "end_of_run_report.json").read_text())
        check("json keeps the result and the end time", data["result"] == "success" and data["episode_end_time_s"] == 123.4)

    print("PASS" if not FAILS else f"FAILED: {len(FAILS)} check(s): {FAILS}")
    sys.exit(0 if not FAILS else 1)


if __name__ == "__main__":
    main()
