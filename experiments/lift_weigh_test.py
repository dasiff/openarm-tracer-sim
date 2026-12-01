"""Test of the weighing at the controller's own lift (src/lift_weigh.py, DECIDED 2026-12-01, decisions-log M369). Exit 0 on pass.

No simulation: the helper is fed synthetic per-tick inputs (time, the hand's load, the slow-motion flag, the pad height, the holding verdict,
the gripper event) at 150 Hz. The beaker's load is on the hand from the grasp on; the arm moves while the controller lifts (not still), and is
still after the top of the lift. Checks:
  1. it triggers only after the pad has risen 2 cm above the grasp height (not at 1.9 cm; a pause at 2.1 cm, about 0.95 s into the rise);
  2. it does not trigger when the hand never rises (10 s of holding, no pause);
  3. a good reading gives the weight in kg (load minus the hand-empty zero, over g), 0.200 kg here, and resumes once;
  4. the three bad-reading cases (under 0.02 kg, over 1.0 kg, arm not still within 2 s) warn, give no support and resume;
  5. once per grasp: a second rise in the same grasp does not pause again; a gripper open re-arms the next grasp.
"""
import io
import sys
from contextlib import redirect_stdout
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from src.lift_weigh import LiftWeigh  # noqa: E402
from src.task_config import LIFT_WEIGH_CFG  # noqa: E402
from src.weight_estimate import G  # noqa: E402

DT = 1.0 / 150.0
ok = True


def check(name, cond, detail=""):
    global ok
    print(("PASS " if cond else "FAIL ") + name + (f"  [{detail}]" if detail and not cond else ""))
    ok = ok and bool(cond)


def row(t, load, still, pad, holding, gripper=None):
    return dict(t=t, load=load, still=still, pad=pad, holding=holding, gripper=gripper)


def feed(lw, rows):
    """Steps the helper through the rows. Returns the action of each row (None where none)."""
    return [lw.step(r["t"], r["load"], r["still"], r["pad"], r["holding"], r["gripper"]) for r in rows]


def grasp(lift_m, load_hold, still_after, dur_after, t0=0.0):
    """Empty hand for 0.5 s, a gripper close at t0+0.5 (hand still empty), the holding verdict on at t0+0.7, the pad rising lift_m over 1 s
    (the arm moving: not still), then dur_after seconds at the top, still when still_after(s) is True (s counted from the top)."""
    rows = [row(t0 + k * DT, 0.0, True, 0.900, False) for k in range(int(round(0.5 / DT)))]
    rows.append(row(t0 + 0.5, 0.0, True, 0.900, False, gripper="close"))
    t_on = t0 + 0.7
    rows += [row(t0 + 0.5 + k * DT, 0.0, True, 0.900, False) for k in range(1, int(round(0.2 / DT)))]
    n_rise = int(round(1.0 / DT))
    for k in range(n_rise):
        rows.append(row(t_on + k * DT, load_hold, False, 0.900 + lift_m * (k + 1) / n_rise, True))
    t_top = t_on + n_rise * DT
    for k in range(int(round(dur_after / DT))):
        s = k * DT
        rows.append(row(t_top + s, load_hold, bool(still_after(s)), 0.900 + lift_m, True))
    return rows


cfg = LIFT_WEIGH_CFG
buf = io.StringIO()
with redirect_stdout(buf):
    # 1. the trigger at 2 cm, not at 1.9 cm
    lw = LiftWeigh("left", cfg)
    acts = feed(lw, grasp(0.019, 0.2 * G, lambda s: s >= 0.3, 1.0))
    check("1a. no trigger when the pad rises 1.9 cm (below the 2 cm trigger)", "pause" not in acts, f"{acts.count('pause')} pauses")

    lw = LiftWeigh("left", cfg)
    rows = grasp(0.021, 0.2 * G, lambda s: s >= 0.3, 1.0)
    acts = feed(lw, rows)
    t_trig = rows[acts.index("pause")]["t"] if "pause" in acts else None
    t_grasp = next(r["t"] for r in rows if r["holding"])
    check("1b. a pause starts once the pad is 2 cm above the grasp height", t_trig is not None)
    check("1c. the pause starts about 0.95 s into the rise (2 cm of a 2.1 cm rise over 1 s)",
          t_trig is not None and 0.93 <= t_trig - (t_grasp) <= 0.97, f"trigger at {None if t_trig is None else round(t_trig - t_grasp, 3)} s after the grasp")

    # 2. no trigger when the hand never rises
    lw = LiftWeigh("left", cfg)
    rows = [row(k * DT, 0.0, True, 0.900, False) for k in range(int(round(0.5 / DT)))]
    rows.append(row(0.5, 0.0, True, 0.900, True, gripper="close"))
    rows += [row(0.5 + k * DT, 0.0, True, 0.900, True) for k in range(1, int(round(10.0 / DT)))]
    acts = feed(lw, rows)
    check("2. no pause in 10 s of holding with the hand never rising", "pause" not in acts and lw.state == "idle")

    # 3. a good reading: 0.200 kg on top of the hand-empty zero
    lw = LiftWeigh("left", cfg)
    acts = feed(lw, grasp(0.021, 0.2 * G, lambda s: s >= 0.3, 1.0))
    res = lw.result or {}
    check("3a. a good reading gives kind 'weighed'", res.get("kind") == "weighed", f"{res}")
    check("3b. the weight is the load minus the zero over g (0.200 kg within 0.001 kg)",
          res.get("kg") is not None and abs(res["kg"] - 0.200) < 0.001, f"kg {res.get('kg')}")
    check("3c. the pause resumes once", acts.count("resume") == 1 and acts.count("pause") == 1, f"pause {acts.count('pause')}, resume {acts.count('resume')}")

    # 4. the three bad readings
    lw = LiftWeigh("left", cfg)
    acts = feed(lw, grasp(0.021, 0.01 * G, lambda s: s >= 0.3, 1.0))              # 0.01 kg: under 0.02
    check("4a. under 0.02 kg: a bad reading, no weight, a warning logged, resume",
          lw.result is not None and lw.result["kind"] == "bad" and "under 0.02" in lw.result["reason"] and acts.count("resume") == 1
          and any(e.get("kind") == "warning" for e in lw.log), f"{lw.result}")
    lw = LiftWeigh("left", cfg)
    acts = feed(lw, grasp(0.021, 1.2 * G, lambda s: s >= 0.3, 1.0))              # 1.2 kg: over 1.0
    check("4b. over 1.0 kg: a bad reading, no weight, a warning logged, resume",
          lw.result is not None and lw.result["kind"] == "bad" and "over 1.00" in lw.result["reason"] and acts.count("resume") == 1
          and any(e.get("kind") == "warning" for e in lw.log), f"{lw.result}")
    lw = LiftWeigh("left", cfg)
    acts = feed(lw, grasp(0.021, 0.2 * G, lambda s: False, 3.0))                 # never still
    check("4c. the arm not still within 2 s: a bad reading, a warning, resume (no weight)",
          lw.result is not None and lw.result["kind"] == "bad" and "not still" in lw.result["reason"] and acts.count("resume") == 1
          and any(e.get("kind") == "warning" for e in lw.log), f"{lw.result}")

    # 5. once per grasp; a gripper open re-arms it
    lw = LiftWeigh("left", cfg)
    rows = grasp(0.021, 0.2 * G, lambda s: s >= 0.3, 1.0)
    t_end = rows[-1]["t"]
    rows += [row(t_end + k * DT, 0.2 * G, True, 0.900 + 0.05, True) for k in range(1, int(round(1.0 / DT)))]    # the pad climbs 5 cm more
    acts = feed(lw, rows)
    check("5a. one pause per grasp: the second rise in the same grasp does not pause again", acts.count("pause") == 1, f"{acts.count('pause')}")
    t_end = rows[-1]["t"]
    rows2 = [row(t_end + DT, 0.0, True, 0.9, True, gripper="open")]                                              # the gripper opens (still holding)
    rows2 += [row(t_end + DT * (k + 2), 0.0, True, 0.9, False) for k in range(int(round(0.5 / DT)))]            # the hand lets go
    t2 = rows2[-1]["t"] + DT
    rows2 += [row(t2 + k * DT, 0.0, True, 0.9, True) for k in range(int(round(0.3 / DT)))]                      # a new grasp
    t3 = rows2[-1]["t"] + DT
    rows2 += [row(t3 + k * DT, 0.2 * G, False, 0.9 + 0.03 * min(1.0, (k + 1) / 100.0), True) for k in range(int(round(1.0 / DT)))]
    acts2 = feed(lw, rows2)
    check("5b. after a gripper open the next grasp's rise pauses again", "pause" in acts2, f"{acts2.count('pause')}")

print(buf.getvalue(), end="")
print("PASS ALL" if ok else "FAIL")
sys.exit(0 if ok else 1)
