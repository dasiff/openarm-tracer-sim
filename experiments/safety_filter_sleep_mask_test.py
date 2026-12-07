"""Regression test for the safety filter's sleep-mask error (task aa62 follow-up; the ValueError "operands could not be broadcast together with
shapes (1022,) (1024,) (1022,)" at tick.py's `near &= self._awake`).

The cause: a world object's exempt_arms changes when a manipulation's first move starts (M384). That changes the pair table (the exempt
hand's pairs with the object are not checked), but the sleep timers' pair mask kept from the earlier table was reused.

What this test does (no physics, no scene: the robot-only model and the resolver fixtures):
  1 runs a few ticks with the held object (a box at the left hand) not exempt;
  2 changes the box's exempt_arms to the left arm, as the first move does, and runs more ticks;
  3 takes the exemption away again and runs more ticks.
Checks:
  a the exemption changes the pair table's length (so the scenario is the real one);
  b no exception in any tick;
  c on every tick, the sleep mask (when there is one) has the table's length;
  d the sleep mask was in use in some ticks (so the check (c) is not vacuous).

    python experiments/safety_filter_sleep_mask_test.py     (exit 0 on pass)
"""

import dataclasses
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from safety_filter_resolver_fixtures import DT, HOME, model_and_shapes, solver, state_of  # noqa: E402
from src import task_config as tc  # noqa: E402
from src.safety_filter import tick as T  # noqa: E402
from src.safety_filter.resolver import Resolver  # noqa: E402
from src.safety_filter.world import WorldObject  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def main():
    # the sleep timers run only with a joint speed bound (the plug-in passes the command bridge's limit; without it the mask is None)
    _, sh = model_and_shapes()
    res = Resolver(sh, DT, solver(), joint_speed_rad_s=float(tc.COMMAND_BRIDGE_CFG["max_joint_velocity_rad_s"]))
    hand = res.kin.hand_pose(state_of(HOME), "left")[0]
    box = WorldObject(id="held_box", shape="box", size=(0.03, 0.03, 0.06),
                      centre=tuple(float(v) for v in hand), rot=tuple(float(v) for v in np.eye(3).ravel()))

    seen = []                                   # (mask length or None, table length) per tick
    orig_init = T._Tick.__init__

    def spy(self, *a, **k):
        orig_init(self, *a, **k)
        seen.append((None if self._awake is None else len(self._awake), len(self.tab)))

    T._Tick.__init__ = spy
    errors = []
    steps = [0]                                       # steps that ran without an exception
    state = {"last": np.array(HOME, float)}

    def run(world, n, label):
        for k in range(n):
            last = state["last"]
            raw = last.copy()
            raw[0, 0] += 0.004 * (k % 3 - 1)           # a small joint motion, so pairs are looked at
            try:
                filtered, _status = res.step(raw, last, state_of(last), world, None)
            except Exception as exc:                  # noqa: BLE001 - the test reports any exception
                errors.append(f"{label} tick {k}: {type(exc).__name__}: {exc}")
                return
            state["last"] = np.asarray(filtered if filtered is not None else raw, float)
            steps[0] += 1

    def table_len_after(world, n, label):
        before = len(seen)
        run(world, n, label)
        return seen[-1][1] if len(seen) > before else None

    try:
        base = table_len_after([box], 6, "phase 1")
        exempt = [dataclasses.replace(box, exempt_arms=frozenset({"left"}))]
        changed = table_len_after(exempt, 6, "phase 2")
        back = table_len_after([box], 6, "phase 3")
    finally:
        T._Tick.__init__ = orig_init

    check("a the exemption changes the pair table (the scenario is the real one)", base is not None and changed is not None and base != changed,
          f"table {base} pairs without the exemption, {changed} with it")
    check("b no exception in any step (exemption on, then off)", not errors, "; ".join(errors[:2]) or f"all {steps[0]} steps ran")
    bad = [(i, m, t) for i, (m, t) in enumerate(seen) if m is not None and m != t]
    check("c the sleep mask has the table's length on every tick", not bad,
          f"{len(bad)} tick(s) mismatched" + (f", first at tick {bad[0][0]}: mask {bad[0][1]} vs table {bad[0][2]}" if bad else ""))
    in_use = sum(1 for m, _ in seen if m is not None)
    check("d the sleep mask was in use in some ticks", in_use > 0, f"{in_use} of {len(seen)} filter-tick builds had a mask (of {steps[0]} steps)")
    check("e the table returns to its first length when the exemption is removed", back == base, f"{back} vs {base}")


if __name__ == "__main__":
    main()
    print(f"\n{sum(results)}/{len(results)} checks passed")
    sys.exit(0 if results and all(results) else 1)
