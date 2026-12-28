"""Safety filter (M940, David 2026-12-20): the filter checks the step the arm can take. Pure: the real resolver on a free arm (no world objects,
no physics), the plug-in's recording. The arm is taken to follow each sent command exactly (no bridge), so the executed step of a tick is the
change of the sent command.

Checks: with the switch on, the candidate's step (checked_step) is at most the bridge's per-tick limit on every tick; the step executed
(exec_step, the largest per-tick change of the arm targets since the previous call) equals the checked step of the tick before (the arm
is free, so the sent command is the candidate); the 0.3 rad jump is still reached (about 90 ticks). The limit is read from the config
(COMMAND_BRIDGE_CFG max_joint_velocity_rad_s over LOOP_CFG source_hz) and the switch (SAFETY_FILTER_PLUGIN_CFG presend_step_limit) turns it off.
With the switch off the old behaviour is reproduced (the 0.3 rad jump goes to the filter whole; the filter pushes, and the arm is asked to move more than the bridge allows per tick). Shadow mode is not clipped
(the robot gets the raw command there).

Run: python experiments/safety_filter_step_limit_test.py   (exit 0 = pass)
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from safety_filter_resolver_fixtures import HOME, model_and_shapes, new_resolver, state_of  # noqa: E402

from src import task_config as tc  # noqa: E402
from src.control_loop import LOOP_CFG  # noqa: E402  (the loop's tick rate, source_hz)
from src.safety_filter_plugin import SafetyFilterPlugin, presend_step_limit_rad  # noqa: E402
from src.safety_filter.braking import BrakingLayer, ObstacleFeed, make_tool_fn  # noqa: E402  (the braking layer the plug-in runs in the simulator)

FAILS = []
TOL = 1e-12


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


class patched:
    """Temporarily sets entries of a config dict."""

    def __init__(self, d, **kv):
        self.d, self.kv, self.old = d, kv, {}

    def __enter__(self):
        for k, v in self.kv.items():
            self.old[k] = self.d[k]
            self.d[k] = v

    def __exit__(self, *a):
        self.d.update(self.old)


LIMIT = float(tc.COMMAND_BRIDGE_CFG["max_joint_velocity_rad_s"]) / float(LOOP_CFG["source_hz"])   # rad per tick, from config
JUMP, JUMP_TICK, N = 0.3, 5, 130


def run(step_limit, mode="on", n=N, period=1):
    """Scripted stream: the left arm's joint 1 target jumps by JUMP at JUMP_TICK and stays there. The source commands every `period` ticks
    (1: every tick); the arm ramps linearly from its position at the last command to the sent command over that period (as the loop's
    interpolate mode does, no bridge). Returns (record arrays, sent commands at the source's command ticks)."""
    res = new_resolver(with_solver=True)
    state = state_of(HOME)
    plugin = SafetyFilterPlugin(mode, res.step, lambda holding: (state, (), None), run_name="step_limit_test", out_dir=None, step_limit_rad=step_limit,
                                tick_s=1.0 / LOOP_CFG["source_hz"])
    cur = {"left": HOME[0].tolist(), "right": HOME[1].tolist()}
    arm_now = np.concatenate([HOME[0], HOME[1]])
    arm_start, target_arm = arm_now.copy(), arm_now.copy()
    sent_hist = []
    for k in range(n):
        if k % period == 0:
            tgt = HOME.copy()
            if k >= JUMP_TICK:
                tgt[0, 0] += JUMP
            out = plugin.process({"left": tgt[0].tolist(), "right": tgt[1].tolist()}, {}, cur, t=k / LOOP_CFG["source_hz"])
            sent = np.array([out["left"], out["right"]])
            sent_hist.append(sent)
            arm_start, target_arm = arm_now.copy(), np.concatenate([sent[0], sent[1]])
        if mode == "on":
            frac = ((k % period) + 1) / period
            arm_now = arm_start + (target_arm - arm_start) * frac      # the arm's position targets this tick
            plugin.note_ctrl(arm_now)
    return plugin.arrays(), np.array(sent_hist)


print("limit from config")
SWITCH_ON = dict(tc.SAFETY_FILTER_PLUGIN_CFG, presend_step_limit=True)  # the limit checks below need the switch on; its default is False since 2026-12-20 (M940)
check("presend_step_limit_rad reads the bridge speed limit over the loop rate",
      abs(presend_step_limit_rad(tc.COMMAND_BRIDGE_CFG, SWITCH_ON, LOOP_CFG["source_hz"]) - LIMIT) < TOL, f"(limit {LIMIT:.6f} rad per tick)")
with patched(tc.COMMAND_BRIDGE_CFG, max_joint_velocity_rad_s=0.8):
    check("a changed bridge speed limit changes the step limit (read, not copied)",
          abs(presend_step_limit_rad(tc.COMMAND_BRIDGE_CFG, SWITCH_ON, LOOP_CFG["source_hz"]) - 0.8 / LOOP_CFG["source_hz"]) < TOL)
with patched(tc.SAFETY_FILTER_PLUGIN_CFG, presend_step_limit=False):
    check("the switch in config off gives no step limit", presend_step_limit_rad(tc.COMMAND_BRIDGE_CFG, tc.SAFETY_FILTER_PLUGIN_CFG, LOOP_CFG["source_hz"]) is None)
check("no bridge (or a replay) gives no step limit",
      presend_step_limit_rad({**tc.COMMAND_BRIDGE_CFG, "enabled": False}, tc.SAFETY_FILTER_PLUGIN_CFG, LOOP_CFG["source_hz"]) is None
      and presend_step_limit_rad(tc.COMMAND_BRIDGE_CFG, tc.SAFETY_FILTER_PLUGIN_CFG, LOOP_CFG["source_hz"], replay="x") is None)
check("the default switch is off (row M1070: the step limit stays off; the checks above switch it on themselves through SWITCH_ON)", tc.SAFETY_FILTER_PLUGIN_CFG.get("presend_step_limit") is False)

print("switch on (the step the filter checks is the step the arm can take)")
rec, sent = run(LIMIT)
checked, execd = rec["checked_step"], rec["exec_step"]
check("every tick: checked step <= the per-tick limit", bool(np.all(checked <= LIMIT + TOL)), f"(max {checked.max():.6f}, limit {LIMIT:.6f})")
check("every tick: sent step <= the per-tick limit", bool(np.all(np.max(np.abs(np.diff(sent, axis=0)), axis=(1, 2)) <= LIMIT + TOL)))
check("the jump is not one tick: the checked step at the jump is the limit", abs(checked[JUMP_TICK] - LIMIT) < TOL, f"({checked[JUMP_TICK]:.6f})")
check("executed step equals the checked step of the tick before (every tick from the second on)",
      bool(np.all(np.abs(execd[2:] - checked[1:-1]) < TOL)), f"(max diff {np.max(np.abs(execd[2:] - checked[1:-1])):.2e})")
check("every filter status is PASS (the free arm is never held or pushed)", set(rec["status"].tolist()) == {"PASS"}, f"({sorted(set(rec['status'].tolist()))})")
check("the jump is still reached (about 0.3 / limit ticks)", abs(sent[-1][0, 0] - (HOME[0, 0] + JUMP)) < TOL, f"(end {sent[-1][0, 0]:.4f}, target {HOME[0, 0] + JUMP:.4f})")

print("switch off (the old behaviour)")
rec0, sent0 = run(None)
check("switch off: the checked step at the jump is the whole jump", abs(rec0["checked_step"][JUMP_TICK] - JUMP) < TOL, f"({rec0['checked_step'][JUMP_TICK]:.6f})")
check("switch off: the filter's first answer to the jump is a push, not the raw jump", rec0["status"][JUMP_TICK] == "KONG_PUSH" and abs(sent0[JUMP_TICK][0, 0] - (HOME[0, 0] + JUMP)) > 0.01,
      f"(status {rec0['status'][JUMP_TICK]}, sent {sent0[JUMP_TICK][0, 0]:.4f})")
check("switch off: the arm is asked to move more than the bridge's per-tick limit (the old behaviour)", float(np.nanmax(rec0["exec_step"])) > LIMIT,
      f"(largest executed step {float(np.nanmax(rec0['exec_step'])):.6f} rad, limit {LIMIT:.6f})")

print("a source that commands every 5th tick (below the tick rate)")
rec5, sent5 = run(LIMIT, period=5, n=N)
ticks_between = np.diff([0] + [5 * i for i in range(1, len(sent5))])
checked5, execd5 = rec5["checked_step"], rec5["exec_step"]
check("every command: checked step <= the limit times the ticks since the last command",
      bool(np.all(checked5 <= LIMIT * np.r_[1, np.full(len(checked5) - 1, 5)] + TOL)))
check("the per-tick executed step stays <= the limit on every tick (the source is not slowed to one step per command)",
      bool(np.nanmax(execd5[1:]) <= LIMIT + TOL), f"(largest {np.nanmax(execd5[1:]):.6f})")
check("no HOLD with the 5-tick source (PASS or step shortening, the filter's own rules on the 5-tick step)",
      set(rec5["status"].tolist()) <= {"PASS", "STEP_SHORTENED", "KONG_PUSH"}, f"({sorted(set(rec5['status'].tolist()))})")

print("shadow (the robot gets the raw command: not clipped)")
recs, sents = run(LIMIT, mode="shadow", n=JUMP_TICK + 2)
check("shadow: the checked step is the raw jump (the robot gets the raw command)", abs(recs["checked_step"][JUMP_TICK] - JUMP) < TOL)

print("start-up with the braking layer (the real one, as in the loop): the source asks for a distant ready pose")
# 2026-12-20 regression: with the step limit on and the braking layer on, the braking stop cap counted the distance to the clipped candidate (one tick,
# ~1 mm), so the arm crawled at ~0.04 rad/s (seed 1 run, 30 s ARMS timeout). The stop cap now counts the distance to the source's command.
READY = HOME.copy()
READY[0] = HOME[0] + np.array([0.10, -0.10, 0.05, 0.40, 0.0, 0.20, 0.0])     # left arm: joint 4 is 0.40 rad from the start pose
D_MAX = float(np.max(np.abs(READY - HOME)))
START_TICKS, RAMP_TICKS, N_STARTUP = 3, 75, 330          # 3 calls at the start pose, the source ramps to READY over 0.5 s, then holds
BRIDGE_RAD_S = float(tc.COMMAND_BRIDGE_CFG["max_joint_velocity_rad_s"])


def run_startup(step_limit, n=N_STARTUP):
    """The plug-in as the loop builds it (resolver, braking layer, obstacle feed), with the arm following each sent command (no bridge)."""
    _, shapes = model_and_shapes()
    res = new_resolver(with_solver=True)
    braking = BrakingLayer(make_tool_fn(shapes))
    feed = ObstacleFeed(shapes)
    meas = {"q": HOME.copy()}                             # the measured joints: the arm moves to what was sent
    plugin = SafetyFilterPlugin("on", res.step, lambda holding: (state_of(meas["q"]), (), None), run_name="step_limit_startup", out_dir=None,
                                step_limit_rad=step_limit, tick_s=1.0 / LOOP_CFG["source_hz"], braking=braking, obstacle_fn=feed)
    cur = {"left": HOME[0].tolist(), "right": HOME[1].tolist()}
    sent_hist = []
    for k in range(n):
        frac = 0.0 if k < START_TICKS else min(1.0, (k - START_TICKS + 1) / RAMP_TICKS)
        tgt = HOME + frac * (READY - HOME)
        out = plugin.process({"left": tgt[0].tolist(), "right": tgt[1].tolist()}, {}, cur, t=k / LOOP_CFG["source_hz"])
        sent = np.array([out["left"], out["right"]])
        sent_hist.append(sent)
        cur = out
        meas["q"] = sent.copy()
        plugin.note_ctrl(sent.reshape(-1))
    return plugin.arrays(), np.array(sent_hist)


rec_s, sent_s = run_startup(LIMIT)
reached = np.where(np.max(np.abs(sent_s[:, 0] - READY[0]), axis=1) < 1e-3)[0]
t_reach = (reached[0] + 1) / LOOP_CFG["source_hz"] if len(reached) else float("inf")
t_ok = RAMP_TICKS / LOOP_CFG["source_hz"] + D_MAX / BRIDGE_RAD_S + 1.0          # the source's ramp, the distance at the bridge speed, 1 s for the S-curve
steps_s = np.max(np.abs(np.diff(sent_s, axis=0)), axis=(1, 2))
check("start: the first calls at the measured start pose send the start pose", bool(np.all(np.abs(sent_s[:START_TICKS] - HOME) < TOL)))
check("start: the ready pose is several tenths of a rad away", D_MAX > 0.3, f"(largest joint distance {D_MAX:.3f} rad)")
check("start: the sent command reaches the ready pose within the bridge-speed time", t_reach <= t_ok,
      f"(reached at {t_reach:.2f} s, bound {t_ok:.2f} s = ramp + {D_MAX:.2f} rad at {BRIDGE_RAD_S} rad/s + 1 s)")
check("start: not stuck, the arm moves at least half the bridge step on some tick", float(steps_s.max()) >= 0.5 * LIMIT,
      f"(largest sent step {float(steps_s.max()):.6f} rad, half the limit {0.5 * LIMIT:.6f})")
check("start: every tick's sent step <= the per-tick limit", bool(np.all(steps_s <= LIMIT + TOL)), f"(largest {float(steps_s.max()):.6f})")
check("start: every filter status is PASS (the free arm is never held)", set(rec_s["status"].tolist()) == {"PASS"}, f"({sorted(set(rec_s['status'].tolist()))})")

print()
if FAILS:
    print(f"FAILED ({len(FAILS)}): " + "; ".join(FAILS))
    sys.exit(1)
print("PASS: safety_filter_step_limit_test (all checks)")
sys.exit(0)
