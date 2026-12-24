# Weighing on a second pick: the hand-load fit reads a stale held-mass ramp value (Part D2, read-only)

Written for: David.

## Plain-language summary

The two measurement functions `hand_load` and `hand_load_with_balance_point` (`src/weight_estimate.py`) work out the weight of what the hand carries by subtracting the arm's own gravity torque from the torque the motors apply. The arm's gravity torque comes from `ArmGravityFeedforward.torques`, which also adds the held-object weight, read from the held-mass ramp at the time of the state it is given. Both functions give it a private scratch state whose clock is 0. A ramp read at time 0 returns the mass the ramp **started** from (the minimum-jerk curve is clamped at its start).

On a first pick there is no ramp record, so the value read is 0 and the estimate is the true mass. After the object has been held and released, the ramp record is the ramp-out from the held mass to 0, whose start value is the full held mass. On a second pick, even long after the ramp-out has finished, the scratch clock of 0 still reads that start value. The functions then subtract the full weight of the old object from the new load, and the estimate comes out as 0.

I built a scripted check (hold, release, re-pick, weigh) with the real ramp code and the real two functions. For the same 0.200 kg object: pick 1 gives 0.2000 kg, **pick 2 gives 0.0000 kg** (a difference of -0.2000 kg, -100 % of the mass), and the balance-point fit shows the same. A third pick gives 0.0000 kg again. Both the weight and the balance point are affected.

**Nothing downstream uses the estimate in a live run.** The live weighing (`src/lift_weigh.py`, `src/control_loop.py:1222`, `src/mpvi_modules.py:412`) uses `live_held_weight`, which calls `torques_arm_only` (no held-object term, so the ramp does not enter) and a kinematic state whose clock is now the live clock (the Dec 23 fix). `hand_load` is called only by `experiments/handoff_weight_measure.py`, and `hand_load_with_balance_point` only by `experiments/grip_failure_weight_model.py`; both are measurement scripts that run one episode (the episode runner clears the ramp records at its start, `src/episode_runner.py:189`) and take their reading at the pick handoff, so they read the first pick. No fix was made.

## 1. How the two functions meet the ramp

- `hand_load` (`src/weight_estimate.py:63`) and `hand_load_with_balance_point` (`:95`) build `d = _robot_scratch(model, qpos)` (`:24`): a new `mujoco.MjData` whose `time` is 0. They then call `gff.torques(d)` (`src/gravity_ff.py:119`).
- `torques` reads `held_mass_ramp.mass_at(m, s, data.time)` (`src/gravity_ff.py:131`): `data` here is `d`, so `data.time` is 0. (The gravity term of the arm itself is read from a private copy; the clock is the one of the state passed in.)
- `mass_at(model, side, t)` (`src/held_mass_ramp.py:47`): with a record, `u = (t - t0) / dur` and `m = start + (target - start) * min_jerk(u)`; `min_jerk` clamps `u` to [0, 1] (`src/rate_limit.py:43`). At t = 0 and any `t0 > 0`, `u < 0` is clamped to 0, so `m = start`. With no record: 0.0.
- `set_target` (`:82`) stores `start` = the mass at that moment. A ramp-in on a first pick: start 0. A ramp-out after the release (`open_catch.py:83,87`, `mpvi_modules.py:381,441`): start = the held mass, target 0. The record stays until `clear_records()` (episode start) or `reset`.
- `live_held_weight` (`src/weight_estimate.py:130`) uses `gff.torques_arm_only`, which has no held term, so it never depends on the ramp.

## 2. The scripted check

Script (also saved at `~/scratch/d2/weighing_repick_check.py`, not in the repo): it loads the lab scene with the robot at its start pose, builds `ArmGravityFeedforward.from_model`, builds the motor torque of a static hold of 0.200 kg as the feedforward builds it (the arm's own gravity torque plus m g Jz at the pad centre), and drives the real `held_mass_ramp.set_target` and `mass_at` at the times the control loop calls them: ramp-in after the first weighing (t = 6 s), ramp-out at the release (t = 12 s), the second weighing at t = 20 s, a second ramp-in (21 s), a second ramp-out (25 s), a third weighing (40 s). Each reading calls the real `hand_load` and `hand_load_with_balance_point`. The arm object is a minimal stand-in giving the three members the functions read (`pad_pose`, `vadr`, `tcp`), taken from the feedforward's own pad table (the same pad centre the feedforward uses); the real `MinkArm` was not built.

Run: `CAP_GB=3 bash experiments/run_capped.sh data/logs/dec24/d2_weighing_repick.log python ~/scratch/d2/weighing_repick_check.py <repo>` in the main checkout (4d0030b3), exit 0, peak RSS 2.29 GB.

Raw output (same log):

```
true mass 0.2 kg; ramp duration held_mass_ramp_s = 1.0 s
pick 1 weigh (no ramp record yet)              real t   5.00 s | ramp at scratch clock 0: 0.0000 kg | ramp at real time: 0.0000 kg | hand_load 0.2000 kg | balance-point fit 0.2000 kg
pick 1 carried (ramp-in finished)              real t   8.00 s | ramp at scratch clock 0: 0.0000 kg | ramp at real time: 0.2000 kg | hand_load 0.2000 kg | balance-point fit 0.2000 kg
after the release, ramp-out running (0.1 s in) real t  12.10 s | ramp at scratch clock 0: 0.2000 kg | ramp at real time: 0.1983 kg | hand_load 0.0000 kg | balance-point fit 0.0000 kg
pick 2 weigh, ramp-out finished                real t  20.00 s | ramp at scratch clock 0: 0.2000 kg | ramp at real time: 0.0000 kg | hand_load 0.0000 kg | balance-point fit 0.0000 kg
pick 2 carried (ramp-in finished)              real t  23.00 s | ramp at scratch clock 0: 0.0000 kg | ramp at real time: 0.2000 kg | hand_load 0.2000 kg | balance-point fit 0.2000 kg
pick 3 weigh, ramp-out finished                real t  40.00 s | ramp at scratch clock 0: 0.2000 kg | ramp at real time: 0.0000 kg | hand_load 0.0000 kg | balance-point fit 0.0000 kg
pick 1 hand_load 0.2000 kg; pick 2 hand_load 0.0000 kg; difference -0.2000 kg (-100.0 % of the true mass)
pick 1 balance-point fit 0.2000 kg; pick 2 0.0000 kg; difference -0.2000 kg
pick 2 ramp value hand_load saw 0.2000 kg; the ramp at the real time was 0.0000 kg
```

| reading | ramp seen by the function (scratch clock 0) | ramp at the real time | hand_load | balance-point fit |
|---|---|---|---|---|
| pick 1 weigh (no record) | 0.0000 kg | 0.0000 kg | **0.2000 kg** | 0.2000 kg |
| pick 1 carried | 0.0000 kg | 0.2000 kg | 0.2000 kg | 0.2000 kg |
| 0.1 s after the release (ramp-out running) | 0.2000 kg | 0.1983 kg | 0.0000 kg | 0.0000 kg |
| pick 2 weigh (ramp-out finished) | **0.2000 kg** | 0.0000 kg | **0.0000 kg** | **0.0000 kg** |
| pick 2 carried | 0.0000 kg | 0.2000 kg | 0.2000 kg | 0.2000 kg |
| pick 3 weigh | 0.2000 kg | 0.0000 kg | 0.0000 kg | 0.0000 kg |

Size of the difference on pick 2 against pick 1 (same object): the ramp value the function sees is 0.2000 kg against 0.0000 kg (a difference of +0.2000 kg); the mass estimate is 0.0000 kg against 0.2000 kg (-0.2000 kg, -100 %). The error equals the mass held at the start of the last ramp. Both fits use the same torque model, so they are wrong in the same way.

Why "carried" readings are right: a ramp-in record starts at 0, so the clock-0 read returns 0 and the held term is absent, which is what the fit wants. A weigh taken after a ramp-out is wrong; that includes any reading of an empty hand after a release (it would read the negative of the old mass; not run).

## 3. Does anything downstream use the estimate?

- Live runs: no. `src/lift_weigh.py`, `src/control_loop.py` (line 1222, line 1365) and `src/mpvi_modules.py` (line 412) all use `live_held_weight`, which is independent of the ramp. The weighed mass becomes the ramp target (`control_loop.py:1228`); the ramp is an output of the weighing, not an input.
- `hand_load`: callers are only `experiments/handoff_weight_measure.py` (line 92).
- `hand_load_with_balance_point`: caller is only `experiments/grip_failure_weight_model.py` (line 186).
- Both experiments run one `run_episode` each; `run_episode` clears the ramp records at its start. Their readings are at the pick handoff and (handoff_weight_measure) a looser one at the end of BACK. I did not check their logs for a reading taken after a release. A reading at the end of BACK (after the place) would be exposed to this effect.
- `docs/` says "MEASUREMENT ONLY" for both (module docstring).

## Needs a decision (David)

1. Whether to make `hand_load` and `hand_load_with_balance_point` independent of the ramp (for example, by using `torques_arm_only` as `live_held_weight` does). Not done: it changes a measurement function, which is an algorithm choice.
2. Whether the two experiments' later readings (end of BACK) need re-reading for this effect.

## Noticed, not changed

- `src/weight_estimate.py` line 79 and line 111: `gff.torques(d)` is called with a state whose clock is 0 by construction (`_robot_scratch`); the docstring of the two functions does not mention the ramp.

## Technical block

- Tree `/home/vboxuser/projects/openarm-tracer-sim`, main, 4d0030b3; the run went through that tree's `experiments/run_capped.sh` (CAP_GB=3).
- Log: `data/logs/dec24/d2_weighing_repick.log`. No file in `src/`, `experiments/` or config changed.
