# Follow-up read-only questions 1a to 1e (Dec 24)

Written for: David. Read-only: no code, test, baseline or config was changed for this report.

## Plain-language summary

- **1a, the gripper target.** The grasp rule only checks the target when one is given. With no target it decides "held" from the finger travel, the squeeze, the pad position and the stopped fingers, as before. The real robot always gives a target. While holding, the pick routine sends position 0.0 (fully closed); when it releases, it sends 0.044 m (open). So there is one real closed value, 0.0, and Part 2 can use it.
- **1b, the manual bench.** The compare tool has no tolerance. It prints the differences but passes only when the two files are byte for byte the same (and the environments match). The 0.24 degree difference is therefore a fail, whatever its size. The tool's own verdict for the Dec 24 run was exit 4 ("environment changed"); with the environment check removed it would be exit 1 ("numbers differ").
- **1c, the spawn-wait test.** The condition for retiring `perception_frame_gate_test` is NOT fully met. The test checks that a source built disabled captures nothing. It does not check that enabling happens only after the robot has spawned, and it would not fail if the runner enabled the camera before the spawn. That ordering is in the control loop and the episode runner, and no test covers it. I did not restore the file.
- **1d, the hotplate.** M922 passed `spots = None` for the hotplate because the camera's "is this spot empty" test counts only the robot and free-jointed bodies as occupied; the hotplate is not free, so its own pixels read as empty whenever a detection was missed, and the old moved rule would have counted it empty. One rule for all movable objects needs changes in at least eight places, listed below. The biggest: the look routine (the "not found", moved and lost rules) runs only on the beaker's fusion, and the hotplate's position, height and size come from the world model's truth fixture and the catalogue, which you say the robot does not have. No code was changed.
- **1e, the merge on a clear look.** It cannot merge into an object that was already there while the known object was last seen (the rule of M971 excludes objects born before that time). It can merge into a second real object that first came into view after the known object was last seen, or on the look's own frame, if that object lies within 0.15 m of the known spot and the known spot is bare.

## 1a. What happens to "held" when no gripper target is given

- Grasp: `src/perception/robot_moves.py:247`: `ok = (pressing ... and lo <= travel <= hi and squeeze >= hold_squeeze_N and speed < stall_speed and (target is None or target < travel - m))`. The target is checked only when it is not None; with None the last term is true and the grasp is decided by travel in range, squeeze, pad on the object and stopped fingers for `grasp_confirm_s`.
- Push may start: line 231: `return target is None or target >= travel - target_margin_m`. No target: a press may start a push.
- Release: line 323: `releasing = opened_5mm if target is None else target > travel + m`. No target: the 5 mm finger opening decides (`release_open_m`).
- Where the target comes from: `src/perception/source.py:537`: `target = float(sig[2]) if len(sig) > 2 else None`. The live reader `_finger_from_sensors` (same file, after line 580) returns three values; the third is `rs.commanded(self.data)[actuator]`, the robot's own ctrl (`src/robot_sensors.py:83`, `np.array(data.ctrl)`). The scripted tests give two values (travel, force), so for them the target is None.
- What the pick routine sends while holding: `src/mpvi_modules.py:656`: `S["grip"] = {"position": 0.0, "max_force": float(force)} if closing else open_g`. `src/commands.py:138-141` turns it into target 0.0 with a force cap. The control loop stores it as the hold target (`src/control_loop.py:670-672`) and ramps ctrl to it (interpolate mode). On the open: `open_g = task_cfg.get("finger_open", 0.044)` (`mpvi_modules.py:222`; `task_config.py:323, 414`: 0.044 m).
- Result: one closed value, **0.0 m**, held for the whole hold; the open value is 0.044 m. `perception_postplace_test.py` uses the same 0.0 and `rt.OPEN` (lines 83 to 90).

## 1b. The manual bench difference against the tool's tolerance

- `experiments/cc_bench_compare.py`: there is no tolerance. It computes the maximum absolute difference per column and prints it (lines 98 to 114; the variable `worst`, line 106 and 114, is computed and never used). The verdict is `filecmp.cmp(a, b, shallow=False)` (line 115): byte-identical or not.
- Exit codes (lines 32, 116 to 119): 0 = same environment and byte-identical; 1 = same environment and the numbers differ; 4 = the environment records differ (numbers printed "for information only").
- The Dec 24 run (largest difference 0.241728 deg, left joint 3, row 71, t = 8.60 s): the tool printed "byte-identical: no" and exited 4 (53 more pip packages). With matching environments it would have exited 1. So by the tool's own rule it is a fail at any size, not a pass within tolerance.
- Nothing regenerated.

## 1c. perception_spawn_wait_test and the retirement condition

- The check "no camera capture before enable (refreshes and ticks)" (`experiments/perception_spawn_wait_test.py:97`) builds a source directly with `enabled=False` (line 90, `make(enabled=False)`), refreshes a world and calls `tick()` 40 times, and asserts `frames.calls == []`. It tests the class's own flag.
- When `enable()` is called in a real run: `src/control_loop.py:463 to 470` writes the spawn pose (`set_qpos`, `mj_forward`) and then calls `cfg["on_spawned"]()`; `src/episode_runner.py:329 to 333` defines `on_spawned` as `cam.enable()`; `make_perception_source` builds the source disabled (`src/perception/source.py:1109`, `enabled=False`). So in the code, enable happens only after the spawn.
- Would the test fail if capture were enabled before the spawn? **No.** The test never calls `run_loop`, `run_episode`, `make_perception_source` or `on_spawned`. Making the factory return `enabled=True`, or calling `enable()` before the spawn write, leaves every check passing. It would fail only if `PerceptionSource` ignored its `enabled` flag. The other tests that touch `make_perception_source` (`perception_switch_test`, `perception_shared_source_test`, `perception_log_held_test`) replace it with a stand-in or build the source directly; none checks `enabled`.
- Conclusion: the retirement condition ("covers: no camera picture exists before the robot spawns") is met for the flag, not for the ordering relative to the spawn. Reported as asked; the file is not restored.

## 1d. The hotplate and the "fixed kind" rule (M922)

Why M922 passed `spots = None`: the camera stand-in's spot test (`src/perception/camera_frames.py:63 to 68, 71 to 83`) counts a pixel as occupied only when it belongs to the robot or a free-jointed body; the bench, the floor and the hotplate are not free, so a pixel on the hotplate reads as clear. A missed detection of the hotplate therefore looked like "the spot is seen empty". M922 (`docs/mpvi_decisions.md:957`) fused fixed kinds with no spot test, so the "old spot seen empty" rule never fired for them. The rule it protected against was removed by M948, but the same spot test now drives the "not_found" look trigger (M949, `fusion.py:186 to 191`), so the problem has moved, not gone.

Every place that treats the hotplate or a "fixed kind" differently:

| # | Where | What it does today |
|---|---|---|
| 1 | `src/task_config.py:1236` `PERCEPTION_CFG["fixed_kinds"] = (HOTPLATE_ID,)` | the list |
| 2 | `src/perception/source.py:901 to 906` (`_kinds_frame`) | `spots = None if label in fixed else fr.visible_spots_fn`: the hotplate's fusion gets no spot test, so it never asks for a "not_found" look |
| 3 | `src/perception/source.py:1012 to 1046` (`_export_kinds`, `_overwrite_hotplate`) | the hotplate's world-model entry is written by nothing from perception unless `hotplate_from_perception` is True (False by default, `task_config.py:1237`); with True only x and y are overwritten. The fused hotplate only goes to the kinds log |
| 4 | `src/world_model.py:385 to 497` (`SimGroundTruthSource`, `objects=False`) and `:573 to 605` (config source) | the hotplate entry (position, top height, orientation, "fixture") comes from the simulator's truth or the config, not from perception. `world_model.py:278 to 279` `plate_top_z()` reads it; `HOTPLATE_SHAPE` (`world_model.py:47`, half 0.09 m) is a constant |
| 5 | `src/perception/source.py:659, 735 to 760, 799 to 800, 850` | the beaker's support-surface choice reads the hotplate entry's position and top as a known height and footprint; while a beaker is unsettled the hotplate is "not a known height" (M1002) |
| 6 | `src/perception/source.py:911 to 933` (`_kind_locate`) | every non-beaker kind, the hotplate included, is located on the bench plane with the catalogue height and radius (`locator.known_height`, `known_radius`; `locator.py:54`). An object on top of the hotplate is mislocated, stated as a limit in the docstring |
| 7 | `src/perception/source.py:228 to 280` (`_chain`), `:406`, `:428 to 472` (`_look_aim`, `_judge_look`) | the look routine, "moved" and "lost" use `self.fusion` only (the beaker's fusion). The kind fusions (`self.kind_fusions`) get their look flags set by `fusion.update` but nothing ever aims a look at them or judges them |
| 8 | `src/perception/robot_moves.py` (one object per source: the beaker) | accidental push, grasp, drop and release are tracked for the beaker only; a pushed hotplate is not tracked |
| 9 | `src/end_of_run_report.py:22 to 27, 47` | the task's objects are `(beaker, hotplate)`; the status found/moved/lost is from the fusion object, not wired for kinds (M953) |
| 10 | tests: `perception_fusion_test.py` (f), `perception_kinds_test.py:70, 368 to 376` | pin the fixed-kind behaviour |

What would have to change for "one rule for all movable objects, hotplate included":

1. Remove the fixed-kind special case: rows 1 and 2 (and row 10's tests); fuse every kind with the spot test.
2. Make the spot test treat a missed hotplate correctly. Either the occupied set (`camera_frames.py:63 to 68`) must include every body of a known kind (so a pixel on it is "occupied", not "clear"), or the "present" decision must not depend on the segmentation. Which one is a design choice.
3. Run the look routine, the clear-look judgement (M950) and the lost status on every kind fusion, not only the beaker's (row 7). This is the largest change: aim, zone, depth read, `apply_look` and the bookkeeping are all written for one object.
4. Stop reading the hotplate's position, top height and footprint from the truth fixture and the config (rows 3, 4, 5 and the footprint test): the estimate must come from the fused sightings. The robot does not know them from the catalogue or from sim truth, so the height and the size need a perception source (the depth locator, which the beaker uses for unsettled objects, `source.py:612 to 642`, reads depth pixels instead of the catalogue height). `_kind_locate` (row 6) uses the catalogue height and radius and would need the same.
5. Give a moved hotplate a "known height" rule like the beaker's (M1002: unknown after a push or drop until seen resting), and a push or hold tracker for it (row 8).
6. Wire the lost and moved status into the report (row 9).

None of this was done; no code changed.

## 1e. Can the M950 clear-look merge join an object that was seen at the same time as the known one?

- The merge happens in `apply_look` (`src/perception/look_result.py:76 to 82`): the known object takes the candidate's estimate and sd, and the candidate's object is deleted. The candidate is chosen in `PerceptionSource._judge_look` (`src/perception/source.py:428 to 459`). It is used only when the known object's spot is clear and bare and the object is not present (`look_result.py:53 to 61`).
- Candidates are (a) unclaimed same-kind sightings that made a new object on the look's own frame, within near_m (0.15 m), (lines 436 to 444), and (b) same-kind objects born from an unclaimed sighting (`unclaimed_birth`), not held, within near_m, **born at or after the known object's `last_seen`** (lines 445 to 455: `if since is not None and float(b.birth_t) < float(since): continue`). This is M971: "A stranger that was already there while the object was seen does not (born before that)".
- So an object that was already in the fusion while the known object was last seen is never a candidate: an object seen alongside, in the same frames, is not merged. The test of that rule is `perception_look_result_test.py` check 7 ("a stranger beside the present one is kept") for the present case.
- What is not excluded: a second real object that first came into view after the known object's `last_seen`, or on the look frame itself, within 0.15 m of the known spot. When the known object's spot is bare, the look reads it as "moved to there", deletes that object and moves the known one onto it; two real objects become one. If `last_seen` is None the exclusion does not apply. The candidate's status (tentative or confirmed) is not checked.
- Not tested: no test builds a second real object that appears after `last_seen`.

## Needs a decision (David)

1. Part 1c: add a test of the enable-after-spawn ordering (for example, one that runs `run_loop` with a stub and checks that no frame is captured before `on_spawned`), or accept the gap?
2. Part 1d: the design choices in items 2 and 4 (how a hotplate's own pixels count in the spot test; where its position, height and size come from).
3. Part 1e: whether the new-object-near-a-bare-spot reading should also require that the candidate was never in view with the known object (it cannot know that).
4. Part 1b: regenerate the manual reference (already in the Dec 24 manual report).

## Noticed, not changed

- `experiments/cc_bench_compare.py:106 and 114`: `worst` is computed and not used.
- `src/mpvi_modules.py:656`: the force argument is passed as `max_force`; the closed target 0.0 is a literal in the code, not a config value.

## Technical block

- Tree `/home/vboxuser/projects/openarm-tracer-sim`, main. No test or simulation was run for this report (code reading only).
