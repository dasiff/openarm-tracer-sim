# Shared scene builder (Dec 14 run, item 5a)

Worktree /home/vboxuser/projects/ot-p5a, branch p5a-scene-builder, from main 147c6b7. Not pushed, not merged.

## 1. Survey (before any change, main 147c6b7)

Question: which places load the robot and the scene XML, add the parts, and set the start state?

Result: the robot parts are added in one place (`RobotSimulator.__init__`). The task objects are added in one place (`load_task`). But three places load a scene or robot file themselves and repeat a subset of the same add steps, and a fourth repeats the battery and head for the safety filter.

### 1.1 The two builders

| # | Where | What it does | What it adds, in order |
|---|---|---|---|
| A | `src/simulator.py:40-127` `RobotSimulator.__init__` | `MjSpec.from_file(scene)` (87); adds the parts (88-100); compiles (101); sets the physics timestep and noslip (112-118); makes MjData (119) | arm and finger actuators (88, `src/arm_actuators.py`), base contacts (89), battery (90-91, `src/battery.py`), pedestal lift (92-93, `src/pedestal.py`), eagle body on the torso (94, `src/head.py`), cameras (95-96, `src/cameras.py`), face (97-98, `src/face.py`), then the caller's `spec_hooks` (99-100) |
| B | `src/task_beaker_hotplate.py:157-196` `load_task` | picks the scene and the hooks, calls A (188-191), then sets the start state | the hollow beaker (182/184, `src/beaker.py:50`); for `pour=` the second beaker and the balls (178-182, `src/pour_scene.py:88`); bench rails removed for `bench_open` (147-154, 185-186); `extra_hooks` (187); start state: `apply_task_poses` (192, `src/episode_start.py:32`), pour poses (193-195, `src/pour_scene.py:121`) |

### 1.2 Callers of A and B (no assembly of their own)

- `src/task_beaker_hotplate.py:127-141` `task_heights` (load_task, cameras off, 139).
- `src/task_beaker_hotplate.py:339-383` `make_task` reset (359-363): `mj_resetData` then `apply_task_poses`.
- `src/task_beaker_hotplate.py:386-405` `rebuild_task` (the replay recipe; load_task 398; reset 400-403).
- `src/replay.py:105-117`: recipe kind `task` calls load_task (109); recipe kind `scene` calls A with the pedestal only (115).
- `src/full_check.py:309`: load_task with an extra hook (`add_object_slots`).
- About 132 `load_task(` call sites in src/ and experiments/, and 22 `RobotSimulator(` call sites (experiments, scripts, src/replay.py, src/...).
- Direct A callers that pass their own knobs (these differ by design, see Needs a decision):
  - combined scene, cameras and pedestal: `experiments/combined_controller.py:284`, `experiments/cc_loop_tests.py:52`, `experiments/pedestal_lift_test.py:51`, `experiments/target_mode_test.py:64`, `experiments/safety_filter_plugin_smoke.py:30`, `experiments/experiments_loader.py:16`, `experiments/camera_snapshot.py:40` (`--scene`);
  - combined scene, battery on, face off: `experiments/rest_contacts_test.py:56`;
  - chemistry_lab.xml, defaults: `experiments/scene_viewer.py:14`;
  - robot description only (no scene file), A defaults or own knobs: `experiments/head_test.py:68`, `experiments/camera_head_episode_test.py:51`, `experiments/arm_sag_test.py:95`, `experiments/arm_kinematics_test.py:41`, `experiments/gripper_geometry_test.py:59`, `experiments/grasp_rules_test.py:59`, `experiments/gravity_ff_test.py:49`, `experiments/test_controller.py:23`, `experiments/run_basic_sim.py:28`, `scripts/diag/verify_20261101.py:24`.

### 1.3 Places that load the MjSpec themselves (the drift risk)

| Where | What it does | What it adds | Differs from A by |
|---|---|---|---|
| `experiments/arm_hold_drive_test.py:48-54` `Drive.__init__` | `from_file(SCENE)` (50), arm actuators only when `new` (51-52), pedestal (53), compile (54) | arm actuators (NEW only), pedestal | no base contacts, battery, head, cameras, face |
| `experiments/branch_jump_demo.py:283-296` `load_model` | `from_file(scene)` (293), arm actuators (294), compile (295), timestep | arm actuators | no pedestal, battery, head, base contacts, cameras, face |
| `src/safety_filter/robot_model.py:45-58` `load_robot_only_model` | `from_file(robot XML)` (54, no scene), battery (55), head (56), compile | battery, eagle body | no arm actuators, base contacts, pedestal, cameras, face (by design, module docstring) |

The same add functions are called in all three, so the parts themselves are shared. What is not shared is the order list and the choice of parts. The order is written out again in each place.

### 1.4 Not scene builders (listed so nobody goes looking again)

- `tools/survey_lab_map.py:78`: `MjModel.from_xml_path(scene)` on the raw scene, no robot parts. A survey of the lab map, outside src/ and experiments/.
- `experiments/self_orientation_check.py:358-366` and `experiments/localization_map_test.py:322-328`: copy the scene XML as text with one change (a moved stool), then load the copy through `load_task(cfg scene=...)`. A scene variant made by text edit; it is then built by B.
- Raw loads of `models/robot/combined_robot.xml` with no parts added (`from_xml_path`): several `experiments/stage2_*`, `sag_layer_test`, `open_catch_test`, `command_bridge_test`, `robot_vs_urdf_test`, `mock_policy_test`, and `safety_filter_roundtrip.py:94`. Robot only; not scene builders.
- Hook functions (parts, not builders, used only through the hook list): `add_hollow_beaker`, `add_pour_objects`, `add_object_slots` (`src/full_check.py`), `add_beaker_weld` (`experiments/episode_test_sources.py`).
- `src/cat_demo.py`: names a different scene file through a config; built by B.
- `src/cameras.py`, `src/head.py`, `src/face.py`, `src/battery.py`, `src/pedestal.py`, `src/base_contacts.py`, `src/arm_actuators.py`: the parts themselves.

### 1.5 Start state

One function does the start state for the task: `src/episode_start.py:32` `apply_task_poses`, called from B (192, 195), make_task reset (362), rebuild_task reset (403). Nothing to unify there.

### 1.6 What the survey says

- The order of the robot parts exists once, in A. Good.
- Three places (1.3) and the safety filter (1.3) repeat the step order and choose their own subset of parts.
- The rest is config (scene file, cameras, face, battery) and is passed explicitly.

## 2. Plan (decided in step 2 below, if any)

- `src/scene_builder.py`: one function that loads a scene file and adds the robot parts in A's order, with a keyword for each part (defaults = A's defaults), and returns the spec before compile. A calls it, then does what it did.
- The three direct loaders in 1.3 call it with their own subset of parts. Their subsets do not change, so their models do not change.
- The safety filter stays on its own loader (see Needs a decision).
- `experiments/scene_builder_same_test.py` compiles ten configurations through their public entry points and compares each with `experiments/baselines/scene_builder_reference.json`, made from the code before this change: counts, names in order (one hash per kind), geometry hash, start state and timestep.

## 3. What changed (step 2)

Commit: see the commit list in section 5.

| File | Change |
|---|---|
| `src/scene_builder.py` (new) | `build_spec(scene_path, *, arm_actuators, base_contacts, battery, pedestal_lift, head, cameras, face, spec_hooks)`: loads the file and adds the parts in A's order (arm actuators, base contacts, battery, pedestal lift, eagle body, cameras, face, hooks). Returns the spec, not compiled. Defaults = RobotSimulator's. |
| `src/simulator.py` | `RobotSimulator.__init__` calls `build_spec` with the same arguments it had. Imports of the add-helpers removed (only RobotSimulator imports this module). Compile, timestep, noslip, data unchanged. |
| `experiments/arm_hold_drive_test.py` | `Drive.__init__` calls `build_spec` with its own subset: arm actuators only when NEW, pedestal, no battery, base contacts, eagle body, face. The same parts as before. |
| `experiments/branch_jump_demo.py` | `load_model` calls `build_spec` with arm actuators only (no battery, base contacts, eagle body, face, pedestal). The same parts as before. |
| `experiments/scene_builder_same_test.py` (new, step 1) | Compiles ten configurations through their public entry points and compares them with the reference. |
| `experiments/baselines/scene_builder_reference.json` (new) | The reference: made from the code before the change (commit e2669d5; the scratch copy of that tree, `~/scratch/p5a_pre`, because the worktree already had the new module at the time). |
| `experiments/run_tests.sh` | One `run` line for the new test (after perception_locator_test). |
| `README.md` | Project tree line for `src/scene_builder.py`. |
| `docs/mpvi_decisions.md` | Row M740 (PROVISIONAL). |
| `docs/design_plan.md` | Section 21 with the status marker. |
| `docs/progress.md` | Task entry (replaces nothing; the task's own entry). |

Not changed: `src/task_beaker_hotplate.py` (load_task), `src/replay.py`, `src/safety_filter/robot_model.py`, `tools/survey_lab_map.py`, the spec-hook modules. So no line-pinned table in the four-doors guard moved.

Order: the new function calls the same add functions in the same order as RobotSimulator did before. The only change in the call sequence is that the file is loaded through `Path(...).resolve()` inside the builder, where RobotSimulator already resolved it; the path is the same.

## 4. Tests (step 3)

Reference write: from the pre-change tree (scratch copy), `--write-reference`, through run_capped CAP_GB=4, peak RSS 2.5 GB. Log `data/logs/scene_builder_ref_20261215_0214.log`. (A first attempt at 02:14 failed on a missing git-ignored data file in the scratch copy; the link was added and the rerun passed. No model was measured in the failed attempt.)

Check against the reference, after the change (CAP_GB=4, peak RSS 2.6 GB, log `data/logs/scene_builder_same_20261215_0215.log`):

| Check | Result |
|---|---|
| `experiments/scene_builder_same_test.py` | 12 of 12 PASS (exit 0) |
| `experiments/four_doors_guard_test.py` | exit 0 (no pinned line moved; `src/simulator.py` and `src/scene_builder.py` have no pins) |
| `experiments/safety_filter_structure_test.py` | exit 0 (robot_model.py untouched) |

Sensitivity of the fingerprint (from the reference itself): the NEW and OLD drive models have the same names and counts, and differ in the geometry hash (actuator gains); the cameras config differs from the no-camera config in its names. So the check does see the parts it is meant to see. Not run: a deliberate reorder as a negative control (the names hash is taken over the ordered list, so a reorder changes it; not tested by hand).

Targeted tests of the callers (run through run_capped CAP_GB=4, one at a time, 150 s apart; summary `data/logs/p5a_targeted_20261215_0215_summary.txt`):

| Test | Callers it covers | Result | Peak RSS |
|---|---|---|---|
| `scene_heights_test` | load_task (RobotSimulator via the task scene) | exit 0, 12 of 12 | 2.7 GB |
| `rest_contacts_test` | RobotSimulator, combined scene, battery on, face off | exit 0, 22 of 22 | 2.2 GB |
| `pedestal_lift_test` | RobotSimulator, combined scene, pedestal | exit 0, 19 of 19 | 2.3 GB |
| `gravity_ff_test` | RobotSimulator, robot description only | exit 0, 13 of 13 | 2.3 GB |

Not run: the pipeline episodes (CAP_GB=6 runs, pipeline_pick_place_run and the like). The pipeline output is the manager's byte check; the reference test shows the models are identical, and the pipeline reaches them only through load_task and RobotSimulator, which have the same order.

Not run by me: the stand-in byte check (the manager runs it). Pipeline tests not run (the byte check covers the pipeline output; the reference test covers the models).

## Needs a decision

1. **Safety filter robot-only loader** (`src/safety_filter/robot_model.py`, `load_robot_only_model`): still builds its own model (battery and eagle body). Its package may import only the robot helpers (`experiments/safety_filter_structure_test.py:27`, ALLOWED_PROJECT_IMPORTS). Options: (a) leave as it is (current; the robot-only model has its own fingerprint, SF-5); (b) add `src.scene_builder` to that allowlist, which changes what the structure test checks (David's call); (c) move the two add steps into a module the package may already import. Not changed.
2. **Subset experiments** (`arm_hold_drive_test` NEW and OLD, `branch_jump_demo`): they leave out the battery, the eagle body, base contacts, face and (for branch) the pedestal. Should they carry the full robot? That would change what they measure. Not changed.
3. **Experiments that pass their own knobs to RobotSimulator** (`rest_contacts_test` battery on, face off; `camera_head_episode_test`, `head_test` face off; `combined_controller` and the `cc_*` family at the defaults; robot-only versus combined scene). Named presets (for example "combined scene for the controller", "robot only, no face") would fix each set of choices in one place. That is a choice of which parts each experiment should have, so it is David's. Not done.
4. **`tools/survey_lab_map.py`** loads the raw scene with no robot parts (a survey of the lab map). Outside src/ and experiments/, so not changed. If it should use the builder, it would be `build_spec(..., arm_actuators=False, base_contacts=False, battery=False, head=False, face=False)`; compiled model identical in principle. Not checked.
5. **Scene variants by text edit** (`self_orientation_check.py`, `localization_map_test.py`): these copy the XML text. They are built by load_task, so they share the builder already. Left as they are.

## 5. Commits

- e2669d5: step 1 survey, report section 1, test file (reference to follow).
- 9077d0a: step 2, builder, callers, reference, test in run_tests.sh, docs (M740, design plan 21, README).
- 00f4284: step 3, targeted test results and progress.

Row M740 is PROVISIONAL. Not pushed.
