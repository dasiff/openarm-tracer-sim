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

Status of the steps is in the sections below; this section is extended as each step lands.
