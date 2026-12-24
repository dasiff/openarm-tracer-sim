# Repository map

What each folder and important file is. The robot's code and tools only. The tests and launchers are in `experiments/`; they are listed in
`docs/experiments_index.md`. Paths are relative to the repository root. Read `README.md` first.

## Top level

| Path | What it is |
|---|---|
| `README.md` | How the robot works and how to run it. |
| `CLAUDE.md` | Working rules for Claude Code sessions (crash recovery, git, memory). |
| `requirements.txt` | Python packages for the venv (MuJoCo 3.13.0 is pinned). |
| `joint_catalog.csv` | The joint and actuator list of the combined robot model: name, type, address, range, the actuator it drives. Read by no code. |
| `LICENSE`, `.gitignore`, `.gitmodules` | Licence, ignore rules (`data/`, `.venv/`, `assets/private/`, `.claude/settings.local.json`), and the three robot description submodules. |

## `src/`: the robot's code

Import these as `from src import <module>`. Modules are grouped by job. Each line gives the module's main job.

**Simulator and robot model**

- `simulator.py`: generic MuJoCo simulator. Adds the arms, pedestal, battery, base contacts, neck, eagle camera, cameras and face at load time.
- `robot_specs.py`: hardware numbers (rates, actuator gains, camera specs, neck and pedestal placeholders). Numbers only; placeholders are marked.
- `task_config.py`: the decided values of the beaker task, one flat dictionary per block. Each value has a comment and a decision-row id.
- `robot_helpers.py`: finds arm actuators and joints, and the contact monitor.
- `arm_actuators.py`: the arm and finger position actuators, set up through MjSpec.
- `base_contacts.py`, `base_control.py`: the six low-friction base contact spheres, and the twist-to-velocity drive of the base.
- `pedestal.py`, `battery.py`, `beaker.py`, `face.py`, `head.py`: the pedestal lift, battery box, hollow beaker, robot face (visual only), and the pan-tilt neck that carries the eagle camera.
- `cameras.py`: simulated Orbbec cameras, rendered offscreen.
- `eagle_view.py`, `ray_occlusion.py`: where world points fall in the fixed eagle camera's image, and occlusion tests.
- `arm_kinematics.py`, `mink_arm.py`, `gripper_geometry.py`, `grasp_rules.py`: arm forward kinematics and Jacobian, IK with mink, the gripper's axes read from the model, and the rules for a map grasp.
- `gravity_ff.py`, `held_mass_ramp.py`, `weight_estimate.py`, `lift_weigh.py`, `holding.py`, `held_load_valid.py`: gravity feedforward, the ramp of the held mass, weighing, and the holding verdict.
- `sag_layer.py`, `sag_nudge.py`: the sag correction layer of the control loop (`SAG_LAYER_CFG` picks the rule).
- `elbow_guard.py`, `elbow_clearance_log.py`, `geo_kin_self_collision_filter.py`: the elbow height guard, its log, and a geo_kin collision filter for arm joint angles.

**Control loop and command sources**

- `control_loop.py`: `run_loop()`, the control loop. Routes commands, checks them, calls the safety filter and sag layer, and writes the targets. Works headless.
- `commands.py`: the command format (base, pedestal, arms, idle, request_teleop; gripper position and max force) and `validate_command()`.
- `command_channel.py`: the one channel every command to the simulator goes through (no-peeking rule).
- `bridge_clamp.py`, `bridge_override.py`, `bridge_shrink.py`: the command bridge: joint-buffer clamp, braking override and uniform shrink.
- `rate_limit.py`, `release_relax.py`, `open_catch.py`, `chunk_player.py`: rate limits on resume, relax at release, the open catch, and the chunk player.
- `keyboard_source.py`, `teleop_source.py`, `policy_source.py`, `mock_policy.py`, `vla_instruction.py`: command sources (keys, webcam operator, a policy function, the mock of the VLA interface, the VLA instruction text).
- `episode_runner.py`: generic episode runner. Takes a task dictionary (reset, policy, success check, time limits) and writes the log and summary.
- `episode_start.py`: writes the start state of an episode (spawn and scene setup).
- `run_record.py`, `replay.py`, `viewer_composite.py`: record a live run's inputs, replay them exactly, and render the viewer picture offscreen.
- `glfw_viewer.py`, `viewer_layout.py`, `ghost_robot.py`, `alert_sound.py`: the live window, the layout of its picture, the ghost robot drawn in the viewer, and the operator alert beep.
- `logger.py`, `signal_trace.py`, `elbow_clearance_log.py`: trajectory logging and diagnostic signal logs.

**World model and the no-peeking rule's doors**

- `world_model.py`: the knowledge base of objects, fixtures and the base pose. Modules read objects only through it.
- `robot_sensors.py`: door 1, the robot's own sensors (joints, efforts, fingers, clock).
- `scratch_state.py`, `episode_start.py`: scratch copies of the state used for checks, and the start state of an episode.
- `oracle.py`: door 3, the sim truth used for success checks and logs only.
- `fixture_map.py`, `world_collision.py`, `task_points.py`: the fixed fixtures of the lab map, collision checks of grasp poses against the world, and the task's points.

**Localizer and navigation**

- `odometry.py`, `odometry_log.py`: simulated wheel odometry with the error model, and its log against the true pose.
- `lidar.py`, `localization_map.py`: simulated lidar scans, and the localization map (a slice of the fixed scene at the scan plane).
- `localizer.py`: the particle filter.
- `localizer_runtime.py`, `localizer_setup.py`, `localizer_log.py`: the robot's own pose estimate in an episode, how it is built for a run, and its log.
- `self_orientation.py`: finds the pose when the start is unknown.
- `base_pose_source.py`: where the world model's base pose comes from (`"localizer"` by default, or the sim-truth stand-in).
- `nav_grid.py`, `nav_footprint.py`, `nav_planner.py`, `nav_smooth.py`, `nav_follower.py`: the navigation grid, the robot's outline, the A* planner, route smoothing, and the route follower.
- `staging_source.py`: the scripted staging. Brings the robot from spawn to the handoff pose (arms home, pedestal, drive, creep in).
- `move_rules.py`, `trajectory_dryrun.py`, `search_timeline.py`: the stop rules of one move, a dry run of planned moves, and the search display data.

**Stance selection**

- `stance_finder.py`: the stance finder core. Where the base can stand so every point is reachable.
- `reach_map.py`, `reach_model.py`: the grasp reach maps (IK flood fill), and a Gaussian model of them.
- `stance_select.py`: the bench stance selection used by the pipeline. Writes the chosen stance into the task config.
- `stance_checks.py`, `stance_passes.py`, `stance_sampling.py`, `stance_twins.py`, `full_check.py`, `home_clearance_map.py`: the checks of a candidate stance, the cheap and slow passes, the sampler, batched twins of the hard rules, the full check, and the home pose clearance map.
- `furniture_map.py`, `usable_edges.py`, `edge_sampling.py`, `support.py`, `approach_angle.py`, `bench_stance.py`: the layered furniture map, usable edges, edge sampler, support chain, approach angles, and bench support.
- `stance_score.py`: the heuristic stance score (design plan section 19). Not yet called by the pipeline.
- `stance_failure_log.py`, `stance_search_logging.py`: logs of the stance checks and searches.

**Safety filter**

- `safety_filter/`: the filter package. It is pure geometry and numbers. It never reads the simulator.
  - `config.py`: every filter setting, with its decision row.
  - `resolver.py`, `kong_style.py`, `link_rules.py`: the resolver (the only one now, `kong_style`) and its link categories.
  - `geometry.py`, `geometry_jit.py`, `pair_jit.py`, `batch_jit.py`, `tick.py`, `tick_arrays.py`: distances, compiled versions, and the per-tick state.
  - `gap_rule.py`, `push_direction.py`, `touch.py`, `world.py`, `shapes.py`, `robot_model.py`, `arm_conversion.py`, `arm_fk.py`: the gap rule, push directions, touch rules and held objects, world sources, robot shapes, the robot-only model, and conversions.
  - `braking.py`, `braking_math.py`: the braking layer above the resolver.
  - `object_detector.py`, `recording.py`: held-object identity, and the recording of each tick.
- `safety_filter_plugin.py`: the glue to the control loop (modes `off`, `shadow`, `on`). It reads the simulator's joint state, so it lives outside the package.
- `cat_demo.py`: the cat demo (test and video only).

**MPVI pipeline (the planner-driven path)**

- `mpvi_pipeline.py`: the minimal end-to-end pipeline for the beaker task: plan, orchestrator, modules, checker.
- `mpvi_planner.py`, `mpvi_prompts.py`, `mpvi_schemas.py`, `llm_gemini.py`: the one Gemini planner call, the paper's prompts (verbatim), the Pydantic schemas, and the Gemini client (structured output, retry, cache).
- `mpvi_plan.py`: the hand-written plan of the test task, in the paper's segment format.
- `mpvi_postprocess.py`: the keyword cross-check and the tags of the plan.
- `orchestrator.py`: runs the plan's segments in order and stops with a reason on failure.
- `mpvi_modules.py`: the modules the orchestrator runs, each behind a small interface.
- `grounding.py`: resolves each step's object phrases against the world model when the step starts.
- `mpvi_monitors.py`: monitors that log (the drop monitor also decides).
- `mpvi_vlm.py`: the VLM completion checker. In the code, not plugged in.
- `sequential_policy.py`, `task_policy.py`, `task_beaker_hotplate.py`, `task_config.py`: the stage combiner, the beaker task's policy, the beaker task (scene, success check, `make_task()`), and its config.
- `pour_scene.py`: the pouring scene (a second beaker and balls).

**Logging only**

- `signal_trace.py`, `elbow_clearance_log.py`, `odometry_log.py`, `localizer_log.py`: logging only. They do not change control.

## `tools/`: scripts that build or check generated data

| File | What it does |
|---|---|
| `import_openarm_description.py` | Fetches the pinned OpenArm description and regenerates `models/robot/` (never edit that folder by hand). |
| `openarm_import_generate.py` | The generator half of the import: expanded URDF and base file to `models/robot/combined_robot.xml`. |
| `neck_cad.py` | Reads the neck CAD (`assets/neck/OstrichArm.STEP`) and writes the neck geometry for `src/head.py`. |
| `survey_lab_map.py` | Surveys the lab's fixed fixtures from the scene and writes `data/safety_filter/lab_map.json`. |
| `build_filter_shapes.py` | Builds the safety filter's robot shapes (`data/safety_filter/robot_shapes.json`). |
| `never_close_sweep.py`, `never_close_dc.py`, `build_never_close.py` | Find robot-vs-robot shape pairs that can never come within margin, by sweep and by divide and conquer, and merge the lists. |

## `scripts/`: one-off diagnostics for the safety filter and the bridge

- `safety_filter_*.py`, `safety_filter_speed_run.sh`: studies of the never-close lists, the resolver fixtures and the speed gate (November 2026). Measurement only; nothing here is part of the filter.
- `safety_filter_speed_util.py`: helpers for the speed gate and its summary.
- `diag/`: checks of the command bridge and of two runs (November 2026). Read-only. They write under `data/diag/`.

## `models/`: scenes, objects and policies

- `robot/combined_robot.xml`: the generated robot file (Tracer base, pedestal, torso, arms, hands). **Generated by `tools/import_openarm_description.py`; do not edit by hand.** `robot/openarm_v1_reference.json`: the numbers it was made from.
- `scenes/chemistry_lab_beaker_hotplate.xml`: the scene of the beaker task (`src/task_config.py`). `chemistry_lab_beaker_hotplate_cat.xml`: the same with the cat demo.
- `scenes/chemistry_lab_combined.xml`: the default scene of the launcher and of several tests. `chemistry_lab.xml`, `chemistry_lab_tracer.xml`, `single_block.xml`: other scenes kept for experiments.
- `objects/beaker.xml`, `objects/hotplate.xml`: the beaker and hotplate bodies.
- `policies/`: `branch_jump_policy.py`, `waving_policy.py` (legacy demos), `dummy_policy.py` (single-block task). Used only by old experiments.

## `assets/`: CAD and private files

- `neck/`: the neck CAD (`OstrichArm.STEP`, `neck_cad.json`), the STL meshes of the head and servo parts, and `collision/` (convex collision shapes). Read by `tools/neck_cad.py`.
- `private/`: git-ignored. Face images (`neutral.png`, `smile.png`) for the robot's face. The robot runs without them; the head is then plain grey.

## `data/`: generated, git-ignored

Only `data/safety_filter/` is tracked (the fixtures and maps the filter reads). Everything else is generated and ignored by git:

- `data/reach_map/`, `data/reach_map_ext/`: the grasp reach maps used by the stance search.
- `data/safety_filter/`: plug-in recordings and runs (`plugin_runs/`), and the tracked fixtures.
- `data/stance_score/`, `data/stance_optimizer/`: the stance score's arm model and labelled stances, and the optimizer's runs.
- `data/localization_map/`, `data/bench_region_cache/`: the localization map and the bench region cache.
- `data/logs/`: run logs and suite summaries (`suite_<TAG>_summary.txt`). `data/locks/`: the MuJoCo lock file of the suite.
- `data/camera_head/`, `data/demo_record/`, `data/videos/`, `data/notebook/`: neck runs, the recorded demo, rendered videos and the notebook pictures.
- Older folders exist as well. See `docs/reports/20261212_0300_docs_sweep_dead_files.md` for the list of ones that look superseded.

## `legacy/`: old code for old experiments

- `controller.py`, `actuator_mapping.py`, `joint_addressing.py`: the old PD controller and its address tables. Nothing in `src/` imports them.
- `camera_mount_search.py`: a search for the old fixed camera mount. Retired (2026-12-07), kept for its record.
- See `legacy/README.md`.

## `deps/`: submodules, never edited

- `deps/OpenArm-Combined/`: the old combined robot model (the Tracer base, materials and meshes the generated file still uses).
- `deps/openarm_mujoco/`: the upstream OpenArm MuJoCo description.
- `deps/AgileX_Tracer/`: the Tracer base description.

Run `git submodule update --init --recursive` after a clone.

## `docs/`: documentation and records

- `README.md` (top level), `CLAUDE.md`: the entry points.
- `design_plan.md`: the roadmap, the status of each item, and the working rules (section 0).
- `mpvi_decisions.md`: one row per decision (M-rows for the MPVI work, NAV- for navigation, SF- for the safety filter).
- `mpvi_paper_excerpts.md`, `sew_mimic_paper_notes.md`: facts taken from the MPVI paper, and notes on the SEW-Mimic paper (own words).
- `TODO.md`: open questions for the team. `robot_reference.md`: reference values no code reads. `openarm_control_gains.yaml`: the real arm's joint gains (copied; read only by `experiments/gravity_ff_test.py`).
- `session_log.md`: decisions and problems by session, including how the environment was built.
- `progress.md`: the running log of tasks, runs and commits (crash recovery).
- `handoff_20261109.md`, `grip_force_sweep.md`, `reach_map_indexing.md`, `safety_filter_never_close_soundness.md`: notes on one subject each.
- `retired_scripts.md`: scripts deleted 2026-10-26 and how to restore them.
- `measured/bench_reach_band.json`: a measured reach band of the bench (data file).
- `reports/`: dated reports, named `<date>_<time>_<topic>.md`. Some have image or JSON files in a folder of the same name.

## `experiments/`: tests, launchers and studies

Test scripts (`*_test.py`), launchers (`combined_controller.py`, `beaker_hotplate_episode.py`, `pipeline_pick_place_run.py`, `replay_run.py`), the suite runners (`run_tests.sh`, `run_capped.sh`), and one-off studies. See `docs/experiments_index.md` for the ones still in use, and `experiments/known_failing.txt` for known failures.
