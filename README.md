# Robotics Simulation for Materials Lab

Simulation environment for Agilex Tracer mobile base + OpenArm bimanual robot in materials lab tasks.

Design and roadmap: see docs/design_plan.md (status of every planned item).


## Demo

Click the image below to watch the robot simulation in action.  Staging is unscripted, manipulation is scripted (for now) while we smooth out the manipulation and complete RL training.

[![Watch the robot simulation demo](https://img.youtube.com/vi/y51XVGbWWc8/hqdefault.jpg)](https://youtu.be/y51XVGbWWc8)

## Quick Start

The project has its own virtual environment (uv, Python 3.12, MuJoCo 3.13.0), set up to share the
locked versions of `openarm_teleop`. See `docs/session_log.md` for how it was built.

```bash
source .venv/bin/activate        # also sets the geo_kin license variable
python experiments/combined_controller.py                 # drive the robot with the keyboard
python experiments/combined_controller.py --mode teleop   # same, plus webcam teleoperation of the arms
python experiments/beaker_hotplate_episode.py --viewer    # the beaker-on-hotplate task: the task policy in auto mode (see below)
python experiments/replay_run.py DIR                      # replay a recording (--record-run / --record) and render its cameras to video
```

`--mode teleop` additionally needs the `openarm_teleop`, `geo_kin_core` and `XRT_devices` packages
(editable installs in the venv) and a webcam. `CC_FAKE_TELEOP=1` swaps in a scripted operator so
the teleop path can be tried without a camera.

## Controls (`experiments/combined_controller.py`)

| Keys | Action |
|---|---|
| Arrow keys, Space | drive / turn the base, stop |
| `1`-`8` / `Q`-`I` | left arm joints 1-7 and gripper: upper key increases, lower decreases |
| `A`-`K` / `Z`-`,` | right arm joints 1-7 and gripper: same layout |
| `Page Up` / `Page Down` | raise / lower the pedestal (placeholder lift actuator; the real hardware is unconfirmed) |
| `F2` | (teleop mode) switch the arms between the keyboard and the webcam operator |
| `F3` | save the simulated camera images to `data/camera_snapshots/` |
| `F4` | save a snapshot of the viewer |
| `F5` | toggle trajectory logging |
| `F6` | start / stop recording the viewer image to `data/recordings/viewer_<time>.mp4`, with a matching `_joints.csv` |
| `Esc` | quit |

Columns run shoulder (joint 1) to wrist (joint 7), then the gripper; the gripper's upper key opens
it. The arm keys are held to jog. In teleop the webcam operator owns the arm joints, so only the
grippers respond to the keys then. If the operator leaves the camera's view the arms hold their
last pose. The same legend is shown in the viewer's status panel.

**Operator keys in episodes** (`experiments/beaker_hotplate_episode.py --viewer`; they come on top of the keys above, and the keyboard source is
the same, so the base, arm and pedestal keys drive the robot whenever the operator is in charge):

| Key | Action |
|---|---|
| `F9` | take over from the task policy (auto to teleop); does nothing in teleop mode |
| `Enter` (or keypad Enter) | hand control back to the policy (teleop to auto); the policy continues its current stage; only while the operator has control |
| `Delete` | abort the episode now, outcome `ABORTED_BY_OPERATOR`; only while the operator has control (`Esc` still just quits the viewer) |

When the policy asks for the operator a red banner "OPERATOR NEEDED: <reason>" is shown and a short two-tone beep plays once (`src/alert_sound.py`:
a generated WAV played with `aplay`, terminal bell as a fallback); once the operator presses any key the banner turns blue and lists the keys that
apply ("OPERATOR CONTROL: Enter = hand back to policy, Delete = abort episode"). The keys are set in `src/episode_runner.py` (`hotkeys`).

**Recording (`F6`, or `--record` to start at launch; off by default).** The video is the viewer image (status panel and camera insets included). It plays
at the simulated rate (30 frames per second of sim time: one per redraw), however slowly the VM ran. The CSV has one
row per video frame, written as it goes: `video_frame`, `sim_time_s`, `wall_s`, the base pose, then
every arm joint and finger as `<joint>_pos` (actual) and `<joint>_target` (PD target). Run with
`CC_ROUNDROBIN=0` so the camera insets update at the full rate in the video.

The viewer shows the three simulated cameras (eagle and both wrists) along the bottom, plus the
operator webcam in teleop mode. Camera poses, field of view and resolution are placeholders until
the real mounting and Orbbec model are known (`src/robot_specs.py`).

**Eagle camera (fixed, no neck; SUPERSEDED 2026-12-08: the camera now sits on a pan-tilt neck, M456, see design plan 14.5; the text below is the history).** Since 2026-10-22 (decisions-log M153) the eagle camera is FIXED to the torso, on a small body on top of it (`EAGLE_BODY_SPECS`, `EAGLE_MOUNT` in `src/robot_specs.py`),
and there is no neck. The model is the Orbbec Gemini 335 as a stand-in (M158: colour field of view 86 x 55 degrees, rendered 640 x 360; the body, 90 x 25 x 30 mm, is a collision box); the mount (a
small mast on top of the torso, looking 50 degrees down) was chosen by a search (`experiments/camera_mount_search.py`, M166) and is a placeholder until the hardware team decides. The view moves only
with the pedestal height. Every camera check is "inside the fixed view": the targets inside the image with a 10 % margin (`src/eagle_view.py`) and not hidden (`src/stance_checks.OcclusionMeter`).
Nothing frames, follows or looks ahead; the neck, its keys, its solver and its tests were removed in step 2 of the fixed-camera change (docs/design_plan.md section 14).

### Performance on the VM

The development VM has only a virtual GPU, so the viewer defaults to settings that keep it responsive (about 0.9x real time in a viewer
episode, 0.95x in the launcher). The window redraws at 30 Hz (every 5th tick of the 150 Hz control tick; physics and control run every tick) and is paced to real time. The
camera insets in the window are a separate, cheap render (shadows off, 320x240, each camera at 1 Hz; `CC_INSET_HZ`, `CC_INSET_RES`, `CC_INSET_SHADOWS`,
`CC_DRAW_HZ`); the policy cameras (shadows on, 30 Hz, one camera per tick, the eagle camera without shadows) are rendered live only in policy mode
(`CC_POLICY_CAMS=0|1` overrides) and offline from a recording otherwise (see "Record live, render offline"). A camera render costs 25-40 ms on this VM, so
more inset updates cost real time. All the switches (`CC_*` environment variables, including `CC_BENCH_FRAMES=N` for per-phase timings and
`experiments/viewer_profile.py` for a profile) are documented in `_perf_settings` in `experiments/combined_controller.py`.

## Running the test suite

`bash experiments/run_tests_lanes.sh <reference_tag> <new_tag> [<extra_reference_tag> ...]` runs the full suite in two lanes (start it in a detached tmux session; the results go to `data/logs/suite_<new_tag>_summary.txt`). The reference is a finished serial run whose durations and peak memory plan the lanes. Extra tags (e.g. a 6 GB rerun) replace its peaks for the tests they cover; `<new_tag>` is required when extra tags are given. The serial runner is `bash experiments/run_tests.sh [TAG]`; known failures are listed in `experiments/known_failing.txt`.

**Time limits (M630, PROVISIONAL values).** Each test runs through `experiments/run_timed.py` under a limit of max(3 x its median, 600 s); the medians are in `experiments/test_medians.csv` (rebuild with `python experiments/test_medians.py`), and a test with no record gets 600 s. Only guest time counts: a VM stop (a clock gap over 30 s) is logged to `data/logs/suite_<TAG>_runner.log` and not counted. On a timeout the runner captures the evidence to `data/logs/suite_<TAG>/hang_<test>_<HHMMSS>/`, stops the test (TERM, then KILL) and marks it TIMEOUT. At the end of the run each timed-out test is rerun once alone (`experiments/run_timeout_reruns.sh`); both results stay in the summary. A process that survives KILL is marked HUNG (reboot needed) and the run carries on. The self-test is `experiments/runner_limits_selftest.py` (in the list).

## Project Structure

```
openarm-tracer-sim/
├── src/
│   ├── simulator.py         # Generic MuJoCo simulator (injects the cameras at load)
│   ├── cameras.py           # Simulated Orbbec cameras, offscreen rendering
│   ├── control_loop.py      # run_loop(): the control loop (router, command validation, optional exclusivity / hold); headless-capable
│   ├── commands.py          # Mode-tagged command format (base / pedestal / arms / idle / request_teleop; gripper position + max_force) and validate_command()
│   ├── base_control.py      # Twist -> free-joint velocity base drive
│   ├── base_contacts.py     # The base stands on six low-friction contact spheres (the wheel and caster meshes do not collide), added at load
│   ├── keyboard_source.py, teleop_source.py, policy_source.py   # command sources
│   ├── glfw_viewer.py       # Window, HUD, camera insets, recorder, snapshots
│   ├── eagle_view.py        # the fixed eagle camera's view: where points fall in its image (the one projection every camera check uses)
│   ├── arm_kinematics.py, gripper_geometry.py, grasp_rules.py   # B2: arm FK / Jacobian / IK in numpy; the approach axis, closing axis and pad centre derived from the model; the grasp rules (level, 12 bins)
│   ├── reach_map.py, arm_collision.py   # B2: the IK flood fill that builds the grasp reachability map (one arm, one approach bin), the collision filter, ReachMap (maps live in git-ignored data/)
│   ├── furniture_map.py, stance_finder.py   # B2: the two-layer furniture map from the scene's geometry, the stance finder core (tested on made-up cases; real maps wait for the URDF import)
│   ├── pour_scene.py        # B3: the pouring scene (a second beaker and balls for the liquid; opt in with load_task(pour=POUR_CFG)); experiments/pour_scene_test.py, pour_timing_test.py
│   ├── battery.py           # The battery pack (Anker SOLIX C800, 11.3 kg box on the deck behind the pedestal, BATTERY_SPECS; mount is a placeholder)
│   ├── face.py              # The robot's face: a visual-only head on the eagle camera's body (top of the torso), neutral / smile images from assets/private/face/ (git-ignored)
│   ├── staging_source.py    # Scripted staging: ARMS -> PEDESTAL -> DRIVE -> CREEP_IN -> DONE (HANDOFF), beaker-on-hotplate task
│   ├── sequential_policy.py # Generic policy of stages that run one after the other (any navigation stage, then any manipulation stage); hold / request-operator stages
│   ├── task_policy.py       # The beaker task's policy: the staging stage + an arm stage, combined by sequential_policy.py
│   ├── episode_runner.py    # Generic episode runner (a task supplies reset, policy, success check and time limits): timeouts, success, log, summary
│   ├── robot_helpers.py     # Robot-level helpers: arm actuator / joint ids, the contact monitor
│   ├── run_record.py, replay.py   # record a live run's physics inputs; replay it exactly (state check) and render its cameras to video
│   ├── rate_limit.py, alert_sound.py   # joint-target rate limiter (snap-back safety); the operator alert beep
│   ├── viewer_composite.py  # The live viewer's picture rendered offscreen from a state (replay --video viewer)
│   ├── viewer_layout.py     # The viewer's layout as plain functions (follow camera, status panel, banner, camera tiles), shared by the live window and the offscreen renderer
│   ├── robot_specs.py       # Rates, motor gains, camera specs (placeholders marked)
│   ├── geo_kin_self_collision_filter.py  # Arm joint angles through geo_kin's collision filter (starting point for the planned safety filter)
│   └── logger.py            # Trajectory logging
├── legacy/                  # controller.py, actuator_mapping.py, joint_addressing.py: kept only for old experiments (see legacy/README.md)
├── models/
│   ├── scenes/              # chemistry_lab*.xml, single_block.xml, ...
│   └── policies/            # Policy implementations
├── models/robot/            # The generated robot file combined_robot.xml (Tracer, one-joint pedestal, torso, arms, hands) and the URDF numbers it was made from (tools/import_openarm_description.py; do not edit by hand)
├── tools/                   # import_openarm_description.py: fetches the pinned updated robot description and generates models/robot/
├── deps/OpenArm-Combined/   # Old robot model (submodule, never edited): the Tracer, materials and meshes the generated file still uses
├── experiments/
│   ├── combined_controller.py     # Launcher for the interactive sim: keyboard, webcam teleop, policy, cameras (loop is in src/)
│   ├── cc_bench_scenarios.sh, cc_bench_compare.py, cc_loop_tests.py   # before/after regression scenarios, headless and hold-rule tests
│   ├── episode_test_sources.py    # Test-only helpers: cheat and grasp-force arm stages, base kick source
│   ├── beaker_hotplate_episode.py # Run beaker-on-hotplate episodes (auto / teleop mode, arm stage, viewer, recording)
│   ├── replay_run.py              # Replay a recording: state check and cameras to video / PNG frames
│   ├── cc_mode_tests.py, gripper_force_test.py, beaker_hotplate_correction_test.py   # tests: modes / operator keys / snap-back / restore; gripper force limit; base pose corrections
│   ├── sequential_policy_test.py  # test of the stage combiner with made-up stages (no simulation)
│   ├── target_mode_test.py        # test of the arm / gripper target modes (interpolate / hold) and of the per-source command rate
│   ├── nav_follower_corner_test.py       # pure test (no simulator): the route follower brakes to rest at each stop-and-turn corner (in run_tests.sh)
│   ├── stance_start_independence_check.py   # measurement (MuJoCo, not a suite test): the stance search with the remembered start vs the true start (NAV-13, N4)
│   ├── viewer_profile.py          # Where the wall-clock time of a viewer run goes (cProfile)
│   ├── localizer_uncertainty_honesty_check.py   # navigation Part C: does the localizer's reported spread cover its true error? Kinematic, 20 seeds. Run: `.venv/bin/python experiments/localizer_uncertainty_honesty_check.py --out <folder> [--quick]`; `--selftest` for the arithmetic checks (report docs/reports/20261212_0115_localizer_uncertainty_honesty.md)
│   ├── camera_snapshot.py         # Render the simulated cameras once to PNGs
│   ├── run_basic_sim.py, test_controller.py
│   └── visualize_workspace.py, ...      # seven obsolete scripts were retired 2026-10-26: see docs/retired_scripts.md (tag before-script-cleanup)
├── data/                    # Logged trajectories, camera snapshots, diagnostics
├── docs/
│   ├── TODO.md              # Roadmap and open items
│   ├── robot_reference.md   # Reference values no code reads (Tracer base figures, OpenArm summary, calibration status and to-do)
│   └── session_log.md       # Decisions, findings and problems, by session
└── README.md
```

## Beaker-on-hotplate episodes

The controller is told who is in charge, `auto` or `teleop` (`cfg["mode"]` of `src/control_loop.py`). In `auto`, ONE task policy
(`src/task_policy.py`) owns the whole task: its staging stage (`src/staging_source.py`, speeds / ramps / tolerances in `STAGING_CFG`,
poses in `TASK_CFG`) drives to the staging pose, sets the pedestal, moves both arms to the home pose (`home_q_left` / `home_q_right`: the "zombie pose" found by the home pose search, a placeholder
until the hardware team gives the real one; an optional random variation per joint, `home_variation_rad`, is off by default) and the beaker,
the hotplate and both grippers are then inside the fixed eagle camera's view; then its arm stage takes over (for now `hold`, or `request_operator`). The policy can ask for operator
control: the controller switches to `teleop` at once (the base stops, everything holds). In the viewer F9 takes over from the policy, Enter hands control back (the policy
continues its current stage, its arm targets gliding from where the operator left them, `src/rate_limit.py`; the pedestal is put back too, and the operator's time does not count toward a phase timeout) and Delete aborts the episode
(`ABORTED_BY_OPERATOR`); a banner shows "OPERATOR NEEDED: <reason>" (with a sound) after a request and the available keys while the operator
has control. Every switch is logged (`mode_switches` in the summary).
Exclusivity and the hold rule stay in the controller (on in episodes).

The episode runner is generic: `run_episode(task, model, data, ...)` knows nothing about the beaker. A task is a dictionary (see the docstring of
`src/episode_runner.py`): how to reset the scene, which policy to run, how to check success, the time limits, and how replay rebuilds the model. The beaker
task is built by `make_task()` in `src/task_beaker_hotplate.py`; its policy is `src/task_policy.py`, a sequence of stages (`src/sequential_policy.py`: a
the MPVI orchestrator of `docs/design_plan.md` §8 will run these stages, with the scripted staging standing in for its navigation module and the learned policy (the VLA, arm-only) as the arm stage, without touching the combining code).

`experiments/beaker_hotplate_episode.py [--mode auto|teleop] [--arm-stage hold|request_operator|cheat] [--viewer] [--repeat N]
[--cross-check] [--record] [--out DIR]` (`--mode teleop` needs `--viewer`: the operator drives from the start; `--repeat` reuses the model and compares the logs
byte for byte; `--cross-check` adds a fresh-load run; `--record` records each episode; `--out` defaults to `data/beaker_hotplate_episodes/...`) runs episodes (`src/episode_runner.py`), which only reset the scene, check success, enforce the timeouts and
save the log: success (`check_success`, after the handoff, whoever is in charge; `operator_assisted` is true if the operator had control),
`TIMEOUT` after 60 s of AUTO time after the handoff (paused while the operator has control) or 300 s of OPERATOR time
(`operator_timeout`; a teleop-start episode counts time 0 as the handoff and uses it), or `STAGING_FAILED` if staging cannot reach its pose
(1 cm / 1 degree after 3 corrective re-approaches, or a correction that is too large). Each episode writes `episode_log.csv` (10 Hz) and
`episode_summary.json`. The `hold` arm stage (expect TIMEOUT) and `cheat` (test only: teleports the beaker onto the hotplate 2 s after
the handoff, expect SUCCESS) exist to test the runner; `experiments/cc_mode_tests.py` tests the modes, the operator keys, the timeouts, the snap-back
safety (arm, gripper, base, pedestal) and the restore of the pedestal after a hand-back.

Outcomes: `SUCCESS`, `TIMEOUT` (auto time or operator time ran out; `timeout_kind` says which), `STAGING_FAILED`, `ABORTED_BY_OPERATOR` (Delete),
`OPERATOR_NO_RESPONSE` (the policy asked for the operator and the operator timeout expired with no key pressed at all), `ABORTED` (viewer closed / Esc).
The base pose is corrected after PEDESTAL (full controller) and after ARMS (creep only, with clearance checks) when it is outside 1 cm / 1 degree
(`correction_*` in `STAGING_CFG`; `experiments/beaker_hotplate_correction_test.py` forces each case).

**Navigation no-peeking (NAV-13, 2026-12-11).** The simulated base moves along its true heading: the robot sends only a body twist, and the simulator side projects it (`simulated_drive_velocity` in `src/base_control.py`). The route follower (`src/nav_follower.py`) brakes to rest at each stop-and-turn corner of a polyline route before it turns in place. The staging report also gives the true values beside the believed ones (keys ending `_ORACLE_true`, from `src/oracle.py`; logs only, never a decision). No new switch or setting. Checks:
`experiments/nav_follower_corner_test.py` (pure Python, no simulator; exits 0 on pass; in `run_tests.sh`) and
`MUJOCO_GL=egl .venv/bin/python experiments/stance_start_independence_check.py --out <fresh folder>` (a long MuJoCo run, not in `run_tests.sh`: it runs the stance search with the remembered start and with the true start on the moved layout and writes `<out>/compare.json`; it prints IDENTICAL or DIFFERS and exits 1 if they differ). Start it in a detached tmux session, with its log under `data/logs/`, as the project rules say.

**Route planner: heading-aware (NAV-20 to NAV-23).** NAV_CFG `planner` is `"2d"` by default (David, 2026-12-14: the heading planner becomes the default only when nav_pipeline_follow_test passes 14/14 with it); with `"heading"` the route's A* works over position and one of `heading_count` (16) lattice headings, so the base can turn in place (cost `turn_cost_m_per_rad`, 0.2, PROVISIONAL), starts at its current heading and arrives at the stance heading. `"2d"` is the old planner, kept for comparison. Pure check: `.venv/bin/python experiments/nav_heading_planner_test.py` (exit 0 on pass; in `run_tests.sh`). Planning time on the 30 layouts: `experiments/heading_planner_timing.py` (a MuJoCo load per layout; run it through `experiments/run_capped.sh`). The pipeline runs the planner only with `experiments/pipeline_pick_place_run.py --follow --planner heading|2d`.

**Navigation no-peeking steps 3 to 5 (N2, N7, N3, N8; decisions NAV-14 to NAV-16).** Pure checks (no simulator; exit 0 on pass; all in `run_tests.sh`): `.venv/bin/python experiments/nav_planner_map_test.py` (the planner's obstacles from the lab map and the world model), `.venv/bin/python experiments/nav_n7_forward_gate_test.py` (no forward move before confidence), `.venv/bin/python experiments/tilt_sensor_test.py` (the simulated tilt sensor). MuJoCo runs (not in `run_tests.sh`; start them in a detached tmux session with a log under `data/logs/`):
`MUJOCO_GL=egl .venv/bin/python experiments/nav_planner_map_compare.py` (old and new planner grid, prints the cells that differ; always exits 0) and
`MUJOCO_GL=egl .venv/bin/python experiments/self_orientation_check.py --out <fresh folder>` (the self-orientation study; the build has the creep to clear space on before confidence (NAV-40, `allow_creep_while_lost`) and the retry drive off (NAV-15, `allow_forward_before_confident`). For comparison only: `--strict-n7` turns both off (the N7 strict behaviour); `--allow-forward` turns the retry drive on too (creep on, both-on behaviour). Neither changes the config.) The localizer versions of the key follow tests (in `run_tests.sh`) are `.venv/bin/python experiments/nav_follow_localizer_test.py --only on` and `.venv/bin/python experiments/nav_pipeline_follow_localizer_test.py`; the second one's replay check currently fails (see the localizer section below).

**Snap-back safety.** On resume every subsystem starts from where the operator left it and the policy then moves it toward what it wants: the base controllers
slew from the applied Twist, the arm and gripper targets are rate-limited from the applied targets (`src/rate_limit.py`; `arm_max_speed` 1.0 rad/s,
`gripper_max_speed` 0.05 m/s), the pedestal is put back, and the operator's time does not count toward a phase timeout.

**Gripper force limit.** A gripper command is a finger travel or `{"position": m, "max_force": N}` (per finger, like the ROS gripper command). The grippers stay
position-controlled; the loop writes `max_force` into the finger actuators' force range each tick, clipped to the hardware ceiling (9 N per finger, `ARM_ACTUATOR_SPECS["fingers"]["force_limit"]`; one actuator drives both fingers, so its force range is twice that). Omitted means the ceiling; `max_force <= 0` is rejected. The limit is recorded per tick and replayed.
`experiments/gripper_force_test.py` closes the gripper on the beaker at 1 N, 2 N and the ceiling and measures the contact force. The beaker is hollow glass
(70 mm, 100 mm tall, 2 mm walls: a ring of 24 thin boxes and a bottom disk, 100 g of glass plus a 100 g rigid "liquid" mass low inside), built into the model at load
time from `BEAKER_CFG` (`src/beaker.py`); its friction against the gripper is 0.4 (explicit contact pairs: the finger geoms' priority would otherwise win), and the
per-object gripper force cap is `GRIP_FORCE_TABLE` (glass beaker 8 N). `experiments/beaker_hollow_test.py`, `home_pose_test.py` and `grasp_lift_test.py` test them.

**The robot's face** (`src/face.py`, `FACE_CFG` in `src/robot_specs.py`; visual only). The eagle camera's body (on top of the torso) carries a head-sized ellipsoid with a face image on its front, and the eagle camera
sits on its forehead, outside the surface. The two images (`neutral.png`, `smile.png`) are loaded from `assets/private/face/`, which is git-ignored; if one is missing the
head is plain grey and one line is printed, no error. `--no-face` (`combined_controller.py`, `beaker_hotplate_episode.py`, `replay_run.py`) leaves the head out. The episode
runner shows the neutral face and switches to the smile when the success check passes; after a success the episode runs 2 more seconds (`success_linger_s`), then stops.
`beaker_hotplate_episode.py --stop-after-handoff S` ends an episode S seconds after the handoff (outcome `STAGING_COMPLETE`; the default is 2 s with `--viewer` and the hold arm
stage). The head has no mass and no collision, is in geom group 5, which every policy camera and inset leaves out (so no training image contains it), and is drawn only by the
window viewer and the composite picture of the notebook videos. The replay fingerprint (`model_hash`) ignores it, so recordings verify the same with the face on, off or plain.
The camera tiles of the viewer are in the order eagle, left wrist, right wrist (the left hand's view on the left).

### Navigation without the true pose (localizer mode)

`NAV_CFG["base_pose_source"]` picks the base pose the staging uses: `"localizer"` (the default: the robot's own estimate; the robot starts by turning in place and hands its estimate over when confident) or `"sim_truth_stand_in"` (the pinned runs, set by a script that says so; no localizer, so the START, RELOCATE and self-orientation phases never run). With `NAV_CFG["follow"]` True in localizer mode the route follower drives on the estimate (decision NAV-15). There is no forward move before confidence: `SELF_ORIENTATION_SPECS["allow_forward_before_confident"]` is False in the build, so a start that needs the creep to clear space or the retry drive stops with "start not clear: N7 forbids the creep" or "full turn failed: N7 forbids the retry drive". Set it to True only to compare with the old behaviour. The drive starts only at rest inside the confidence belt (`LOCALIZER_SPECS` `drive_confident_pos_sd_m` and `drive_confident_heading_sd_rad`, provisional); outside it the stage stops with "not confident at handover". No command starts a localizer run with follow on yet: `experiments/localizer_remembered_staging.py` refuses follow on.

The lean check in localizer mode reads a simulated tilt sensor (`src/tilt_sensor.py`, decision NAV-16): the true lean of the base plus a bias and a seeded random error, one reading per control tick. `robot_specs.TILT_SPECS` holds `sd_deg` 0.1 and `bias_deg` 0.0 (both provisional: MEMS-class noise, bias assumed calibrated). Pinned sim-truth runs keep the world-model tilt. The tests: `experiments/tilt_sensor_test.py` (pure: noise, bias, seeds, the 1.0 deg limit); `experiments/nav_follow_localizer_test.py` and `experiments/nav_pipeline_follow_localizer_test.py` (the key follow tests on the robot's own estimate, no pin; the arrival and handoff errors are reported against 2 cm and 1 deg, not failed; pass criteria provisional). The pinned versions (`nav_follow_sim_test.py`, `nav_pipeline_follow_test.py`) are unchanged.

Known open: `nav_pipeline_follow_localizer_test.py` has 13 checks that pass, but its replay check fails at the settle. In localizer mode the settle's gravity feedforward reads the base pose through the world model, which holds the localizer's belief; `src/replay.py` sets no base pose source, so a replay settles on the true pose. Localizer-mode runs are therefore not replayable as built (decision needed; see docs/reports/20261212_0700_nav_nopeeking_job11_final.md).

## Perception stand-in (object source switch)

The world model's beaker can come from the simulator's truth (the default) or from the perception stand-in chain: a fake detector on the eagle
camera's image, a 3-D locator on the bench top (or hotplate top), and a fusion that keeps an estimate and its uncertainty (design plan section 18).
Only the camera module (`src/perception/camera_frames.py`, labelled PERCEPTION STAND-IN) reads the simulator's object state; the rest of the chain
reads the robot's own camera pose and encoders.

- Switch: `PERCEPTION_CFG["source"]` in `src/task_config.py` (`"sim_truth"` by default, or `"perception"`); a script can override it with
  `src/perception_source.py` (`set_setting`, `clear`). The stance search always keeps truth.
- Run one normal pick and place with the stand-in (the beaker's estimate is written to `perception_log.csv` in the run folder, its ORACLE
  truth column is for the chart only):
  `MUJOCO_GL=egl python experiments/pipeline_pick_place_run.py --seed S --out <run folder> --perception`
  Without `--perception` nothing changes (the summary and the log are the same as before).
- Tests (pure, no scene): `experiments/perception_switch_test.py`, `experiments/perception_no_peek_test.py`; the step-1 tests
  `perception_detector_test.py`, `perception_locator_test.py`, `perception_fusion_test.py`.
- Open items and the interim choices are in design plan section 18.8 (the locator's box-centre bias for oblique views is the first one to decide).

## Record live, render offline

`combined_controller.py --record-run DIR` (or `beaker_hotplate_episode.py --record`) records what the physics received on every
tick (the ctrl vector of every physics step and the base velocity, exact float64) plus state hashes, about 150 KB per sim second. `experiments/replay_run.py DIR`
replays it headless: the states must match the live run bit for bit (same machine and MuJoCo version), and it renders the policy
cameras to one MP4 per camera (`eagle_cam.mp4`, ...) at 30 Hz, 640x480, each camera with its own shadow setting, about 25 MB
per sim minute for the three cameras. Options: `--video none|preview|training|viewer` (verify only / lossy MP4, the default / lossless PNG frames
`<camera>/<tick>.png`, about 230 MB per sim minute), `--cameras`, `--hz`, `--size`, `--shadows policy|on|off`, `--from-tick/--to-tick` for a clip, `--max-ticks`,
`--codec` and `--quality` (the OpenCV build has no H.264; MPEG-4 and VP9 work). The exit status is 1 if the replay does not match.
`--video viewer` renders the live viewer's picture offscreen (follow camera, status panel, the three camera tiles; `src/viewer_composite.py`) as one 1920x1080
MP4 at 30 frames per sim second with shadows on everywhere, plus a PNG of the same picture at the handoff (`--name STEM`, `--after-handoff S`): e.g.
`replay_run.py DIR --video viewer --after-handoff 3 --out data/notebook --name staging_run_<date>` (about 26 minutes of rendering for the 41 s staging clip, 34 MB). See `src/run_record.py` and `src/replay.py`.

## Features

- **MuJoCo physics**: 750 Hz physics and PD control, matching the OpenArm ros2_control loop.
- **PD control**: proper actuator mapping (20 controlled joints, `right_joint1`, `left_finger2`, ...).
- **Mobile base**: velocity-driven Tracer base (see the note in `combined_controller.py` for why). It stands on six low-friction contact spheres
  (`BASE_CONTACT_SPECS`) so the forced velocity does not tip it; a stopped base is held by the velocity servo, not by friction.
- **150 Hz control tick** (5 physics steps). Arm and gripper targets between two commands follow `cfg["target_mode"]`: `"interpolate"` (default; a linear ramp over the
  source's command period, 33 ms for a 30 Hz policy) or `"hold"`. A source or policy stage declares its command rate with `hz`.
- **Simulated cameras**: eagle and wrist cameras rendered offscreen at 30 Hz.
- **Webcam teleoperation**: MediaPipe pose to SEW-Mimic retargeting through geo_kin.
- **Generic simulator**: works with any scene XML.

## Status

- [x] Project infrastructure, generic simulator, PD controller with actuator mapping
- [x] Chemistry lab scene with the mobile manipulator
- [x] Keyboard control of base and both arms and grippers
- [x] Simulated cameras (placeholder poses)
- [x] Webcam teleop wired into the controller (tested with a scripted operator only)
- [x] Fixed eagle camera (the neck was removed, M153), beaker-on-hotplate task, scripted staging with base pose corrections, auto / teleop modes with operator handoff, gripper force limits
- [x] Record a live run and replay it exactly, rendering the cameras offline
- [ ] Hand tests with a real keyboard and the real gripper / camera / pedestal specs (see `docs/TODO.md`)
- [ ] Teleop tested with a real camera
- [ ] Learned policy integration
- [ ] Sim-to-real validation

See `docs/TODO.md` for the open items.

## References

- [MuJoCo Documentation](https://mujoco.org/)
- [Robot Danger Lab Wiki](https://github.gatech.edu/pages/Robot-Danger-Lab-GT/robot-danger-lab-wiki/)
- [OpenArm Repository](https://github.gatech.edu/rkothari40/OpenArm-Combined)
