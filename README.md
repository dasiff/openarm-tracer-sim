# OpenArm Tracer simulation (materials lab)

A MuJoCo simulation of the Agilex Tracer mobile base with two OpenArm arms, for materials-lab tasks.
The first task is to move a beaker onto a hotplate.

Demo (click the image to watch the robot in the simulation). Staging is scripted and manipulation is scripted for now:

[![Watch the robot simulation demo](https://img.youtube.com/vi/HCDmz0sM24U/hqdefault.jpg)](https://youtu.be/HCDmz0sM24U)

Everything here is simulated. Every hardware value (camera poses, gripper specs, pedestal, base heights) is a placeholder
until the hardware team confirms it. Open questions are in `docs/TODO.md`.

## How the robot works

### Main modules

- **World model** (`src/world_model.py`). The one place where the planner, the checks and the controller read objects and the base pose.
  Each entry has a position, properties (for example "held_by") and a source. Fixtures come from the lab map.
  Code reads the robot's state only through the four doors of the no-peeking rule: sensors, world model, oracle (checks and logs only) and map (design plan section 0).
- **Localizer and navigation** (`src/localizer*.py`, `src/self_orientation.py`, `src/odometry.py`, `src/lidar.py`, `src/nav_*.py`, `src/staging_source.py`).
  The robot estimates its own base pose from a simulated wheel odometry and a lidar, against a localization map. A particle filter tracks the pose,
  and a self-orientation procedure finds it when the start is unknown. The default base pose is this estimate
  (`NAV_CFG["base_pose_source"]` = `"localizer"`, decisions NAV-11 and NAV-12). The staging drives the base to its pose in one of two ways.
  By default it uses the scripted go-to-pose drive. With `NAV_CFG["follow"]` on, the navigation core plans an A* route (`src/nav_planner.py`)
  and the route follower drives it (`src/nav_follower.py`; decision M149).
- **Stance selection** (`src/stance_finder.py`, `src/stance_select.py`). Chooses where the base stands and the pedestal height, so that every
  task point is inside an arm's reach and the fixed eagle camera's view. It uses the grasp reach maps (`data/reach_map*`, built by `experiments/reach_map_build.py`).
  The stance is chosen once per plan. The heuristic stance score (`src/stance_score.py`, design plan section 19) is not wired in yet.
- **Safety filter** (`src/safety_filter/` and the plug-in `src/safety_filter_plugin.py`). Looks at the arm targets before they reach the robot.
  It checks arm-against-arm and arm-against-world clearance, held objects and a level hand, and changes the targets when they are unsafe.
  It is on by default in the control loop. The package never reads the simulator; the plug-in does the reading. The slow stop for "no safe pose found"
  is not built yet (design plan section 16, stage 4).
  **Surface exemption of a pick or place (row M1068, David Dec 28; branch hotplate-camera only, switch `SAFETY_FILTER_PLUGIN_CFG["surface_exemption"]`, default on, PROVISIONAL).**
  While the plan's pick or place step runs, the surface the object rests on (pick) or goes onto (place), and a lower surface only if the thickness between it and the object is under
  10 mm + 3 sd, have no margin for the wrist (link 7), palm, fingers and held object of that hand; those parts are speed-limited to 0.04 m/s (the landing speed) inside the surface's
  danger zone. The forearm and elbow keep the full margin. An ESTIMATED object beside the stack that is not the target (an uncertain neighbour, row M1078, switch
  `SAFETY_FILTER_PLUGIN_CFG["uncertain_neighbours"]`, default on) is treated the same way for those parts: no margin, no stop and no push, only the speed limit inside 10 mm + 3 sd; fixed
  furniture outside the stack keeps its stop. Code: `src/safety_filter/exempt_stack.py`, `surface_exemption.py`, `touch.py`. Each run writes
  `<run>.exempt.json` next to the filter recording (stack tables, smallest gaps, top speed in the zones, start and end events).
- **Control loop** (`src/control_loop.py`, `src/commands.py`, `src/base_control.py`). Runs at 150 Hz; physics runs at 750 Hz (5 physics steps per tick).
  Command sources (keyboard, teleop, a policy) send commands. The loop checks them, sends the arm and gripper targets to position actuators,
  and drives the base from a forward speed and a yaw rate.
- **MPVI pipeline** (`src/mpvi_pipeline.py`, `src/mpvi_planner.py`, `src/mpvi_postprocess.py`, `src/orchestrator.py`, `src/grounding.py`).
  Based on the MPVI paper. Before the episode, one Gemini call turns the instruction into a list of steps (`src/mpvi_prompts.py` holds the paper's prompt).
  The orchestrator runs the steps in order: navigation steps through the staging, and manipulation steps through the scripted pick or place.
  For now the sim oracle decides pick and place completion. The VLM checker (`src/mpvi_vlm.py`) is in the code but not plugged in.
  The learned arm policy (VLA) is not built; the arm stage is scripted.

The beaker episode (`experiments/beaker_hotplate_episode.py`) runs the same control loop and safety filter, but with a fixed task policy
(`src/task_policy.py`) instead of the planner. Its staging drives to the staging pose in `TASK_CFG`, then an arm stage runs (`hold`, `request_operator`, or the test-only `cheat`).

```
 task text
     |
     v
 MPVI planner (Gemini, once per episode)
     |
     v
 orchestrator ---------------------------+
     |                                   |
     v                                   v
 navigation                        manipulation
 (stance selection, staging,       (scripted pick and place;
  route follower)                   no learned arm policy yet)
     |                                   |
     +-----------------+-----------------+
                       |  base, arm and gripper commands
                       v
 safety filter (on by default)  <---- world model (objects, base pose)
                       |                     ^
                       v                     |
 control loop (150 Hz) -----> MuJoCo robot   localizer <---- odometry, lidar
```

The episode runner (`src/episode_runner.py`) runs any task that has a reset, a policy, a success check and time limits.
The beaker task is built in `src/task_beaker_hotplate.py`. The robot's neck and eagle camera are described in "Viewer and replay" below.

## Setup

```bash
git submodule update --init --recursive      # the three robot description submodules under deps/
source .venv/bin/activate                    # Python 3.12, MuJoCo 3.13.0; also sets GEO_KIN_LICENSE
```

- The virtual environment `.venv` is set up with uv (see `docs/session_log.md` for how it was built and which versions it pins).
  `.venv/bin/activate` points `GEO_KIN_LICENSE` at the licence file outside the repository. Never copy the licence into the repository.
- Headless runs (tests, renders) use `MUJOCO_GL=egl`. The test runners set it.
- Teleop (`--mode teleop`) also needs the editable installs `openarm_teleop`, `geo_kin_core` and `XRT_devices`, and a webcam.
  `CC_FAKE_TELEOP=1` replaces the webcam with a scripted operator.
- The MPVI planner needs a Gemini API key. Set `GEMINI_API_KEY`, or put `GEMINI_API_KEY=...` in
  `~/.config/openarm-tracer-sim/secrets.env` (outside the repository; never commit it or write it to a log).
  Plans are cached by instruction in `experiments/llm_cache/`, so a cached instruction runs without the key.
- The generated robot file `models/robot/` is never edited by hand. Regenerate it with `tools/import_openarm_description.py`.
- `data/` is git-ignored. Logs, maps, recordings and baselines go there.

## Running an episode

```bash
python experiments/beaker_hotplate_episode.py --viewer                 # beaker on hotplate, auto mode, with the viewer
python experiments/beaker_hotplate_episode.py --mode teleop --viewer   # the operator drives from the start
python experiments/beaker_hotplate_episode.py --repeat 3               # repeat runs and compare the logs byte for byte
python experiments/beaker_hotplate_episode.py --record --out DIR       # record each episode for replay
python experiments/pipeline_pick_place_run.py --seed 1 --out DIR       # one pick and place through the MPVI pipeline (needs the planner or a cached plan)
```

Options of `beaker_hotplate_episode.py`: `--mode auto|teleop`, `--arm-stage hold|request_operator|cheat`, `--viewer`, `--repeat N`,
`--cross-check` (adds a fresh-load run), `--record`, `--out DIR` (default `data/beaker_hotplate_episodes/...`), `--no-face`,
`--stop-after-handoff S` (stop S seconds after the handoff, outcome `STAGING_COMPLETE`).

Each episode writes `episode_log.csv` (10 Hz) and `episode_summary.json`. The outcomes are:

| Outcome | Meaning |
|---|---|
| `SUCCESS` | the success check passed after the handoff (`operator_assisted` is true if the operator had control) |
| `TIMEOUT` | 60 s of auto time after the handoff, or 300 s of operator time (`timeout_kind` says which) |
| `STAGING_FAILED` | staging could not reach its pose (1 cm and 1 degree after 3 corrective re-approaches, or a correction that was too large) |
| `ABORTED_BY_OPERATOR` | the operator pressed Delete |
| `OPERATOR_NO_RESPONSE` | the policy asked for the operator and no key was pressed before the operator timeout |
| `ABORTED` | the viewer was closed (Esc) |
| `STAGING_COMPLETE` | `--stop-after-handoff` ended the episode |

The base pose is corrected after the pedestal step (full controller) and after the arm step (creep only, with clearance checks)
when it is more than 1 cm or 1 degree off (`correction_*` in `STAGING_CFG`).

**Operator control.** The policy can ask for the operator. The controller then switches to `teleop`: the base stops and everything holds.
A red banner "OPERATOR NEEDED: <reason>" and a short beep show. Every switch is logged in `mode_switches` in the summary.
Hand-back is safe: the arm and gripper targets are rate-limited from where the operator left them (`src/rate_limit.py`), the pedestal is put back,
and the operator's time does not count toward a timeout.

**Gripper force.** A gripper command is a finger travel, or `{"position": m, "max_force": N}` per finger. The ceiling is 9 N per finger.
`experiments/gripper_force_test.py` measures the contact force.

## Controls (`experiments/combined_controller.py`)

```bash
python experiments/combined_controller.py                                  # drive the robot with the keyboard
python experiments/combined_controller.py --mode teleop                    # the same, plus webcam teleoperation of the arms
python experiments/combined_controller.py --safety-filter off|shadow|on    # safety filter: off, record only, or on (default)
```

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

Columns run from shoulder (joint 1) to wrist (joint 7), then the gripper. The upper gripper key opens it. The arm keys are held to jog.
In teleop the webcam operator owns the arm joints, so only the grippers respond to the keys. If the operator leaves the camera's view,
the arms hold their last pose. The viewer's status panel shows the same legend.

**Operator keys in episodes** (`beaker_hotplate_episode.py --viewer`; they come on top of the keys above):

| Key | Action |
|---|---|
| `F9` | take over from the task policy (auto to teleop); does nothing in teleop mode |
| `Enter` (or keypad Enter) | hand control back to the policy; only while the operator has control |
| `Delete` | abort the episode now, outcome `ABORTED_BY_OPERATOR`; only while the operator has control (`Esc` still just quits the viewer) |

The keys are set in `src/episode_runner.py` (`hotkeys`).

## Viewer and replay

**The viewer** shows the simulation, a status panel, and the camera pictures along the bottom: the eagle camera, then the left and right wrist cameras
(the left hand's view on the left), plus the operator webcam in teleop mode. If the window must be opened from a shell that has no display set (on the VM), use:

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

**Time limits (M630, M650 to M653; PROVISIONAL values).** Each test runs through `experiments/run_timed.py` under a limit of max(3 x its usual time, 600 s). The usual time is the median of the test's last 5 successful (exit 0) runs, and it is updated automatically: after every pass the runner appends the test's counted guest seconds to `data/runner_history.csv` (git-ignored; the file is locked and rewritten through a temp file). Failed and timed-out runs are not recorded. A test with no history yet uses its median in `experiments/test_medians.csv` (rebuild with `python experiments/test_medians.py`); a test with neither gets 600 s. Only guest time counts: a VM stop (a clock gap over 30 s) is logged to `data/logs/suite_<TAG>_runner.log` and not counted. On a timeout the runner captures the evidence to `data/logs/suite_<TAG>/hang_<test>_<HHMMSS>/`, stops the test (TERM, then KILL) and marks it TIMEOUT. At the end of the run each timed-out test is rerun once alone (`experiments/run_timeout_reruns.sh`); both results stay in the summary. A process that survives KILL is marked HUNG (reboot needed) and the run carries on. The self-test is `experiments/runner_limits_selftest.py` (48 checks, about a minute; not in the suite list): it uses `experiments/runner_stubborn_fixture.py`, a process that ignores TERM, for the KILL path, and a mocked liveness check for the HUNG path. The runner writes its history to `RUN_TIMED_HISTORY` if that variable is set (the self-test uses a scratch file).

## Project Structure

```
openarm-tracer-sim/
├── src/
│   ├── simulator.py         # Generic MuJoCo simulator (injects the cameras at load)
│   ├── scene_builder.py     # build_spec(): loads a scene and adds the robot's parts in one fixed order (RobotSimulator and the subset loaders use it)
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
```bash
DISPLAY=:0 XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1) python experiments/combined_controller.py
```

Speed on a VM without a GPU is about 0.9x real time in an episode. The window redraws at 30 Hz. The camera insets are a separate, cheap render
(`CC_INSET_HZ`, `CC_INSET_RES`, `CC_INSET_SHADOWS`, `CC_DRAW_HZ`). All switches are `CC_*` environment variables,
documented in `_perf_settings` in `experiments/combined_controller.py`. `CC_BENCH_FRAMES=N` prints per-phase timings, and
`experiments/viewer_profile.py` profiles a run. Do not add text with `mjr_overlay` per frame: it aborts the viewer on this VM (the HUD is an OpenCV bitmap).

**The eagle camera and the robot's neck.** The eagle camera (an Orbbec Gemini 335 stand-in, decision M158) sits on a small pan-tilt neck
fixed to the top of the torso (`src/head.py`, `HEAD_CFG` in `src/robot_specs.py`; decision row M456 and design plan section 14.5).
The neck is on in every run. The head holds its working pose unless a command moves it (`HeadController` in the control loop).
The camera pose and the neck geometry are placeholders. Camera checks ask whether the targets are inside the eagle camera's view with a 10 % margin
and not hidden (`src/eagle_view.py`, `src/stance_checks.OcclusionMeter`). The robot's face (`src/face.py`) is a visual head on the eagle camera's body. Its images come from
`assets/private/` (git-ignored); `--no-face` leaves it out. It is not in any policy camera image.

**Recording a live run.** `F6` in the viewer, or `--record` at launch, records the viewer image. It plays at the simulated rate
(30 frames per second of sim time), however slowly the VM ran. The CSV has one row per video frame: `video_frame`, `sim_time_s`, `wall_s`,
the base pose, and each joint and finger as `<joint>_pos` (actual) and `<joint>_target` (PD target). Run with `CC_ROUNDROBIN=0` so the
insets update at full rate in the video.

To record the physics inputs of a run, for replay later:

```bash
python experiments/combined_controller.py --record-run DIR          # or: beaker_hotplate_episode.py --record
```

**Navigation no-peeking (NAV-13, 2026-12-11).** The simulated base moves along its true heading: the robot sends only a body twist, and the simulator side projects it (`simulated_drive_velocity` in `src/base_control.py`). The route follower (`src/nav_follower.py`) brakes to rest at each stop-and-turn corner of a polyline route before it turns in place. The staging report also gives the true values beside the believed ones (keys ending `_ORACLE_true`, from `src/oracle.py`; logs only, never a decision). No new switch or setting. Checks:
`experiments/nav_follower_corner_test.py` (pure Python, no simulator; exits 0 on pass; in `run_tests.sh`) and
`MUJOCO_GL=egl .venv/bin/python experiments/stance_start_independence_check.py --out <fresh folder>` (a long MuJoCo run, not in `run_tests.sh`: it runs the stance search with the remembered start and with the true start on the moved layout and writes `<out>/compare.json`; it prints IDENTICAL or DIFFERS and exits 1 if they differ). Start it in a detached tmux session, with its log under `data/logs/`, as the project rules say.

**Lost-state moves checked by the neck camera (item 3g; decisions NAV-70 to NAV-76, all PROVISIONAL).** While lost, the creep, the 0.5 m retry drive and the turns are allowed when the lidar and the neck camera's depth show the way clear, upper body included (`src/depth_check.py`, `DepthChecker`; the camera covers the band 0.25 m up to the camera height at pans -90, 0 and 90 deg; the lidar scan plane is at about 0.22 m). Before the robot declares itself confident it confirms with the camera (`DepthChecker.confirm`): the depth the camera should see from the believed pose, drawn from the 23 fixtures of `FixtureMap.exact`, is compared with the measured depth at the aimed pan; a sample counts as agreeing within 0.05 m; samples where the measured depth is nearer than the map by more than 0.10 m are objects in front and are not compared; at least 0.90 of the compared samples must agree. A refusal keeps the robot lost. Study (self-orientation only, the 30 lost starts, with the camera; the study's stand-in renders the depth with MuJoCo, see NAV-74): `MUJOCO_GL=egl .venv/bin/python experiments/self_orientation_check.py --out <fresh folder> --skip-kidnap --skip-timing --skip-blocked` (`--no-camera` runs the lidar-only build for comparison). Calibration of the confirm rule on 12 poses that are not study starts: `MUJOCO_GL=egl .venv/bin/python experiments/camera_confirm_calibration.py --out <fresh folder>`. Both are long MuJoCo runs: start them in a detached tmux session through `experiments/run_capped.sh` with a log under `data/logs/`. Not in the pipeline: no live run supplies a camera yet (NAV-75).

**Camera position check switch (item 3g, NAV-80, David 2026-12-14: on by default).** `LOCALIZER_SPECS["camera_position_check"]` in `src/robot_specs.py` is True: the lost robot confirms its position with the neck camera's depth before it declares itself confident (`src/depth_camera.py`, built in `make_localizer_runtime`, `src/localizer_setup.py`). Set it to False only for comparison runs: then no camera is built and the procedure is the lidar-only one as before. The check reads the depth at the aimed pan on a scratch copy of the simulator state, so the physical neck does not move during it; while the base drives the neck may move only inside the allowed-angle clamp (`src/neck_drive.py`, table `src/neck_allowed_angles.json`, NAV-85); the clamp is built and tested but the neck route from the drive is not wired yet (NAV-86). The live safety filter does not see the neck angles, so the clamp is the only neck guard. Test: `experiments/camera_position_check_wiring_test.py`.

**Route planner: heading-aware (NAV-20 to NAV-23).** NAV_CFG `planner` is `"2d"` by default (David, 2026-12-14: the heading planner becomes the default only when nav_pipeline_follow_test passes 14/14 with it); with `"heading"` the route's A* works over position and one of `heading_count` (16) lattice headings, so the base can turn in place (cost `turn_cost_m_per_rad`, 0.2, PROVISIONAL), starts at its current heading and arrives at the stance heading. `"2d"` is the old planner, kept for comparison. Pure check: `.venv/bin/python experiments/nav_heading_planner_test.py` (exit 0 on pass; in `run_tests.sh`). Planning time on the 30 layouts: `experiments/heading_planner_timing.py` (a MuJoCo load per layout; run it through `experiments/run_capped.sh`). The pipeline runs the planner only with `experiments/pipeline_pick_place_run.py --follow --planner heading|2d`.

**Navigation no-peeking steps 3 to 5 (N2, N7, N3, N8; decisions NAV-14 to NAV-16).** Pure checks (no simulator; exit 0 on pass; all in `run_tests.sh`): `.venv/bin/python experiments/nav_planner_map_test.py` (the planner's obstacles from the lab map and the world model), `.venv/bin/python experiments/nav_n7_forward_gate_test.py` (no forward move before confidence), `.venv/bin/python experiments/tilt_sensor_test.py` (the simulated tilt sensor). MuJoCo runs (not in `run_tests.sh`; start them in a detached tmux session with a log under `data/logs/`):
`MUJOCO_GL=egl .venv/bin/python experiments/nav_planner_map_compare.py` (old and new planner grid, prints the cells that differ; always exits 0) and
`MUJOCO_GL=egl .venv/bin/python experiments/self_orientation_check.py --out <fresh folder>` (the self-orientation study; the build has the creep to clear space on before confidence (NAV-40, `allow_creep_while_lost`) and the retry drive off (NAV-15, `allow_forward_before_confident`). For comparison only: `--strict-n7` turns both off (the N7 strict behaviour); `--allow-forward` turns the retry drive on too (creep on, both-on behaviour). Neither changes the config.) The localizer versions of the key follow tests (in `run_tests.sh`) are `.venv/bin/python experiments/nav_follow_localizer_test.py --only on` and `.venv/bin/python experiments/nav_pipeline_follow_localizer_test.py`; the second one's replay check currently fails (see the localizer section below).

**Snap-back safety.** On resume every subsystem starts from where the operator left it and the policy then moves it toward what it wants: the base controllers
slew from the applied Twist, the arm and gripper targets are rate-limited from the applied targets (`src/rate_limit.py`; `arm_max_speed` 1.0 rad/s,
`gripper_max_speed` 0.05 m/s), the pedestal is put back, and the operator's time does not count toward a phase timeout.
About 150 KB per sim second. The record holds the control inputs of every physics step and the base velocity, plus state hashes.

**Replay and render offline.**

```bash
python experiments/replay_run.py DIR                                          # replay headless; the states must match the live run bit for bit
python experiments/replay_run.py DIR --video viewer --after-handoff 3 --out data/notebook --name staging_run_<date>
```

### Navigation without the true pose (localizer mode)

`NAV_CFG["base_pose_source"]` picks the base pose the staging uses: `"localizer"` (the default: the robot's own estimate; the robot starts by turning in place and hands its estimate over when confident) or `"sim_truth_stand_in"` (the pinned runs, set by a script that says so; no localizer, so the START, RELOCATE and self-orientation phases never run). With `NAV_CFG["follow"]` True in localizer mode the route follower drives on the estimate (decision NAV-15). There is no forward move before confidence: `SELF_ORIENTATION_SPECS["allow_forward_before_confident"]` is False in the build, so a start that needs the creep to clear space or the retry drive stops with "start not clear: N7 forbids the creep" or "full turn failed: N7 forbids the retry drive". Set it to True only to compare with the old behaviour. The drive starts only at rest inside the confidence belt (`LOCALIZER_SPECS` `drive_confident_pos_sd_m` and `drive_confident_heading_sd_rad`, provisional); outside it the stage stops with "not confident at handover". No command starts a localizer run with follow on yet: `experiments/localizer_remembered_staging.py` refuses follow on.

The lean check in localizer mode reads a simulated tilt sensor (`src/tilt_sensor.py`, decision NAV-16): the true lean of the base plus a bias and a seeded random error, one reading per control tick. `robot_specs.TILT_SPECS` holds `sd_deg` 0.1 and `bias_deg` 0.0 (both provisional: MEMS-class noise, bias assumed calibrated). Pinned sim-truth runs keep the world-model tilt. The tests: `experiments/tilt_sensor_test.py` (pure: noise, bias, seeds, the 1.0 deg limit); `experiments/nav_follow_localizer_test.py` and `experiments/nav_pipeline_follow_localizer_test.py` (the key follow tests on the robot's own estimate, no pin; the arrival and handoff errors are reported against 2 cm and 1 deg, not failed; pass criteria provisional). The pinned versions (`nav_follow_sim_test.py`, `nav_pipeline_follow_test.py`) are unchanged.

Known open: `nav_pipeline_follow_localizer_test.py` has 13 checks that pass, but its replay check fails at the settle. In localizer mode the settle's gravity feedforward reads the base pose through the world model, which holds the localizer's belief; `src/replay.py` sets no base pose source, so a replay settles on the true pose. Localizer-mode runs are therefore not replayable as built (decision needed; see docs/reports/20261212_0700_nav_nopeeking_job11_final.md).

## Perception stand-in (object source switch)

The world model's beaker can come from the simulator's truth (the default) or from the perception stand-in chain: a fake detector on the eagle
camera's image, a 3-D locator on the bench top (or hotplate top), and a fusion that keeps an estimate and its uncertainty (design plan section 18).
Only the stand-in's camera module (`src/perception/camera_frames.py`, labelled PERCEPTION STAND-IN) reads the simulator's object state; the rest of the chain
reads the robot's own camera pose and encoders.

- Switch: `PERCEPTION_CFG["source"]` in `src/task_config.py` (`"sim_truth"` by default, or `"perception"`); a script can override it with
  `src/perception_source.py` (`set_setting`, `clear`). The stance search always keeps truth.
- Run one normal pick and place with the stand-in (the beaker's estimate is written to `perception_log.csv` in the run folder, its ORACLE
  truth column is for the chart only):
  `MUJOCO_GL=egl python experiments/pipeline_pick_place_run.py --seed S --out <run folder> --perception`
  Without `--perception` nothing changes (the summary and the log are the same as before).
  `--sighting-log` (with `--perception`; logging only, diagnostic run Dec 21): also writes `sighting_log.jsonl` in the run folder, one JSON object per beaker sighting (phase, believed and true camera, estimate, sd, edges used, predicted hidden edges, true beaker position, the detector's steady-offset draw id, the fused estimate after the update, and the true occlusion of the outline from a separate no-anti-aliasing render) and one event row per grasp, release, drop, push or settle. Without the flag no extra render is made and the run is the same as before (checked: a seed-2 run with and without the flag has identical episode and perception logs). Offline analysis scripts of that diagnostic are not in the repo. Since Dec 22 the event rows also carry `grasp_log` (the grasp offset's parts in the pad frame and the pad length and height used), `release_sd` (the release sd per direction), `frame_R` (the holding hand's pad frame) and the note `camera_disagrees` (a single camera look that disagrees with the hand while the grip is firm; three in a row are a slip, rows M1000 to M1004). The test `experiments/perception_release_slip_test.py` covers the release and slip rules; `PERCEPTION_CFG shifted_box_covariance` (default False) switches the shifted-box covariance on for offline studies (row M997).
- The log also holds the camera pose of each detection frame (design plan 18.10, row M670; logging only): the believed position and forward
  direction (`camera_x_m` ... `camera_fwd_z`, `camera_capture_t_s` = the frame's time), then the TRUE pose in ORACLE columns
  (`oracle_camera_*`) at the end of each row. The columns are blank before the first frame.
- Tests (pure, no scene): `experiments/perception_switch_test.py`, `experiments/perception_no_peek_test.py`, `experiments/perception_camera_log_test.py`; the step-1 tests
  `perception_detector_test.py`, `perception_locator_test.py`, `perception_fusion_test.py`; the known-kinds test `experiments/perception_kinds_test.py`; the two-beakers test `experiments/perception_two_beakers_test.py` (the camera stand-in reports one entry per object, so two beakers in one frame are two detections).
- Known kinds (design plan 18.11; rows M720 to M723; PROVISIONAL): the stand-in reports every object of a known kind in view, not only the beaker
  (`PERCEPTION_CFG["known_kinds"]`: the beaker and the hotplate), with the errors of each kind (`per_kind`). Unknown things are not reported.
  The other kinds are located on the bench top, fused (one fusion per kind; rows M921, M922) and written to `perception_kinds_log.csv` in the run
  folder (with `--perception`). The hotplate entry of the world model stays the truth fixture unless `PERCEPTION_CFG["hotplate_from_perception"]` is
  True (default False; row M923); a confirmed object of a catalogue kind other than the beaker and hotplate becomes its own entry (none exists in the
  scene yet, row M924).
- Pick gap log (row M930; logging only): with the perception switch ON, each pick plan writes one row to `pick_gap_log.csv` in the run folder: the
  world model's estimate of the picked object against the true beaker (ORACLE), the 3-D gap and the per-axis differences (estimate minus truth).
- Open items and the interim choices are in design plan section 18.8 (the locator's box-centre bias for oblique views is the first one to decide).

## Record live, render offline
`replay_run.py` checks the states first (exit status 1 if they do not match), then renders the policy cameras to one MP4 per camera
(`eagle_cam.mp4`, ...) at 30 Hz, 640 x 480. Options: `--video none|preview|training|viewer` (verify only / lossy MP4, the default / lossless
PNG frames / the live viewer's picture as one 1920 x 1080 MP4 plus a PNG at the handoff), `--cameras`, `--hz`, `--size`, `--shadows policy|on|off`,
`--from-tick/--to-tick` for a clip, `--max-ticks`, `--codec` and `--quality` (the OpenCV build has no H.264; MPEG-4 and VP9 work).
Rendering is slow on this VM: about 26 minutes for the 41 s staging clip (34 MB).

## Running the tests

Every test is a script `experiments/<name>_test.py` that exits 0 on pass. A test passes if its exit code is 0.
The list of tests that the full suite runs is `experiments/run_tests.sh` (77 of the 121 `*_test.py` files). The other 44 are not run by
the suite; run them by hand. Known failures and their reasons are in `experiments/known_failing.txt`.

```bash
python experiments/<name>_test.py                                     # one light test
CAP_GB=4 bash experiments/run_capped.sh data/logs/<name>.log python experiments/<name>_test.py   # one heavy test
[SKIP="test_a test_b"] bash experiments/run_tests.sh [TAG]            # the full suite, in a detached tmux session (about 3 hours; overnight)
bash experiments/run_tests.sh quick [TAG]                             # the quick set: 65 tests, about 12.5 minutes (daytime; same as QUICK=1)
```

**Memory budget.** Many tests load the simulator, and the VM has about 9 GB of RAM. `experiments/run_capped.sh <log> <command...>`
runs one such job inside the shared budget. The job's systemd slice `sim.slice` caps all jobs together at 8 GB. A job starts only when
the sum of the running jobs' caps fits the slice and `MemAvailable` covers its cap plus 1 GB. Otherwise it waits (it never swaps).
Set the cap with `CAP_GB` (default 5 GB). The rule of thumb is `CAP_GB` = measured peak resident memory x 1.25 + 0.5 GB (the peak is written
to the log), and keep it at 4 GB or less unless a job needs more. `run_tests.sh` uses 4 GB per job, and 6 GB for `command_bridge_test`.
Any number of MuJoCo jobs may run at once as long as the budget fits (`pgrep -af -i 'mujoco|python.*teleop'` shows what is running).

**The full suite** writes `data/logs/suite_<TAG>_summary.txt` (one line per test: start, exit code, last line of its log, then `ALL_DONE`).

**The quick set** (`bash experiments/run_tests.sh quick [TAG]`, or `QUICK=1`) runs only the 65 names in `experiments/quick_set.txt`, in the same order and with the same caps and summary. The list is the quick column of the 4b audit (`docs/reports/20261214_1545_test_suite_audit.md`); tests added after the audit are not in it. Nothing is retired by it. The default (no quick) still runs everything. A test with no run on record and no row in `experiments/test_medians.csv` gets a 1 h time limit (PROVISIONAL, M792); a test that hangs past KILL is marked `HUNG: reboot needed` in the summary and the run goes on.
Tests in `known_failing.txt` are reported as `KNOWN FAILING` and are not hidden. Add a new test to the list in `run_tests.sh`.

**The lanes runner** (`experiments/run_tests_lanes.sh`, same tests and caps; about 25 % less wall time in the 2026-12-11 run) is on the branch `suite-speedup`
(worktree `../openarm-tracer-sim-speedup`). It is not on `main` yet. It plans from a finished suite run:
`bash experiments/run_tests_lanes.sh <REFTAG> [TAG]`, where `REFTAG` names a finished suite run (its summary is `data/logs/suite_<REFTAG>_summary.txt`).

**Known failures.** The list is `experiments/known_failing.txt` (empty since 2026-12-22). `reach_map_restamp` was on it (decision M539, David, 2026-12-11) and came off when the reach maps were rebuilt on 2026-12-22 (24 maps current).

## Claude Code settings

The project's `.claude/settings.local.json` (git-ignored) is used for unattended runs. It denies `git push` in all forms, `rm -rf`, `sudo`,
`git reset --hard`, `git clone`, package installers (pip, uv, conda, npm, npx, yarn, pnpm, cargo, apt, apt-get), `curl` and `wget`.
It allows Bash, Read, Edit, Write, Glob, Grep, NotebookEdit, Agent, Monitor and CodeGraph.
Pushes and installs therefore need a person at the keyboard.

## Documentation

- `docs/design_plan.md`: the roadmap, the status of every item, and the working rules (section 0).
- `docs/mpvi_decisions.md`: one row per decision (M001 ..., NAV-, SF-). `docs/mpvi_paper_excerpts.md`: the paper facts we cite.
- `docs/TODO.md`: open questions for the team. `docs/robot_reference.md`: reference values that no code reads.
- `docs/session_log.md`: decisions and problems by session (how the environment was built).
- `docs/repo_map.md`: what each folder and file is. `docs/experiments_index.md`: the experiments that are still used, by topic.
- `docs/retired_scripts.md` and `legacy/README.md`: scripts and modules that were removed or kept only for old experiments.
- `docs/reports/`: dated reports. The file name is `<date>_<time>_<topic>.md`.
- `CLAUDE.md`: the working rules for Claude Code sessions (crash recovery, git, memory).
