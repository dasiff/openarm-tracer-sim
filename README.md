# OpenArm Tracer simulation (materials lab)

A MuJoCo simulation of the Agilex Tracer mobile base with two OpenArm arms, for materials-lab tasks.
The first task is to move a beaker onto a hotplate.

Demo (click the image to watch the robot in the simulation). Staging is scripted and manipulation is scripted for now:

[![Watch the robot simulation demo](https://img.youtube.com/vi/y51XVGbWWc8/hqdefault.jpg)](https://youtu.be/y51XVGbWWc8)

Everything here is simulated. Every hardware value (camera poses, gripper specs, pedestal, base heights) is a placeholder
until the hardware team confirms it. Open questions are in `docs/TODO.md`.

## How the robot works

### Main modules

- **World model** (`src/world_model.py`). The one place where the planner, the checks and the controller read objects and the base pose.
  Each entry has a position, properties (for example "held_by") and a source. Fixtures come from the lab map.
  Code reads the robot's state only through four doors: sensors, world model, oracle (checks and logs only) and map (design plan section 0).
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

About 150 KB per sim second. The record holds the control inputs of every physics step and the base velocity, plus state hashes.

**Replay and render offline.**

```bash
python experiments/replay_run.py DIR                                          # replay headless; the states must match the live run bit for bit
python experiments/replay_run.py DIR --video viewer --after-handoff 3 --out data/notebook --name staging_run_<date>
```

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
[SKIP="test_a test_b"] bash experiments/run_tests.sh [TAG]            # the full suite, in a detached tmux session (about an hour)
```

**Memory budget.** Many tests load the simulator, and the VM has about 9 GB of RAM. `experiments/run_capped.sh <log> <command...>`
runs one such job inside the shared budget. The job's systemd slice `sim.slice` caps all jobs together at 8 GB. A job starts only when
the sum of the running jobs' caps fits the slice and `MemAvailable` covers its cap plus 1 GB. Otherwise it waits (it never swaps).
Set the cap with `CAP_GB` (default 5 GB). The rule of thumb is `CAP_GB` = measured peak resident memory x 1.25 + 0.5 GB (the peak is written
to the log), and keep it at 4 GB or less unless a job needs more. `run_tests.sh` uses 4 GB per job, and 6 GB for `command_bridge_test`.
Any number of MuJoCo jobs may run at once as long as the budget fits (`pgrep -af -i 'mujoco|python.*teleop'` shows what is running).

**The full suite** writes `data/logs/suite_<TAG>_summary.txt` (one line per test: start, exit code, last line of its log, then `ALL_DONE`).
Tests in `known_failing.txt` are reported as `KNOWN FAILING` and are not hidden. Add a new test to the list in `run_tests.sh`.

**The lanes runner** (`experiments/run_tests_lanes.sh`, same tests and caps; about 25 % less wall time in the 2026-12-11 run) is on the branch `suite-speedup`
(worktree `../openarm-tracer-sim-speedup`). It is not on `main` yet. It plans from a finished suite run:
`bash experiments/run_tests_lanes.sh <REFTAG> [TAG]`, where `REFTAG` names a finished suite run (its summary is `data/logs/suite_<REFTAG>_summary.txt`).

**Known failures.** `reach_map_restamp` is listed as a known failure. It checks the reach map that the older code built, which is kept in `data/reach_map`
for the current stance search. The map will be replaced when the new stance optimizer is wired in (decision M539, David, 2026-12-11).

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
