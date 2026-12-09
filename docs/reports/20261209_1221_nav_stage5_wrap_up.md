Written for: David (navigation stage 5 wrap-up, NAV-9). Branch navigation-localizer. Not pushed.

# Navigation stage 5 wrap-up (NAV-9), 2026-12-09

## 1. Summary

- Whole-map search is the only global start. The forgiving fix and its setting are deleted.
- Test starts follow the parking rule. A start is drawn only if the creep forward reaches clear space to turn (raw scan only). 30 new seeded starts (seed 20261209): 20 realistic, 5 none, 5 harsh. The start mask is unchanged.
- Result: realistic 19 of 20 (95.0 percent, meets the line), none 5 of 5, harsh 4 of 5 (80 percent, below the line). Total 28 of 30 = 93.3 percent, which is BELOW the 95 percent line (29 of 30 needed). False confidence: 0 of 30.
- Error at confidence and error after the turn are the same in every handed-over run (see section 3.3): median 0.38 cm, worst 2.03 cm; worst heading error 0.389 degrees.
- Full turn: confidence during a turn would wait for 360 degrees. In the study, every handover came after the first full turn, during the face turn toward the open direction (section 3.3). So the in-turn path is implemented but not exercised by this study.
- Estimate kept current (reported pose every tick, plus one forced update at stop): realistic staging parking error along -2.24 cm before, +0.25 cm after (same seeds). Within the 2 cm line after; it was outside before. None 0.20 to 0.26 cm, harsh 0.36 to 0.36 cm.
- VM environment: no MuJoCo, numpy, glfw, or graphics library changed. The venv gained cadquery_ocp, cadquery_ocp_proxy, trimesh, vtk and a pip reinstall on 2026-12-08 18:01 to 18:02, and nothing in the manual scenario imports them. The cause of the manual baseline mismatch is NOT confirmed (section 5).
- Blocked-to-the-left: the cap is removed. The run ends with a verdict: the robot creeps 0.35 m, then refuses with "no clear space to turn". It never turns.

## 2. Code and config changes (commits, branch navigation-localizer)

- b246bbd: NAV-9 source. src/robot_specs.py (global_start_fix removed; LOCALIZER_SPECS base_stop_linear_m_s 0.002, base_stop_angular_rad_s 0.002 (PROPOSAL), base_stop_dwell_s 0.5); src/localizer.py (reported_pose, stop state, forced update at stop); src/localizer_log.py (logged estimate is the reported pose); src/self_orientation.py (whole-map only; confidence in a turn waits for the turn to finish; handover fields handover_estimate, handover_turn_rad; module docstring); experiments/four_doors_guard_test.py (21 labels re-keyed, +3 lines, no label changed).
- 513a816: experiments/self_orientation_check.py (rewritten for the study: parking-rule starts, errors at confidence and handover, no fix comparison, blocked run without the turn cap), experiments/localizer_path_picture.py (titles wrapped onto two lines).
- f7b8729: docs/mpvi_decisions.md (NAV-9 row; NAV-8 updated-by note), docs/design_plan.md (13.1 stage 5 wrap-up entry).
- ba3b238: src/localizer_log.py (filter_seed argument, default unchanged), experiments/localizer_staging_run.py (--lidar-seed, --odometry-seed, --filter-seed, for replays; default unchanged).
- Not committed yet: docs/progress.md, docs/reports/20261209_localizer_path_realistic.png (re-rendered; layout only, same overnight data), this report (committed with the progress entry).
- Removed: git worktree /home/vboxuser/scratch/ovn_base_4d80d52 (git worktree remove --force; the navigation venv symlink was not touched).
- Git-ignored data kept: data/reach_map, data/cc_baseline, data/demo_record/rerun_staging_20261113_000814, data/demo_record/rerun_moved_20261113_001429.

## 3. Self-orientation study (30 starts, seed 20261209)

Run: data/logs/nav9/self_orientation_check_2.log (exit 0; the first run at a 5 GB cap was stopped at start 8 to free memory for another job and is kept as self_orientation_check_1_aborted_cap5.log). JSON: data/nav9_so_check/self_orientation_check.json. Cap 3 GB. The parking rule refused 2 draws.

### 3.1 Totals against the pass lines

| group | runs | successes | share | 95 percent line | false confidence |
|---|---|---|---|---|---|
| realistic | 20 | 19 | 95.0 percent | met | 0 |
| none | 5 | 5 | 100.0 percent | met | 0 |
| harsh | 5 | 4 | 80.0 percent | NOT met | 0 |
| total | 30 | 28 | 93.3 percent | NOT met (needs 29 of 30) | 0 |

Success = handed over, within 10 cm and 5 degrees of the truth, within 3 tries. The two failures (realistic 14 and harsh 25) gave up after 3 tries with a wrong estimate at the stop (15.9 cm and 16.1 cm); they were not wrong confidence.

### 3.2 Per start

| # | seed (odometry/lidar/filter) | level | start x, y (m), heading (deg) | outcome | tries | time to confidence (s) | time at handover (s) | creep (m) | error at confidence (cm, deg) | error at handover, after the turn (cm, deg) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 7000/8000/9000 | realistic | 2.08, 3.30, -91.8 | handed over, right | 1 | 35.3 | 35.3 | 0.00 | 0.33, 0.179 | 0.33, 0.179 |
| 1 | 7001/8001/9001 | realistic | 4.80, 4.28, 125.5 | handed over, right | 1 | 31.5 | 31.5 | 0.00 | 0.24, 0.061 | 0.24, 0.061 |
| 2 | 7002/8002/9002 | realistic | 0.94, 3.51, -153.0 | handed over, right | 1 | 35.6 | 35.6 | 0.00 | 0.22, 0.028 | 0.22, 0.028 |
| 3 | 7003/8003/9003 | realistic | -1.76, 2.93, 2.7 | handed over, right | 1 | 34.9 | 34.9 | 0.00 | 0.50, 0.025 | 0.50, 0.025 |
| 4 | 7004/8004/9004 | realistic | 2.12, -5.36, 85.1 | handed over, right | 1 | 31.0 | 31.0 | 0.00 | 0.32, 0.270 | 0.32, 0.270 |
| 5 | 7005/8005/9005 | realistic | -5.25, 5.24, 98.8 | handed over, right | 2 | 61.3 | 61.3 | 0.00 | 0.48, 0.356 | 0.48, 0.356 |
| 6 | 7006/8006/9006 | realistic | 5.00, -5.10, -123.3 | handed over, right | 1 | 31.5 | 31.5 | 0.00 | 0.18, 0.098 | 0.18, 0.098 |
| 7 | 7007/8007/9007 | realistic | 2.69, 1.52, -98.5 | handed over, right | 1 | 35.5 | 35.5 | 0.00 | 0.04, 0.063 | 0.04, 0.063 |
| 8 | 7008/8008/9008 | realistic | 4.02, 3.89, -83.3 | handed over, right | 1 | 28.3 | 28.3 | 0.00 | 0.38, 0.297 | 0.38, 0.297 |
| 9 | 7009/8009/9009 | realistic | -1.49, 4.58, 32.6 | handed over, right | 1 | 34.6 | 34.6 | 0.00 | 0.35, 0.162 | 0.35, 0.162 |
| 10 | 7010/8010/9010 | realistic | -1.20, 3.92, 76.8 | handed over, right | 1 | 35.0 | 35.0 | 0.00 | 0.54, 0.069 | 0.54, 0.069 |
| 11 | 7011/8011/9011 | realistic | -0.71, -1.01, -18.7 | handed over, right | 1 | 35.3 | 35.3 | 0.00 | 0.69, 0.177 | 0.69, 0.177 |
| 12 | 7012/8012/9012 | realistic | 0.69, 0.52, 145.0 | handed over, right | 1 | 35.4 | 35.4 | 0.00 | 1.27, 0.177 | 1.27, 0.177 |
| 13 | 7013/8013/9013 | realistic | -3.74, -3.18, -127.5 | handed over, right | 1 | 35.0 | 35.0 | 0.00 | 0.14, 0.389 | 0.14, 0.389 |
| 14 | 7014/8014/9014 | realistic | 4.78, 3.83, 17.8 | could not find position (gave up) | 3 | - | - | 0.00 | - | 15.94, 1.793 (estimate at stop) |
| 15 | 7015/8015/9015 | realistic | -1.61, 5.08, -11.6 | handed over, right | 1 | 27.7 | 27.7 | 0.00 | 0.79, 0.123 | 0.79, 0.123 |
| 16 | 7016/8016/9016 | realistic | 4.41, 0.81, 51.8 | handed over, right | 1 | 35.8 | 35.8 | 0.00 | 0.24, 0.105 | 0.24, 0.105 |
| 17 | 7017/8017/9017 | realistic | -3.85, 4.82, -23.4 | handed over, right | 1 | 26.0 | 26.0 | 0.00 | 1.16, 0.045 | 1.16, 0.045 |
| 18 | 7018/8018/9018 | realistic | -0.04, 4.56, 115.6 | handed over, right | 1 | 33.7 | 33.7 | 0.00 | 0.98, 0.056 | 0.98, 0.056 |
| 19 | 7019/8019/9019 | realistic | 3.98, 4.59, -169.3 | handed over, right | 1 | 27.8 | 27.8 | 0.00 | 1.41, 0.014 | 1.41, 0.014 |
| 20 | 7020/8020/9020 | none | -0.36, 2.43, 7.4 | handed over, right | 1 | 35.4 | 35.4 | 0.00 | 0.40, 0.023 | 0.40, 0.023 |
| 21 | 7021/8021/9021 | none | 1.30, -4.96, -167.8 | handed over, right | 1 | 36.1 | 36.1 | 0.00 | 0.36, 0.058 | 0.36, 0.058 |
| 22 | 7022/8022/9022 | none | 1.47, 3.53, 112.5 | handed over, right | 1 | 35.8 | 35.8 | 0.00 | 0.18, 0.046 | 0.18, 0.046 |
| 23 | 7023/8023/9023 | none | -0.33, 3.14, -130.3 | handed over, right | 1 | 35.8 | 35.8 | 0.00 | 0.38, 0.003 | 0.38, 0.003 |
| 24 | 7024/8024/9024 | none | -5.43, -4.02, 50.5 | handed over, right | 1 | 26.1 | 26.1 | 0.03 | 0.19, 0.069 | 0.19, 0.069 |
| 25 | 7025/8025/9025 | harsh | 0.87, -4.97, 171.0 | could not find position (gave up) | 3 | - | - | 0.00 | - | 16.11, 0.858 (estimate at stop) |
| 26 | 7026/8026/9026 | harsh | -1.10, -1.44, -132.6 | handed over, right | 1 | 34.1 | 34.1 | 0.00 | 0.21, 0.102 | 0.21, 0.102 |
| 27 | 7027/8027/9027 | harsh | -2.04, 4.36, 127.3 | handed over, right | 1 | 34.0 | 34.0 | 0.00 | 2.03, 0.075 | 2.03, 0.075 |
| 28 | 7028/8028/9028 | harsh | 4.36, 5.05, 121.0 | handed over, right | 1 | 32.1 | 32.1 | 0.00 | 1.83, 0.124 | 1.83, 0.124 |
| 29 | 7029/8029/9029 | harsh | -4.69, -3.79, 62.5 | handed over, right | 1 | 25.5 | 25.5 | 0.00 | 1.26, 0.246 | 1.26, 0.246 |

Columns: "error at confidence" is the reported pose at the moment confidence was declared. "error at handover, after the turn" is the pose handed over. For the 28 successes they are identical (section 3.3). For the 2 failures the last column is the estimate at the stop.

### 3.3 Confidence and the end of the turn

- Median time to confidence: 34.75 s. Time to handover is the same in every run.
- Error at confidence (median 0.38 cm, worst 2.03 cm) equals error at the handover (median 0.38 cm, worst 2.03 cm), for every handed-over run.
- Why: the first full turn (about 360 degrees) finished without confidence in every run. The procedure then turned toward the open direction (the face turn). Confidence came during that face turn, and the handover came there. The turn angle at handover is 368 to 517 degrees, the face turn adding up to about 160 degrees.
- What this means: the full-turn rule as built (wait for 360 degrees after confidence inside a turn) is not exercised. Whether the face turn should also be completed before the handover is a question for David (section 6).

### 3.4 Kidnap, blocked turn, timing

- Kidnap (start 0; a 1 m teleport of 1 m sideways and 45 degrees; the odometry does not see it): lost-again fires 1.0 s after the teleport (10 scans); self-orientation starts again and recovers at 0.64 cm and 0.02 degrees, 1 try.
- Blocked ahead (box 0.40 m straight ahead): refused at once, no creep, no turn.
- Blocked to the left (box 0.40 m to the left): the robot creeps 0.345 m, then stops with "no clear space to turn" after 2.3 s and 116 ticks, with 0 turn commands. VERDICT: refused, the box blocks the forward strip; the turn cap is no longer needed and the run ends by the procedure.
- Timing (realistic start 1): 5000 guesses: lost update mean 36 ms (worst 64 ms), located mean 70 ms (worst 499 ms). 500 guesses: lost 8.6 ms (worst 44 ms), located 7.6 ms (worst 65 ms). Both confident.

## 4. Staging drives: parking error before and after (item 4)

The before numbers are the overnight runs on 87b2e9f (data/logs/overnight_20261209/staging_<level>). The after numbers are replays of the same seeds (--lidar-seed, --odometry-seed, --filter-seed; ba3b238) on the current code. The odometry-only errors match in each pair, which confirms the replay reproduces the same noise.

| level | seeds (lidar / odometry / filter) | along (cm) before to after | across (cm) before to after | heading (deg) before to after | position (cm) before to after |
|---|---|---|---|---|---|
| realistic | 3479227947 / 3246851051 / 1997262470 | -2.24 to +0.25 | +0.03 to +0.07 | -0.038 to -0.079 | 2.24 to 0.26 |
| none | 1869168657 / 3100853438 / 1423842092 | +0.09 to +0.19 | -0.18 to -0.18 | +0.028 to +0.028 | 0.20 to 0.26 |
| harsh | 1758123430 / 3253375410 / 2732293652 | -0.04 to +0.07 | +0.35 to +0.35 | +0.048 to +0.049 | 0.36 to 0.36 |

The odometry-only parking error for realistic is 30.1 cm (across -30.1, heading -7.55 degrees), the same in both runs.

Unmatched fresh-seed runs (the first "after" set, drawn with new seeds): realistic 1.33 cm, none 0.15 cm, harsh 1.44 cm. They are not a before-and-after comparison (different noise), and they are kept at data/logs/nav9/staging_<level>_after.

Pictures: docs/reports/20261209_localizer_path_realistic.png re-rendered without the title overlap, from the overnight realistic run (before). A picture of the after run is not rendered.

## 6. Regression results and records

- localizer_test: 10 of 10 pass, exit 0 (data/logs/nav9/localizer_test_1.log). A1 standing still: 0 updates, position error 0.28 cm, heading 0.015 degrees. A2 pull-in: last-update error 0.62 cm, 0.04 degrees. A3 replay identical.
- self_orientation_test: 18 PASS, exit 0 (data/logs/nav9/self_orientation_test_1.log).
- localization_map_test: 11 PASS, exit 0 (data/logs/nav9/localization_map_test_1.log).
- four_doors_guard_test: PASS, exit 0 (21 labels re-keyed for self_orientation.py).
- The seed-flag commit (ba3b238) is covered by the three replay runs (exit 0) and by its default path being unchanged; no separate test was added.
- Decision rows: NAV-9 added; NAV-8 updated-by note added.
- Design plan: 13.1 stage 5 wrap-up entry added (f7b8729).
- Run caps: command_bridge_test at 6 GB (decided 2026-12-02; NAV-9 records it). The suite can run each test through run_capped (per-test jobs, as on 2026-12-09).
- Memory: sim jobs use half the budget (CAP_GB=4 of 8 GB) by default, 3 GB when another job waits (David's instruction, 2026-12-09; saved as a memory note).

## 5. VM environment check (read-only; nothing installed, upgraded or regenerated)

Scope: the venv `/home/vboxuser/projects/openarm-tracer-sim/.venv` (the navigation worktree's `.venv` is a symlink to it), system packages changed after 2026-11-26, and the git-ignored and submodule inputs of the manual scenario (`experiments/combined_controller.py`, run headless with the `manual` case of `cc_bench_scenarios.sh`). The baseline is `experiments/baselines/manual_reference_20261126_4d80d52.csv` (SHA-256 038ef494..., made 2026-11-26 from 4d80d52).

### 5.1 Python packages in the venv with dist-info changed after 2026-11-26

| Package | Old version | Current version | Install folder date | Note |
|---|---|---|---|---|
| cadquery_ocp | not installed before (new) | 8.0.1.1.0 | 2026-12-08 18:02 | also the OCP/ and cadquery_ocp.libs/ folders |
| cadquery_ocp_proxy | not installed before (new) | 8.0.1.1.0 | 2026-12-08 18:02 | |
| trimesh | not installed before (new) | 5.2.2 | 2026-12-08 18:02 | |
| vtk | not installed before (new) | 9.6.2 | 2026-12-08 18:02 | vtkmodules/ and vtk.py also dated 2026-12-08 |
| pip | not recorded (replaced) | 25.0.1 | 2026-12-08 18:01 | no pip log kept; import_cache venv also has pip 25.0.1 |

"Old version not installed" means no dist-info existed before 2026-12-08 (the folders are new, not upgraded). No record of the pip version before 18:01 exists in run records, meta.json, INDEX.csv or the pip cache (the pip cache log directory is empty).

Packages that the manual scenario uses (mujoco 3.13.0, numpy 2.2.6, glfw 2.10.2, numba 0.68.1, mink 1.3.0, qpsolvers 4.13.0, daqp 0.10.3, pyopengl 3.1.10): dist-info dates are all before 2026-11-26. Only bytecode caches inside numpy/ changed after that date (`numpy/ma/__pycache__/mrecords.cpython-312.pyc`, `numpy/lib/__pycache__/recfunctions.cpython-312.pyc`), which Python rewrites on import. No file in mujoco/, mujoco.libs/, numpy.libs/, glfw/ changed.

Code check: no module under src/, experiments/, tools/ or scripts/ imports trimesh, vtk, cadquery or OCP.

The interpreter is unchanged: `.venv/bin/python` resolves to `~/.local/share/uv/python/cpython-3.12.14-linux-x86_64-gnu/bin/python3.12` (dated 2026-09-23).

### 5.2 System libraries

- `/var/log/apt/history.log` and `/var/log/dpkg.log`: 69 distinct packages were upgraded or installed after 2026-11-26 (unattended-upgrade on 2026-12-01, 12-03, 12-04, 12-08). Among them: git, openssl, samba, perl, gdm3, freerdp, rsync, zip, libexpat, libzstd, libicu, and similar.
- Not among them: mesa, libGL, libEGL, libglvnd, libgbm, libdrm, libc6, libm, libstdc++, libgcc, libgomp, BLAS/LAPACK, libffi, libz. Those are the libraries a MuJoCo render or physics path could load from the system.

### 5.3 Inputs of the manual scenario

- `models/robot/combined_robot.xml` and `models/scenes/*.xml`: tracked, byte-identical to the 4d80d52 version in the primary checkout (checked by `git show 4d80d52:... | cmp`).
- Mesh files come from the submodule `deps/OpenArm-Combined`: pinned to f47d48f at both 4d80d52 and HEAD, checked out at that commit, with no modified, untracked or ignored files (`git status --ignored` is empty). The mesh checksums match the primary checkout (base_link.STL 3a243754...). The 67 files dated 2026-12-08 in the navigation worktree have the checkout time as mtime; the contents match.
- `assets/`: the navigation worktree has only an untracked `assets/private` symlink into the primary checkout (created 2026-12-08 18:33). It is the face image folder (`robot_specs` image_dir). 4d80d52 had no `assets/` folder. The face is rendering only; the manual run is headless. The primary checkout's `assets/neck/` (created 2026-12-08 17:57 to 18:15, neck work) is not referenced by the manual scene.
- `data/`: the primary checkout's files dated after 2026-11-26 are run outputs (safety_filter plugin runs, camera_head, bench_region_cache, stance reports, localization_map.npz rebuilt 2026-11-29). The scenario does not read them (its imports are the simulator, control loop, teleop/keyboard sources, policy source, logger). `data/cc_baseline/` in the navigation worktree was copied from main at 06:57 on 2026-12-09 (copy time, not a content change).

### 5.4 The manual reproduction

- Rerun of 4d80d52 (`data/logs/overnight_20261209/manual_base_4d80d52.csv`) and the navigation candidate (`manual_candidate.csv`) are byte-identical to each other.
- Both differ from the Nov 26 baseline (first difference at byte 15545, line 56; largest joint difference left_joint3 55.8 deg at 9.8 s, right_joint1 31.5 deg at 9.8 s).
- The branch's code changes since 4d80d52 therefore do not cause the difference (the same output at 4d80d52 and at the branch).
- The primary checkout's `data/cc_baseline/manual_headless_cams.csv` (02:51 on 2026-12-08, before the venv installs) also differs from the baseline, but it is not the same case and settings (name and headless camera option), so it cannot place the change in time.

### 5.5 Most likely cause

Not settled by read-only evidence. Everything the scenario reads is unchanged. Among the things that did change, the only change in the venv is the addition of cadquery_ocp, cadquery_ocp_proxy, trimesh, vtk and a pip reinstall, all on 2026-12-08 at 18:01–18:02. Nothing in the scenario's import path loads them, and no mujoco or numpy file changed. The most likely cause by elimination is therefore that venv change on 2026-12-08, but no mechanism has been found. A test that would settle it, needing David's go-ahead because it changes an environment: rerun `manual` in a copy of the venv with those five packages removed (or in a fresh venv built from requirements.txt) and compare with the baseline.

Also not checked: whether anything in the Nov 26 environment differed in the native libraries the wheels bundle (for example mujoco.libs). Those files are dated before 2026-11-26, so they did not change in place.


## Not done / needs David

- The base stop speeds (0.002 m/s and 0.002 rad/s, base_stop_*) are PROPOSALS: no measured base stop threshold existed in config. Dwell 0.5 s is David's.
- Total 28 of 30 is below the 95 percent line; harsh 4 of 5. Decide whether this blocks handover to the next stage or is accepted.
- Face turn: every handover came during the face turn after the first full turn. Should the face turn also be completed before handover, or is handing over during it fine? The in-turn path (confidence before 360 degrees) is not exercised by this study.
- The manual baseline mismatch (section 5) is unconfirmed. A check needs David's go-ahead: rerun the manual case in a venv without cadquery_ocp, cadquery_ocp_proxy, trimesh, vtk, or a fresh venv from requirements.txt.
- Push: not done (per David). origin/navigation-localizer is behind this branch.
- Untracked files: the navigation worktree has an untracked .venv symlink and assets/private symlink; not committed.
