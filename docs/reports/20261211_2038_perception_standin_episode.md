# Perception stand-in: ON episode, seed 1 (Job 13)

Date: 2026-12-11 20:38 UTC. Worktree `/home/vboxuser/projects/openarm-tracer-sim-perception` (branch perception-standin, HEAD e9493bc).
Scope: analysis of existing logs and CSVs, plus matplotlib (Agg) for the chart. No simulation was run and no MuJoCo scene was loaded.
Nothing was committed (David's request).

## 1. What was built

- Design plan section 18 (decision rows M472 to M485; build notes in 18.8). Rows M549 (values) and M550 (switch and wiring) are both PROVISIONAL.
- Step 1, commit a6a7dc9: `PERCEPTION_CFG`, the fake detector, the 3D locator (ray through the box centre to the bench plane), fusion, pure tests.
- Step 2, commit e9493bc: the switch in `make_sim_world_model` (default `sim_truth`), the camera frame capture, `PerceptionSource` (`src/perception/source.py`), the passive log (`src/perception/log.py`), and `--perception` in `experiments/pipeline_pick_place_run.py`.
- Doc issue: design plan 18.8 still says step 2 is "NOT committed". Commit e9493bc contains it. The status line needs fixing in a later commit.

## 2. Switch OFF is byte-identical to main

The OFF run (`data/logs/job13_out/off_seed1`, SUCCESS) was compared with the main reference run `…/openarm-tracer-sim-nav-nopeeking/data/logs/job2_out/pipeline_main_seed1/`. The queue script that made the reference (`shabbat_job2_queue.sh`) runs `cd $MAIN` (the main checkout), so this is the main-code run.

| File | Result |
|---|---|
| `episode_log.csv` | identical (`cmp`; sha256 starts 2c23f7f6) |
| `summary.json` | identical (sha256 starts 77bd4dd9) |
| `episode_summary.json` | identical except `wall_seconds` (579.7 vs 643.3 s, wall-clock time) |

The OFF and ON runs also match row for row up to t = 55.6 s (first difference at 55.7 s, the first pick command). So navigation and the handoff do not depend on the switch.

## 3. Unit tests (pure, no scene)

Run in this session. Log: `data/logs/job13/unit_tests_20261211.log`. Each test was checked for MuJoCo scene loads first (none; the switch test uses a stub model and fake data).

| Test | Checks ok | Fails | Exit |
|---|---|---|---|
| perception_detector_test | 31 | 0 | 0 |
| perception_locator_test | 17 | 0 | 0 |
| perception_fusion_test | 28 | 0 | 0 |
| perception_switch_test | 40 | 0 | 0 |
| perception_no_peek_test | 12 | 0 | 0 |
| four_doors_guard_test | PASS | 0 | 0 |

## 4. ON episode result

- Outcome TIMEOUT, process exit 1. The pick fails at 82.57 s: "OPEN: the gripper did not stop within 4.0 s" (`data/logs/job13/on_seed1.log` lines 307-308). The place fails the same way at 93.19 s (line 345).
- Chart: `docs/reports/figures/20261211_perception_on_seed1.png` (top: error vs truth with reported 1-sigma and 3-sigma bands, status spans, phase lines; bottom: detections per log row and cumulative sightings).

Key numbers. All perception numbers come from `data/logs/job13_out/on_seed1/perception_log.csv`, which is the safety filter's world (see 5.1, item 10), not the pick's world.

| Item | Value |
|---|---|
| First detection | 55.8 s, 0.17 s after the handoff (55.63 s). No detection in the 52 frames before (CSV lines 2-273) |
| Robot phase at first detection | 2/3 PICK: OVER (the first pick move has started). Base at (1.131, 1.039), yaw -133.5 deg (the chosen stance, from the episode log) |
| First confirmed | 56.2 s (3 sightings; CSV line 276) |
| Error at confirmation | 1.86 cm horizontal |
| Sigma at confirmation | 1.31 cm |
| Error and sigma at pick start (55.63 s) | No estimate in this world (status absent). The pick's own estimate is not logged |
| Error 55.8 to 64.9 s | steady at 1.86 cm (one estimate, not updated) until the beaker starts to move |
| Peak error | 5.24 cm at 68.6 s: the estimate still at the old spot while the hand had pushed the beaker about 5 cm |
| Estimate jump | 68.8 s: 6.6 cm, to (0.9223, 0.6319), when the sighting moved (CSV line 339) |
| Error after the jump | median 2.11 cm (2.1 to 2.4 cm to the end) |
| Sightings | 188 detections, 183 fused sightings, 240 frames captured |
| Bias direction | 1.75 cm farther from the robot than the truth, along the base-to-beaker line (base xy used as camera position, approximate). 0.6 mm across |
| Reported sigma coverage | error above the reported 1-sigma on 774 of 900 estimate rows (86%); above 3-sigma on 7 rows |

Observations: the reported sigma (1.3 to 1.6 cm) is smaller than the actual error (1.9 to 2.4 cm). The bias is not in the sigma.

## 5. Diagnosis

### 5.1 Proven (log and code evidence)

1. **ON and OFF diverge at the first pick command.** Rows are identical to 55.6 s. At 55.7 s the first pick command differs. The difference grows: 0.0017 rad at 56.0 s, 0.44 rad at 60 s (`episode_log.csv`). OFF plans the pick from truth; ON plans from the perceived beaker.
2. **The left finger hit the beaker during IN.** `episode_summary.json`, `contacts_by_phase`: "2/3 PICK: IN" has left finger contacts with `task_beaker_wall_0` (64.88 to 78.56 s) and `task_beaker_wall_1` (64.77 to 78.56 s). OFF has no contacts during IN. The right finger never touched anything (max force 0.02 N).
3. **The beaker was pushed 7.7 cm.** Truth (`episode_log.csv`): from (1.000, 0.660) to (0.926, 0.640) by 74 s. First movement above 1 mm at 64.9 s; above 5 cm at 67.3 s.
4. **The IN move stalled.** Line 294: "pick: IN: not reached after 14.9 s: 9.5 mm and 2.5 deg". The manipulation's own command (the raw command in the safety recording `data/safety_filter/plugin_runs/run_20261211_195714.npz`, before the filter) stops changing at (-0.4470, +0.6216) rad on joints 1 and 4 from 67 s until the recovery. The measured joints follow it (within 0.011 rad). So the IK output was stationary while the hand was blocked. The filter changed the sent command during 65 to 70 s (up to 0.19 rad); from 71 s sent equals raw.
5. **The open failed because the finger was pinned.** Line 296: OPEN at 78.57 s. The left finger stays at travel 0.0375 to 0.0376 m for the full 4 s (open is 0.0439 m), with 1.9 to 2.5 N force and wall contact from 78.57 to 82.57 s. The open test needs travel at least 0.041 m (3 mm margin) and speed below 0.002 m/s for 0.3 s (`src/task_config.py` lines 454, 481); timeout 4.0 s (line 479). It gives up at 82.57 s (line 307).
6. **The gripper itself works.** In OFF, at the place, the same finger at 0.0375 m opened to 0.0439 m within about 1 s (82.5 s to 84.5 s), with nothing pinning it.
7. **Not the holding or release logic.** No grasp happened (no CLOSE). The filter's `held_events` are empty in ON and show an attach in OFF. The open catch did not act (`holds` is empty in `episode_summary.json`).
8. **Not the stance.** The stance is chosen from truth, and the handoff base error was 5.5 mm (`navigation.base_pose_error_at_handoff`). Both runs have the same base pose.
9. **Safety-filter holds are not the cause.** The only HOLD ticks are 8 at 83.29 to 83.33 s (5 BRANCH_GUARD, 3 SHAPE_RECHECK), after the pick had failed, during the place approach. The filter did push the commands during 60 to 72 s, because its own beaker (world B) was the worst pair (142 and 471 ticks).
10. **Wiring: the logged estimate is not the one the pick used.** One run builds two perception sources:
    - World A (pipeline): `make_policy` at `src/episode_runner.py:179`. Navigation, manipulation and the grounder read it.
    - World B (safety filter): `make_sim_plugin` at `src/control_loop.py:697-698`, which calls `make_sim_world_model` at `src/safety_filter_plugin.py:321`. This runs later, inside the loop.
    - `register()` keeps only the last source. The passive log reads `active()` on every row (`src/perception/log.py`), so `perception_log.csv` shows B.
    - Evidence: (a) the pick was grounded and planned at 55.63 s (lines 230 and 234), which needs a confirmed beaker in world A; B confirmed its beaker only at 56.2 s, so A had its own confirmed beaker before the pick started. (b) The frame counter of B stays flat from about 20 s to 50 s and after 100 s, so B is refreshed only by the filter. (c) B's beaker appears as a worst pair only from 60 s.
    - Also from code reading (not tested by this run): the held state is set only on world A (`src/mpvi_modules.py:654`). Nothing sets it on B, so in a run with a grasp the filter's beaker would not follow the hand.

### 5.2 Inferred (not proven)

- **The pick's beaker estimate was about 2 cm off** (in world A; not logged). The IN waypoint is built once, at segment start, from the beaker pose at that moment (`plan_pick`, `src/mpvi_modules.py` lines 285 to 300), and is never refreshed. So the hand went to A's estimate at 55.63 s. Its size is inferred from B's steady bias (1.9 cm) and the same locator and viewpoint.
- **A 2 cm offset is about the clearance.** The safety filter's width check (OFF log line 82) gives pads 10.9 cm apart and a beaker 7.0 cm across, so the clearance is 1.95 cm per side. An offset of about 2 cm puts one finger on the wall. Whether the offset crosses the finger axis depends on the hand's orientation, which was not computed (no kinematics run).
- **The IN target is not the same joint configuration as OFF's.** OFF's grasp commanded (-0.039, 1.133) on joints 1 and 4; ON froze at (-0.447, 0.622). A 7-DOF arm can reach one point in several ways, so this joint gap is not, by itself, a Cartesian gap. Converting it needs forward kinematics.
- **The locator bias has the right sign.** The ray through the box centre reaches the bench beyond the centre, so the estimate lands farther from the robot. This matches the measured +1.75 cm. The size of the predicted bias needs camera height and box height, which the logs do not hold.
- **Correction to the earlier note.** The Shabbat run note says "~8 cm (locator bias)". That 8.3 cm is the distance from the post-jump estimate to the beaker's original spot (1.000, 0.660). The true position at 68.8 s was (0.936, 0.649), so the error at that time was 2.2 cm. The steady bias is 1.9 to 2.4 cm. The 5 to 8 cm figure is a design prediction (design plan 18.3; the Shabbat run note, item F), not a measurement.

### 5.3 Answer to the question

The most likely chain, in order: the perceived beaker used by the pick was about 2 cm too far from the robot (inferred; world A not logged). That puts the left finger on the beaker wall. The IK stalls, the finger stays pinned on the wall, and the open times out. The gripper and the held logic are not the cause. The wiring problem (two worlds; the log shows the wrong one) is proven and hides the estimate that actually drove the pick. The locator bias explains the sign and the size, but it is not measured in world A, so it is not proven for the pick.

## 6. Needs a decision (David)

1. **Locator bias fix (design 18.3, 18.7).**
   - (a) Ray through the box's bottom edge. For an object standing on the bench this lands on the bench plane with no centre bias, but the bottom edge can be hidden.
   - (b) Ray through the centre, minus half the object's height along the ray, using the catalog height.
   - Also decide whether sigma gets a bias term. Today the reported sigma (1.3 to 1.6 cm) is below the error (1.9 to 2.4 cm), and 86% of rows lie outside 1-sigma.
2. **One world or two (architecture).** The safety filter builds its own world with its own perception source. Options: (a) the plugin reuses the pipeline's world, so there is one estimate; (b) keep both, and log the pipeline's. My recommendation is (a); it changes interfaces, so it is your call.
3. **Pick target frozen at plan time.** The grasp is planned from whatever estimate exists at segment start. Decide: wait for confirmation before planning (here the pick started 0.17 s before the first sighting in the logged world and 0.6 s before confirmation), re-plan the grasp from the current estimate, or both.
4. **Beaker only appears when the robot reaches the bench.** No detections in 52 frames before 55.6 s; first detection 55.8 s during the pick's first move. Decide on the look-around (design 18.6). Note the naming conflict: design 18.6 refers to a neck, but CLAUDE.md says the eagle camera is fixed to the torso and there is no neck. Which is it?
5. **Confirm after 3 sightings.** The beaker is confirmed 0.4 s after the first detection (two more frames at 5 Hz). Decide whether this delay is acceptable, given the pick starts before confirmation.
6. **Detector seed.** Only seed 1 (run seed 1 plus 7001) has been run. Seeds 2 and 3 are needed before any claim about the stand-in.
7. **Pinned-finger recovery.** A pinned open fails, and the routine gives up before the re-attempt (which would re-plan) can run. Decide whether a pinned open should first lift or back off the hand, then retry.
8. **Design plan 18.8 status.** Update "NOT committed" to the commit hash e9493bc.

## 7. Limits

- No simulation and no kinematics were run. The pad offset direction and world A's estimate are not computed.
- The chart's error line is world B's estimate, the only logged one.
- One seed only.
- No commit was made.

## Addendum 2026-12-12 01:10: rerun after the shared-source fix (6a2f5c4)

- OFF seed 1: episode_log.csv and summary.json byte-identical to main (data/logs/job13_out/off_seed1_shared).
- ON seed 1 (data/logs/job13_out/on_seed1_shared, log data/logs/job13/on_seed1_shared.log): TIMEOUT again. The pick's IN move stalls 11.7 mm from its waypoint (outside the 5 mm stop tolerance), the re-attempt ends with "OPEN: the gripper did not stop within 4.0 s"; the place then stalls in OVER (113.5 mm) and ends the same way. Parking 0.58 cm (truth), handoff 55.6 s.
- The log now reads the one shared chain (the pick's): the beaker is confirmed at 35.6 s (first estimate 10.6 cm off, sigma 4.9 cm, from far away). While not held, the confirmed estimate's error has median 2.4 cm (max 10.6 cm), sigma median 1.6 cm; the error exceeds sigma on 99 % of rows.
- Reading: the wiring is fixed; the failure is the locator's steady bias (about 2 cm farther from the robot), which puts the finger on the beaker wall. Fixing it is a design choice (section 6, item 1: ray through the box bottom edge, or centre minus half the object height; and a bias term in sigma). Not changed.
