# Navigation stage 5: self-orientation (tested without physics)

Written for: David (decisions needed; the numbers are the honest result, not a pass).
Branch: navigation-localizer. Rows: NAV-7. Nothing pushed.

## Result in one paragraph

The self-orientation procedure is built (src/self_orientation.py, settings in SELF_ORIENTATION_SPECS, row NAV-7). It does NOT meet the pass line. On the 20 realistic starts, 1 run found the pose within 3 tries (start 07, one try, 35.5 s, 1.9 cm, 0.01 degrees). 5 starts were refused by the clear-circle check before any turn, which alone caps success at 75 percent. The other 14 stopped with "could not find position". The cause is in the global start, not in the odometry: with perfect odometry (none) and with harsh odometry the result is the same, and the cloud of guesses loses the true position in the first two seconds of the turn and locks onto a wrong position 0.2 to 10 m away. There was no false confidence in any of the 30 runs. The kidnap test did not run (its start never handed over), and the physics turn and drive are not run.

## Commits (branch navigation-localizer, not pushed)

- a1044e8 Navigation stage 5: self-orientation module and settings (NAV-7, PROVISIONAL)
- e3ed890 Stage 5 quick checks (11 of 11) and four-doors guard entry
- 98503d6 Stage 5 study script: realistic, none and harsh starts, kidnap, blocked turn, timing
- Records (this report, NAV-7 row is in a1044e8, design plan 13.1, progress log): see the records commit.

## Settings used (SELF_ORIENTATION_SPECS, all PROVISIONAL)

- Global start: 5000 guesses, uniform over the start mask (solid occupancy), uniform headings.
- KLD sampling (AMCL): pf_err 0.05, pf_z 0.99, histogram bins 0.5 m (x), 0.5 m (y), 10 degrees (heading); min 500, max 5000.
  Source caveat: the bin sizes and clamps come from the Beluga ROS 2 AMCL reference. They were NOT checked against the nav2_amcl source file.
- Clear circle: home sweep radius computed from the robot model at the home pose: 0.4139 m (limit geom base_link_geom); plus 5 cm margin: 0.4639 m. Check uses the RAW lidar scan only, no map, no pose.
- Turn: 360 degrees at 15 degrees per second, arms at home; filter updates every 3 degrees.
- Confidence (both for 10 scans in a row): 95 percent of guess weight within 5 cm and 2 degrees of the best guess; good fit at the best guess of at least 80 percent of usable beams within 10 cm.
- Retry: up to 3 full turns; between tries, drive 0.5 m toward the most open direction at 0.3 m/s (the NAV_CFG drive speed; the brief gives no speed); guesses kept.
- Lost again: good fit below 80 percent for 10 scans in a row while tracking, then stop and rerun from the global start.
- Choices not in the brief: best guess = weighted mean pose; good fit uses all usable beams; stop "could not find position" when no open direction is clear.

## Study (experiments/self_orientation_check.py, log data/logs/nav7/study_20261208_2353.log, JSON data/logs/nav7/study_20261208_2353/self_orientation_check.json)

Realistic odometry, 20 seeded starts (start seeds 7000+k, error seeds 7100+k):

| Result | Count |
|---|---|
| Confident within 3 tries, error under 10 cm and 5 degrees (success) | 1 of 20 |
| Refused by the clear-circle check (no turn) | 5 of 20 |
| Stopped "could not find position" after 3 tries | 14 of 20 |
| False confidence (confident with error over 10 cm or 5 degrees) | 0 of 20 |

Only success: start 07, confident on the first try at 35.5 s, final position error 1.9 cm, heading error 0.01 degrees.

None (perfect odometry) and harsh (about double the realistic error), starts 0 to 4 at each level:

| Level | Success | Refused (clear circle) | Stopped "could not find position" | False confidence |
|---|---|---|---|---|
| none | 0 of 5 | 1 of 5 | 4 of 5 | 0 of 5 |
| harsh | 0 of 5 | 1 of 5 | 4 of 5 | 0 of 5 |

False confidence total across the 30 runs: 0.

Final errors of the stopped runs are large (20 cm to 10 m). Errors of 2 to 10 m at perfect odometry mean the odometry is not the cause.

Look-alikes (report only): 23 of 30 runs had 2 or more clusters of guesses during the turn (0.3 m bins, 5 percent weight threshold). In the stopped runs the cloud collapsed to one cluster at a wrong position early in the turn and never recovered. The brief's "how resolved" does not apply: none of the look-alike splits was resolved to the true position.

### Refused starts

Starts 04, 08, 09, 13 and 17 (realistic) were refused by the clear-circle check: a return lies inside the 0.4639 m circle. Start 04 is the same start at all three levels (the none and harsh runs use starts 0 to 4). The start mask allows positions with less than 0.464 m clearance to the nearest return. Whether that is intended is a decision for David (see below).

### Kidnap (test 5): NOT RUN

The kidnap run uses start 0 with the kidnap seeds. Start 0 did not reach confidence, so there was no handover and no kidnap. The script recorded "no handover from the start pose, so no kidnap test". Not reported as passed.

### Blocked turn (test 6): PASS for the refusal

A test-only box is placed 0.40 m to the left of the start (90 degrees from heading), 1.0 m tall, inside the clear circle. The check refused: stop with "no clear circle to turn in", 0 turn commands, nearest return 0.338 m (limit 0.464 m).

Why the box is not placed ahead or behind (found while fixing the earlier blocked test, which was invalid): the lidar mount is 0.347 m ahead of the base origin, and returns nearer than 0.15 m to the mount are classed TOO_CLOSE and dropped. A box ahead within 0.50 m of the base origin is therefore never seen. Behind the robot, the chassis blocks the rays (SELF_BLOCKED), so the box is hidden. Sideways it is seen as range returns. The scene file is not changed; the box is added to a copy that is removed after the run.

The brief also asks for the box to be given to the world model. There is no world model at stage 5, so the box is in the scene copy only.

### Timing (test 7)

| Guesses | Updates | Mean per update | Worst update |
|---|---|---|---|
| 5000 | 400 | 84.6 ms | 400.8 ms |
| 500 | 400 | 9.0 ms | 41.9 ms |

Timing was measured on the VM with no GPU. The cost grows with the particle count (about 9 ms mean at 500, 85 ms at 5000); I did not profile where the time goes. The 400 ms worst case is one outlier; the mean is the number to plan with.

### Clear-circle radius (method)

The radius is computed from the robot model, not typed in: a private model data object at the origin, arms at the home pose, pedestal at its task pose; mesh vertices, box corners and other shapes give the reach; base_link_geom sets the sweep radius. Result 0.4139 m; with the 5 cm margin 0.4639 m. Shapes: 90 mesh, 7 box, 7 other.

## Diagnosis of the wrong-mode convergence

Measured with scratch diagnostic scripts (not committed):

1. A tight cloud at the true pose, turned in place for a full 450 degrees: estimate within 0.2 cm of truth throughout. The motion model and the scoring during a turn are not the cause.
2. From a global start, resampling on (the normal procedure): truth-side particles within 0.3 m were 161 of 5000 at 2.1 s, 24 of 500 at 4.2 s, and at 8.3 s the cloud locked at 22 to 25 cm from truth with good fit about 0.03 at the estimate. At the true pose the good fit is 0.84.
3. From a global start with resampling off: the effective particle count fell to 1 to 4 within 2 s. The best particle was 5.8 m away at heading 178 degrees. The likelihood is very sharp, so the first 2 seconds of scans already choose a few hypotheses, and the early resampling then removes the true one.
4. KLD is not the only cause: the run with a fixed 5000 guesses also locked at about 0.3 m.

So the true mode is lost in the first resamplings, before the turn has given enough information. This is a property of the stage 4 scoring (sum of cubes, hit sd 0.04 m, 60 beams) applied to a global start. The procedure as briefed has no injection of new guesses to recover (sprinkling is LATER by the brief).

## Regression

- experiments/localizer_test.py: 10 of 10 checks pass, exit 0 (log data/logs/nav7/regress_20261209_0038.log). NOTE: the NAV-6 record in docs/mpvi_decisions.md says 11 of 11; this run prints 10 check lines. Not investigated further in this report.
- experiments/localization_map_test.py: 11 of 11 checks pass, exit 0 (log data/logs/nav7/regress_map_20261209_0040.log). The first run's output was overwritten in the shared regression log; the test was rerun into its own log.
- experiments/self_orientation_test.py: 11 of 11 pass, exit 0.
- experiments/four_doors_guard_test.py: exit 0. src/self_orientation.py is listed as a KNOWN OPEN decision with 23 reads (see below).

## Four-doors guard: known open decision for David

The home sweep radius and the footprint are read from a private model data object (MjData at the home pose). The guard counts reads through any data object as simulator state, including this one. The model is the only input; the running simulation is never read. I did not relabel those reads to make the guard pass. The module is listed in KNOWN_OPEN with its exact count (23) and the reason. David decides between a labelled private-model-data category in the guard, or the radius as a checked model value.

## Not done / needs David

1. Global-start convergence. The procedure as briefed converges to a wrong position in 19 of 20 realistic starts. Options, each a design or scoring change (not made here, stage 4 scoring unchanged): (a) inject random guesses during the turn (AMCL's trick, currently LATER); (b) soften the likelihood for the global stage only (sum of cubes is sharp); (c) keep more guesses through the first turn (resampling only when effective count is very low); (d) accept the result and move on to physics.
2. Clear-circle refusals at 5 of 20 starts. The start mask allows positions with less than 0.464 m clearance. Either exclude those cells from the start mask, or accept that the 95 percent target is capped at 75 percent.
3. Kidnap test not run (no handover from start 0). It needs a start that reaches confidence, or a handover from the known-start stand-in (stage 4).
4. Physics turn and drive not run (stage 5 is tested without physics, by brief).
5. KLD bin sizes and clamps: taken from the Beluga reference, not verified against the nav2_amcl source.
6. Drive speed 0.3 m/s taken from NAV_CFG; the brief gives no speed.
7. "Could not find position" when no open direction is clear: my choice, not in the brief.
8. Best guess = weighted mean pose; good fit uses all usable beams: my choices.
9. The four-doors guard known-open entry (above).
10. localizer_test check count: 10 of 10 here, 11 of 11 in the NAV-6 record.
11. The box for the blocked test is not placed in the world model (there is none at this stage).
12. The 95 percent pass line: NOT MET (1 of 20 realistic, 0 of 10 none and harsh). Per the brief, not concluded more than these numbers allow.
