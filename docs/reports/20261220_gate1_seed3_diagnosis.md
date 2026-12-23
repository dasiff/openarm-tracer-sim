# Gate 1 seed 3 TIMEOUT: diagnosis (read-only analysis, nothing re-run, nothing applied)

Date 2026-12-20. Runs: `data/runs/gate1_s3_20261220_035546` (log `data/logs/gate1_s3_20261220_035546.log`, filter record `data/safety_filter/plugin_runs/run_20261220_042216.npz`). Healthy comparison: `/home/vboxuser/projects/openarm-tracer-sim/data/pick_end_20261215/s3_overshoot1mm` (not in the worktree's data link; filter record `.../plugin_runs/run_20261218_124924.npz`, log `data/logs/sweep_stall_diag_20261217/s3_recorded_20261218_124739.log` in the main checkout).

## Short answer

The 821 mm median is NOT a perception failure. The locator and fusion behave: the beaker estimate is 8.8 mm from truth for the whole approach and at the pick (pick_gap_log: 8.78 mm). The 821 mm is the truth moving away from a frozen estimate after the pick failed: the beaker was knocked off the bench (true z 0.205 m, y 0.974 m at t=91 s) and perception stopped updating when the plan ended (t=93.75 s; `frames_total` frozen at 451).

The pick failed because of the safety filter. Candidate (a), (b), (c), (d), (e) are each ruled out as the cause (below). The step-1 changes matter only indirectly: they changed the beaker estimate by about 8 mm, and the safety filter reads that estimate as its beaker obstacle, which tipped seed 3's known marginal filter stall (SF-35, the sweep that does not converge) back into a HOLD.

## Timeline (sim time, seed 3)

- 1.4 s: plan starts. Frame 1 is the pre-drive frame; the new frame gate drops it (`frame_pose_gate_m` 1.0, `src/task_config.py:1075`, `src/perception/camera_frames.py:157`). In the old run that frame produced a ghost beaker at (0.13, 4.34) as the first sighting (old perception_log row 1); in the new run the first sighting is at 49.4 s (frame 229, tentative, error 10.0 mm), confirmed by 57 s.
- Stance: same as the healthy run (xy 1.130, 1.002, yaw -2.7819, pedestal 0.2193; handoff at 70.92 s in both). Only one stance candidate checked, so the stance search source switch did not change anything here (`STANCE_SEARCH_CFG source "oracle"`).
- 60 to 70.9 s: estimate (0.9976, 0.6516), sigma 8.4 mm, error 8.8 mm, status confirmed, 108 sightings. The healthy run had (0.9961, 0.6594), error 3.9 mm, 110 sightings.
- 70.92 s: pick starts (OVER, then DOWN at 75.9 s). The arm commands are identical to the healthy run (raw filter input differs by exactly 0.0 at 70.95, 72, 75, 77, 79, 80, 81, 81.5, 81.7 s), because the pick aims at the true beaker (M861, `src/mpvi_modules.py:295`).
- Filter status identical in both runs up to t=81.0 s (same pairs, same gaps, same shortfalls to four digits). At 81.5 s the runs split: new run HOLD (reason SHAPE_RECHECK, 10 rounds, 370 ticks 81.5 to ~83.65 s), healthy run KONG_PUSH then PASS (3 HOLD ticks only). New sweep log at 81.7 s: `bench_top|left_link5_2:29.9; bench_top|left_link6:6.7; beaker|left_link5_2:9.3, 6.4, 4.8, 3.4, 2.3, 0.9; bench_top|left_link6 ...`. Healthy: `bench_top|left_link5_2:21.3; 5.7; 1.8; head_bracket_plate|left_link1_2:0.3` and done. The new run has `beaker|left_link5_2` pairs that the healthy run never has.
- 83.65 s: DOWN STALL ("hand stopped 2.0 s, 44.5 mm from waypoint"). Recovery BACK also stalls (106.7 mm) -> step 2 gives up at 84.65 s.
- 84.66 s: step 3 (place) starts anyway with an empty hand; OVER, DOWN (load 0.00 N), floor reached, recovery BACK stalls, step 3 gives up at 93.75 s, "plan finished".
- 88 to 91 s: the empty hand bumps the beaker (oracle y 0.656 -> 0.713 at 90 s -> 0.966 at 91 s; z 0.988 -> 0.205). This is where `error_m` first exceeds 0.1 m (row t=90.2 s, 0.124 m), then 0.82 m from t=91 s.
- After 93.75 s: perception frames stop (451 frozen), the estimate stays at (0.9976, 0.6516), status stays "confirmed", `beaker_moved_flag` "uncertain". Run idles to the 250 s timeout.

## Why the filter now holds (the link to the code)

The safety filter's beaker obstacle is the world model's beaker (`src/safety_filter/world.py`, `WorldModelAdapter.objects()`, the "TEMPORARY (M290)" adapter), which with perception on is the fused estimate, not truth. The hand is aimed at truth. With the estimate 8.8 mm off truth (healthy run: 3.9 mm), the left forearm (link5_2) during DOWN touches the estimated beaker's keep-out and the sweep then needs 10 rounds that do not converge (SF-35); the 1 mm overshoot of M865 (`src/safety_filter/config.py:88`) only fixed the geometry of the truth-aligned case. Seed 3 was already marginal there: in the healthy run the same pair still needed 3 HOLD ticks.

Why the estimate moved by about 8 mm (certain: it moved and the gate dropped frame 1; suspected: which exact change):
- The old run's fusion began with the ghost frame (sighting at (0.13, 4.34)) and the later 6 sightings at 50 s were already near truth, so the old estimate was a different sample of the same noise.
- The new run adds the hotplate noise change (M920: offset 3 px, wobble 2 px instead of 2, 1; `src/task_config.py` hotplate detector block). The detector draws random numbers per kind from the same seeded stream, so changing the hotplate parameters or the new gate (which skips a frame) shifts every later beaker noise draw. Suspected, not proven: I did not run the detector with the old values.
- Both estimates are within the locator sigma (8 mm), so the 8.8 mm run is a normal draw, not a bias. Both runs reached the same confirmed state; there is no systematic error to fix in the locator.

## Candidates against evidence

- (a) frame gate dropping valid frames: ruled out. Only the pre-drive frame is dropped (believed vs oracle camera differs by 3 to 31 mm during the run, `cam_err` column; never near 1.0 m). First sighting at 49.4 s is when the beaker first came into view on approach (earlier frames are `absent`, not gated). The gate removed a real ghost.
- (b) occlusion term: not the cause. Sigma 8.4 mm vs 8.0 mm (+4 percent); estimate error is within sigma.
- (c) per-kind fusion (1b): not the cause. The beaker entries equal the old values (hotplate-only added kinds; `perception_kinds_log.csv` has hotplate rows in the new run; the old one has 304 hotplate rows too). Hotplate is logged only (`hotplate_from_perception` False).
- (d) phantom confirmed beaker 82 cm off that the robot goes to: ruled out. No phantom: the estimate stays at the true beaker until it is knocked away; the robot goes to truth. The 0.82 m is the beaker's fall to the floor.
- (e) world model never refreshed after the robot moved: partly true but only after the plan ended (frames frozen from 93.75 s), and it is a consequence, not the cause. The estimate is also frozen at the old position while the true beaker was at the floor, so any later consumer of the estimate would be wrong. That is a separate weakness (no "I stopped seeing the beaker"/moved handling once frames stop, and `beaker_moved_flag` is "uncertain" with status still "confirmed").

## Certain vs suspected

Certain: perception error was 8.8 mm through the pick; arm commands identical to the healthy run; the runs diverge only in filter status from 81.5 s; the new run has beaker|link5_2 pairs absent from the healthy run; the large `error_m` is the fallen beaker (true z 0.205 m).
Suspected: that the 4.9 mm larger estimate error (3.9 -> 8.8 mm) is what puts the beaker pair into the sweep (the filter reads the perceived beaker; I did not recompute the filter with a different beaker position). The cause of the changed estimate is a different noise draw (M920 hotplate noise values and/or the skipped frame shifting the seeded stream), not verified.

## Recommended minimal fix (words only, NOT applied)

1. First confirm the mechanism with one filter-only replay: run the saved raw commands from the healthy run through the filter with the world model's beaker at the new estimate (0.9976, 0.6516) and at truth. If the replay holds at 81.5 s only at the new estimate, the cause is confirmed.
2. The systematic repair belongs in the safety filter, not the locator: with perception on, the manipulated target object must not be an obstacle with the same keep-out as bench objects (the hand is going to touch it; the hand is aimed at the believed or true target). Concretely, the filter should exempt the pick target beaker from the arm-forearm pair or widen its tolerance by the beaker's sigma (about 1 sigma = 8 mm), as M864 did for link7 (wrist) with the target exemption. That is a design choice for David (filter policy), so only recommend it.
3. Independent small fix: when the plan fails, do not start the place step with an empty hand (step 3 ran with a load of 0.00 N after the pick gave up and knocked the beaker off the bench). That is an orchestrator policy decision, also David's.
4. Not recommended: changing frame_pose_gate_m, the occlusion term, or per-kind fusion; none is implicated. A seed-3-only tweak of the estimate (for example forcing the old noise) would hide the marginal filter case, not fix it.

## Verifier corrections

A verifier re-read the sections above against the logs. Where the text above says something different, these corrections take precedence.

- Filter timing: the first HOLD (SHAPE_RECHECK) in the new run is at t=81.16 s (sustained from about 81.4 s), not 81.5 s.
- Healthy run comparison: the healthy run's first HOLD is at 81.32 s, with 3 HOLD ticks in total.
- New run HOLD count: 539 HOLD ticks from 81.16 s to 89.13 s. The status returns to PASS at 83.647 s, but HOLD resumes after that.
- Camera difference: the believed-versus-oracle camera difference maximum is 57 mm (seed 3), 153 mm (seed 1) and 228 mm (seed 2). The "3 to 31 mm" figure above is wrong.
- Frame gate: "the frame gate dropped only the pre-drive frame" is only indirectly supported. The first rows at 1.4 s are "absent" in all three new runs, and no log line records dropped frames. Nothing in the logs proves that only the pre-drive frame was dropped.
- Cause: the explanation that the filter reads the estimated beaker remains an inference. It has not been tested.
- Error before the pick: seed 3 median error at or before 81 s is 8.78 mm (156 rows). All three seeds pooled at or before 81 s: 8.92 mm.
