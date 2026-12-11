# Job 2d: why the follower cannot hold the -45 degree route from the spawn

Date: 2026-12-11. Worktree: /home/vboxuser/projects/openarm-tracer-sim-nav-nopeeking (branch nav-nopeeking, HEAD ca49066).
Status: committed 7d18604 (David reviews). No MuJoCo scene or test was run. Pure analysis, pure tests and a kinematic replay only.

## Answer in short

- **Cause, plain bug (fixed, uncommitted):** the follower never stops at the stop-and-turn corners of the unsmoothed route. The design (N7) says that a route which cannot be smoothed is the A* polyline "with stop-and-turn-in-place corners". `src/nav_follower.py` only turns in place when the base is already at rest (line 143), so a moving base cuts each corner, leaves the route by more than 5 cm, brakes, replans from there, and gets the same corners again. Three replans later the run fails.
- **Why the route has those corners (design and tuning, not fixed):** (a) the smoother's spline fails verification at every lead-in length, so the planner falls back to the polyline; (b) the A* path arrives at the lead-in start about 73 degrees off the stance heading; (c) the A* choice at the spawn is a tie: a 10 micrometre change of the start moves the first leg from -45 to -18 degrees. Options are in section 6.
- **Fix:** a pending stop at each polyline corner, using the existing braking rule and the existing in-place turn. No new setting. Pure test: `experiments/nav_follower_corner_test.py`, 7 of 7 (before the fix, 1 of 7).
- **Scene tests to queue:** `nav_pipeline_follow_test` (with `--keep`, to get the route trace) and `nav_follow_sim_test --only on`. Commands in section 7.

## 1. What the log shows (exact, from data/logs/job2/nav_pipeline_follow_test_nav.log)

The run folder was not kept (no `--keep`; the recording went to /tmp and is gone). The per-frame lines (every 0.4 s, log lines 60 to 269) are the only trace. Their `vel` is the twist-derived world velocity the follower commands (control_loop.py:1328 and 1407-1410), not a measurement. Their `lin` field is a different drive state, so it is not used here.

- Spawn: (0.70, 3.40), yaw +90.0 deg (`TASK_CFG` spawn_xy, spawn_yaw; task_config.py:69-70). The first yaw change is at t about 15.9 s; the DRIVE start is not in the frame lines.
- Stance from the sampler: x 1.0314, y 1.1156, heading -123.0 deg (log line "candidate 1"). The approach spot is the stance moved back 0.2063 m along its heading (`staging_approach_back_m`, `staging_approach_xy`, staging_source.py:382-397): (1.144, 1.289, -123). The 0.8 m lead-in (`lead_in_m`) starts at (1.579, 1.960).
- **First leg is -45 deg.** The in-place turn obeys `turn_rate` (nav_follower.py:105-107) with a target of -45.0 deg. Three samples agree: yaw -1.2 at t = 20.99 s with rate -0.40 (saturated); yaw -26.7 at t = 22.19 s with rate -0.35 gives a target of -45.5 deg; yaw -38.3 at t = 22.99 s with rate -0.21 gives -45.2 deg.
- Turn: the start is a 135 degree turn in place (lead-out 0, because the A* path leaves more than 90 deg off the spawn heading; nav_smooth.py:327-329). The base stops rotating at |error| < 2 deg, near yaw -43 deg, about t = 23.4 s.
- Pursuit then takes over with the base moving, and the trace goes:

| t (s) | x, y (m) | yaw (deg) | commanded speed (m/s) | note |
|---|---|---|---|---|
| 22.99 | 0.699, 3.402 | -38.3 | 0.00 | still turning |
| 26.19 | 0.803, 3.255 | -65.0 | 0.09 | |
| 29.39 | 0.884, 2.999 | -76.1 | 0.18 | |
| 32.59 | 0.995, 2.315 | -77.4 | 0.11 | yaw rate passes 0 |
| 35.79 | 1.079, 2.017 | -68.0 | 0.14 | yaw turns back (+0.15 rad/s) |
| 38.99 | 1.263, 1.738 | -47.4 | 0.16 | |
| 42.19 | 1.365, 1.616 | -59.8 | 0.04 | |
| 44.37 | | | | "left the route by more than 5 cm and 3 replans are used up" |

The failure is about 28 s after the first yaw change. The log has no replan times; they are not in the frame lines.

## 2. The reconstructed route (pure, approximate; numbers from data/logs/job2d/recon/)

I rebuilt the planner's input without MuJoCo: the 23 lab-map fixtures from `data/safety_filter/lab_map.json` (through `src/fixture_map.py`, which reads no simulator), and a rectangle footprint of +-0.35 m by +-0.20 m. This is NOT the model's footprint, and the 10 loose furniture entries are missing. So the corners and the tie are approximate. The -45 first leg is the one exact check (it matches the log).

- A* path: 30 points. Its first step is a diagonal at -45 deg (the 8-connected grid). Its last segment arrives at the lead-in start heading about -50 deg, so the kink at the lead-in start is about 73 deg (-50 to -123).
- Spline: rejected at every lead-in length tried (0.8, 0.7, 0.6, 0.5, 0.4 m; all `smoothed False`), after 4 repair rounds. Worst curvature is 31.0 1/m at (1.585, 1.986), which is the lead-in kink. There is also an S-bend at (0.98, 2.87) with curvature about -9.7 1/m. The limit is `kappa_max` = 0.4 / 0.05 = 8.0 1/m (nav_smooth.py:189-191).
- Fallback polyline (the route the follower gets): start turn to -45, then corners at (0.908, 3.19) -45 to -68 deg; (0.925, 3.15) -68 to -90; (0.925, 2.71) -90 to -75; (0.937, 2.66) -75 to -45; (1.525, 2.07) -47 to -89; (1.526, 2.02) -89 to -50; (1.557, 1.99) -50 to -70; (1.572, 1.95) -70 to -123. These are 5 cm staircase steps with 20 to 45 degree jumps. Four of them fall within about 10 cm of the lead-in.
- Tie: with the start moved by +10 micrometres the first leg is -18.4 deg; with -10 micrometres it is -45.0 deg; with +1 mm it is -18.7 deg. So the first leg flips by 27 degrees on float noise.

## 3. Follower behaviour and the cause (code)

Before the fix (HEAD, `src/nav_follower.py`):
- Line 143: `if abs(err) > rotate_to_heading_min_angle and abs(lin) < 0.02: rotating = True`. The in-place turn needs the base at rest. The module header (line 6) says the follower "turns in place when the heading is more than rotate_to_heading_min_angle off the path's tangent", and N7 (docs/reports/20261021_2121_navigation_design.md:91) promises stop-and-turn corners. Nothing stops the base for a corner it reaches while moving.
- Lines 120-121: the cross-track check (`d > track_tol`, 5 cm) sends the state to BRAKE.
- Lines 127-133: after the brake, `replans` is counted, the route is replanned from the braked pose (same planner, same staircase), and after `max_replans` (3) the run fails (lines 128-129).

Evidence:
- Ideal kinematic replay of the reconstructed route (no lag, no arms, `data/logs/job2d/recon/kin_follow.py`): BRAKE at t = 12.5 s (near (0.98, 2.95)), 22.0 s ((1.62, 1.91)) and 32.5 s ((1.44, 1.85)); 3 replans; cross-track max 57.7 mm. The timing is not the sim's; the mechanism is.
- Synthetic corners, HEAD: a 45 degree corner and a 90 degree corner each give 4 replans and a failure, with the lowest speed near the corner 0.135 m/s (45 deg) and 0.106 m/s (90 deg): it never stops.

Classification: **plain bug**. The code does not do what the module header and N7 say (stop and turn at the corners of the fallback route). The fix does not change any decision value.

Not the cause (checked): the -45 start turn itself (it is in-place and clear, as designed); the deviation limit itself (5 cm is the design's `track_tol`, M148); the replan count (it is what M057 says). They make the failure visible, but the corners are what cause the breaches.

## 4. The fix (uncommitted)

`src/nav_follower.py`:
- `next_corner(R, i, s)` (lines 93-103): the next route corner ahead, a heading jump between two samples above `rotate_to_heading_min_angle`. A smoothed spline has no such jumps (its samples turn by about 2 deg), so spline routes are unchanged.
- `S["stop_s"]` (pending stop) and `S["passed_s"]` (corners done): set in `step` (lines 155-160). A pending stop holds until the base is at rest (|lin| < 0.02) and within 2 cm of the corner. Then the existing in-place turn (line 162 on) turns it to the next leg if the error is over the limit. The corner is then marked done, so it is not handled twice. Both reset in `reset` and `plan`.
- Speed (lines 184-185): with a pending stop, speed is capped at sqrt(2 * max_linear_decel * distance to the corner), the same braking rule as the end of the route. No new constant.
- Header line 6-7 now mentions the stop.

Check results (all pure, logs in data/logs/job2d/):

| Check | Before | After |
|---|---|---|
| `experiments/nav_follower_corner_test.py` (new, 7 checks) | 1 of 7 (45 and 90 deg corners: 4 replans, fail) | 7 of 7 (0 replans; cross-track max 15.9 mm at 45 deg, 14.4 mm at 90 deg; speed at corner 0.00) |
| `experiments/nav_follow_test.py` (existing kinematic, 10 checks; HEAD run this session) | 10 of 10 | 10 of 10 (arrival 3.7 mm, 0.00 deg; cross-track 0.9 mm) |
| `experiments/nav_core_test.py` (planner, 27 checks; does not import the follower) | 27 of 27 | 27 of 27 (not rerun at HEAD) |
| Reconstructed spawn route, kinematic | 3 replans, cross-track max 57.7 mm, arrives | 0 replans, cross-track max 18.9 mm, arrives at 46.7 s |

Limits of the fix:
- Physics is not modelled in the kinematic checks: the sim's velocity lag and the arm reaction (the base position also moves during the turns: 0.10 m between 23 and 26 s while it was commanding up to 0.09 m/s, so the kinematic model is optimistic). The scene test decides.
- The staircase remains. The fix makes the follower stop four times near the lead-in instead of breaking off, which is slower but tracked.
- `experiments/nav_follower_corner_test.py` is added to the `run_tests.sh` list (after nav_follow_test). No existing test was changed.

## 5. Where the route itself goes wrong (planner, design/tuning)

These are not changed. Each needs David's choice.

- Spline failure at every lead-in: the A* path arrives at the lead-in start about 73 deg off the stance heading. The spline cannot bend that inside 8 1/m, and the lead-in points are fixed, so the smoother cannot move the kink.
- Planner accepts the arrival: `_stretch_angle` only rejects arrivals over `turn_in_place_deg` = 90 (nav_smooth.py:331-333), so a 73 deg arrival passes; the verification then rejects the curvature. Those two limits are not consistent with each other.
- The polyline counts as verified: `_route` returns ok for the fallback (nav_smooth.py:375-376), so `plan_route` takes the 0.8 m lead-in and never tries 0.7 to 0.4 m (loop at nav_smooth.py:272-282). Its docstring (lines 238-241) says a lead-in that does not verify "gives way to a shorter one". In this geometry the shorter lead-ins also fall back, so this would not help here.
- The tie at the spawn: a 10 micrometre change moves the first leg from -45 to -18 deg. A* breaks equal costs by insertion order, so the result depends on float noise.
- The start turn: spawn heading +90 vs a route leaving at -45 is a 135 deg spin at the spawn (lead-out 0.3 m is dropped because the path leaves more than 90 deg off it).

## 6. Options (not implemented; each touches a decided value or design)

1. **Tie-break toward the current heading in A*** (`src/nav_planner.py`, astar cost). Pros: a 10 micrometre change no longer flips the route; a route that starts along the robot's heading is preferred. Cons: changes every route whose cost ties; needs a rule (cost for the first heading change). Touches: a new planner setting and a decision row (no row yet).
2. **Arrive aligned at the lead-in** (A* goal chosen with an arrival heading, or try a few lead-in start positions and keep the one whose A* arrives within about 30 deg). Pros: removes the 73 deg kink, so the spline can verify and the route is smooth. Cons: more A* calls (planning time, about 0.05 s now); more code. Touches: M129 (lead-in rule, "lead-in 0.8 m, shorter if it does not fit").
3. **Raise `kappa_max`** (nav_smooth.py:189-191: 0.4 / 0.05 = 8 1/m). Pros: the spline may pass without changing the path. Cons: the follower's speed at that curvature is the minimum speed (0.05 m/s); a larger value needs a larger yaw rate or a lower speed floor. Touches: M149 (`rotate_to_heading_angular_vel`, `regulated_linear_scaling_min_speed`, both PENDING David).
4. **Let the lead-in fall back only after shorter lead-ins fail smoothing** (nav_smooth.py:272-282). Pros: matches the plan_route docstring. Cons: no gain on this spawn (all lead-ins fall back in the reconstruction). Touches: M129; decision of David whether a smooth route beats a longer lead-in.
5. **Allow a lead-out arc at the spawn** (a turn that starts along the current heading, not in place). Pros: no 135 deg spin; the arc is smaller. Cons: the arc must stay clear of the spawn surroundings; the clearance test has to cover it. Touches: M129 (`lead_out_m` 0.3) and `turn_in_place_deg` 90 (M148).
6. **Shorter and fewer corners in the fallback** (a string-pulling pass on the A* points, or a 2.5 cm grid, M053). Pros: fewer stops; the staircase near the lead-in goes. Cons: a new planner pass that must still verify the footprint; the 2.5 cm grid is 4 times the cells. Touches: N7 design text and M053.
7. **Deviation allowance or more replans** (`track_tol` 5 cm, M148 PENDING; `max_replans` 3, M057). Pros: quick, and it would pass this route. Cons: it hides the corner problem and relaxes the 5 cm contract of N-Q5. Not recommended as the first step.
8. **Stop-and-turn with braking started earlier** (the fix above, but with the braking distance set by a margin, not the exact rule). Pros: more room for the 5 cm error at corners. Cons: a setting to add; touches the follower (M149).

Suggested order for David's decision: queue the scene test with the fix first. If it still fails, option 2 (it removes the cause) and option 1 (it removes the flip) are the two I would look at. Option 7 is last.

## 7. Scene tests to queue (you run them; one MuJoCo job at a time per the memory rule)

Both need a detached tmux session with a timestamped log (CLAUDE.md rule 3). The cap follows the job2 precedent (peak RSS about 4.3 GB, so 6 GB):

```
cd /home/vboxuser/projects/openarm-tracer-sim-nav-nopeeking
CAP_GB=6 bash experiments/run_capped.sh data/logs/job2d/nav_pipeline_follow_fix_$(date -u +%Y%m%d_%H%M).log env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 MUJOCO_GL=egl .venv/bin/python experiments/nav_pipeline_follow_test.py --keep data/logs/job2d/pipeline_follow_fix
CAP_GB=6 bash experiments/run_capped.sh data/logs/job2d/nav_follow_sim_fix_$(date -u +%Y%m%d_%H%M).log env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 MUJOCO_GL=egl .venv/bin/python experiments/nav_follow_sim_test.py --only on
```

- `nav_pipeline_follow_test` with `--keep`: the episode summary then carries `state["nav"]` (routes, replans, the 0.5 s trace of pose and cross-track, nav_follower.py:129-130). That gives the per-corner stop and any remaining breach. Before the fix it failed 5 of 14 (per the task).
- `nav_follow_sim_test --only on`: the follower on the whole staging with the scripted DRIVE beside it, for the arrival error. Its pass line is in its docstring.
- `nav_follow_test` is pure (no simulator) and already ran: 10 of 10. It is not a scene test.

## 8. Changes made (all uncommitted)

- `src/nav_follower.py`: the corner stop (section 4).
- `experiments/nav_follower_corner_test.py`: new pure test, 7 checks.
- `experiments/run_tests.sh`: the new test added to the list after nav_follow_test.
- `docs/progress.md`: task log and result.
- `data/logs/job2d/`: the three pure test logs and the reconstruction scripts and outputs (`data/logs/job2d/recon/`). git-ignored.

Not done, on purpose: no decision row (M-number) is added, because no design value changed and the fix only implements the N7 text. CLAUDE.md asks for the report to be committed; I did not commit, per your instruction. No `design_plan.md` marker changed.
