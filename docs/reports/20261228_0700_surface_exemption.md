# Surface exemption for a pick or place (row M1068) — build, tests and two read-only explanations

Written for: David, to decide whether the branch `hotplate-camera` can be merged and what to do about the two seeds that fail. Branch `hotplate-camera`, worktree `~/projects/ot-hotplate-camera`. Nothing pushed, nothing merged into main, nothing deleted. The full-suite result is in section 9.

## 1. What was built (your rule, written down as it was built)

1. **Which surfaces are exempt.** When the robot picks up or places object x, the surface x rests on (pick) or is going onto (place) is exempt from the safety margin, any surface. A lower surface is also exempt only if the total thickness of the objects between it and x is less than 10 mm + 3 sd (10 mm is the filter's base margin for an arm part against a world object, 3 is `MARGIN_SD_FACTOR`). The sd is the root of the sum of squares of the sds of the objects in between and of the lower surface (independent sources, the Dec 9 way). The walk stops at the first fixed piece of furniture and at any missing link. Objects beside x or beside the stack are not part of it.
2. **Which robot parts.** Wrist (link 7), palm, fingers, and the held object, of the hand whose step it is. The forearm (links 4 to 6), the elbow, the upper arm and the other arm keep the full margin. I read "wrist" as link 7 only (the filter's own "forearm" segment is links 4 to 6). That reading is mine; it is listed under decisions.
3. **Speed inside the danger zone.** Inside an exempt surface's danger zone (10 mm + 3 sd of that surface, as the filter keeps it today) the exempt parts are limited to **0.04 m/s**, any direction.
   - Where the number comes from: `PICK_PLACE_CFG` in `src/task_config.py` has `slow_speed_m_s` 0.04 (descent, move in, set-down, lift, back) and `place_creep_m_s` 0.04 (the creep below the target in the lower-until-weight-comes-off landing routine); `speed_m_s` 0.12 is the transit. The slowest of the landing speeds is 0.04, so the zone speed is `min(slow_speed_m_s, place_creep_m_s)` = 0.04, read from the config at start-up (no new number).
   - How it is applied: as a tool-point speed target (the arm's tool point is link 7's origin) in the braking layer's per-arm `speed_limit`, which goes through the jerk-limited S-curve (`braking.process(zone_speed_limit=...)`, combined with the look-ahead's own ceiling by `min`). So a slow-down takes about a second to arrive; it is not a clamp on each tick. It limits the arm; it does not slow the gripper's own opening and closing (see section 5).
4. **When it starts and ends.** It starts when the plan's pick or place step begins: the command now carries the step's object, primitive and destination (`exempt_context`). It ends, surface by surface, once the step is over (done, failed or aborted: the tag disappears) AND the wrist, hand and held object are outside that surface's danger zone. At every other time and for everything not exempt, the full margin applies.
5. **Where the filter learns it.** Object and primitive and destination from the plan step; what x rests on (`supported_by`) and thicknesses (`height`) from the world model's entries; fixed furniture from the lab map (the bench is `bench_top` in the filter's lab-map list). Never from the scripted source's step names, never from simulator truth. A missing link (no entry, no "resting on" record, no height) stops the walk there and writes a note to the run's events; nothing is guessed.

Files (commit 6b5e750c for code, 9405122a for docs): new `src/safety_filter/exempt_stack.py` (the walk), `src/safety_filter/surface_exemption.py` (latch, zone, speed limit, report); changed `touch.py` (one new line in the pair rule), `braking.py`, `shapes.py`, `world.py`, `tick.py`, `config.py`, `safety_filter_plugin.py`, `mpvi_modules.py`, `commands.py`, `control_loop.py`, `task_config.py` (switch `SAFETY_FILTER_PLUGIN_CFG["surface_exemption"]`, default True, PROVISIONAL). Each run writes `<run name>.exempt.json` next to the filter recording (stack tables, smallest gaps, top speed in zones, start and end events). No test and no expected value was changed (`git diff --name-only` on the branch shows no file under `experiments/`).

## 2. Existing safety-filter tests (34 files, none changed)

| result | tests |
|---|---|
| exit 0 (29) | all the braking_b to i, braking, cylinder, distance, estimated_margin, fk, gap_rule, held_identity, jit, kong_style, link_rules, neck_margin, never_touch, no_layered, object_detector, plugin, release_reversal, resolver, structure, touch and the rest |
| exit 143 at the 4 GB cap, exit 0 when re-run at 6 GB (2) | `safety_filter_spec_test` (peak 2.74 GB), `safety_filter_sequential_push_test` (peak 2.75 GB). The kill came 47 s into each run; I did not find the cause. Both pass on main in the suite. |
| exit 1 (3) | `safety_filter_step_limit_test`, `safety_filter_braking_rest_latch_test`, `safety_filter_guard_landing_test`: "the default switch is on" (the three switches are off by default). The same three fail identically on main (suite `shab_main`). Not caused by this build. |

Logs `data/logs/dec28/sf_*.log` and `sf6_*.log`, summary `data/logs/dec28/sf_tests_summary.txt` (in the worktree).

## 3. Throwaway scene for the stack logic (outside the repo)

`~/scratch/m5/stack_scene.py` (output `~/scratch/m5/stack_scene_output.txt`): **41 checks, 41 PASS**. It builds data for a thin plate and a thick object on the bench and calls the real code:

| case | exempt surfaces | as the rule says |
|---|---|---|
| pick a beaker standing on a 5 mm plate on the bench (no uncertainty) | plate, bench | 5 mm < 10 mm |
| pick a beaker standing on a 68 mm thick object on the bench | the thick object only | 68 mm ≥ 10 mm |
| place onto the plate / onto the thick object / onto the bench | plate and bench / thick only / bench only (fixed) | same |
| 68 mm thick object, bench sd 25 mm and thick-object sd 15 mm (limit 97.5 mm) | thick object and bench | the sd widens the limit |
| 68 mm thick object, sd 0 | thick object only | |
| pick with no world-model entry; place with no destination; thickness missing; primitive not a pick or place | nothing, or the top surface only, each with a note | missing links not guessed |
| an object beside the stack | never listed | |
| the pair rule per part (link 7, palm, finger, held against forearm, link 5, upper arm), surface exempt for the left hand, the right hand, nobody | exempt only for link 7, palm, finger, held of the named hand (fingers are exempt from the world anyway, M289) | |
| latch: tagged and far; tagged and inside the zone; step over while inside; step over and outside; later | exempt, no limit; limit 0.04; still exempt and limited; retired; full margin | |

## 4. Part A whole-task camera test

`experiments/pipeline_perception_success_test.py` on the branch: **PASS**, 14 min, place offset 18.65 mm (SUCCESS). (On main the same test: 9.44 mm. On the branch before this build it failed, 100.71 mm.) Log `data/logs/dec28/build_partA.log`.

## 5. Seed 1 on the branch (with the rule)

`pipeline_pick_place_run.py --seed 1 --perception`, 6 GB cap, 16 min 34 s, peak 4.66 GB. Re-run once more with a better observer (`build_seed1b`): bit-identical result.

**Result: SUCCESS, place offset 18.65 mm** (before the build: FAILURE 100.71 mm; main: 9.44 mm; the Dec 25 throwaway with the margin growth off: 18.76 mm).

**The stack the filter built for the place** (`run_20261228_040231.exempt.json`): hotplate exempt (the destination); bench NOT exempt: thickness between 68 mm, sd 15.3 mm, limit 10 + 3 × 15.3 = 55.9 mm, 68 ≥ 55.9. This matches your example (a 68 mm hotplate on the bench: hotplate exempt, bench not). For the pick the stack was the bench only (exempt; fixed furniture, the walk ends). The exemption began with each step (pick at 55.14 s, place at 74.51 s) and the bench exemption ended at 74.51 s, because the wrist, hand and held object were already outside the 10 mm zone.

**Smallest TRUE distance (millimetres, from the simulator's geometry, measured by a throwaway observer outside the repo that reads simulator truth for the measurement only), left arm; the right arm stayed more than 170 mm from both surfaces all run.** The beaker rests on the bench before the pick (so −0.3 mm is the beaker standing on the bench, intended).

| window | part | to the bench top | to the hotplate |
|---|---|---|---|
| pick (55.1 to 74.5 s) | wrist (link 7), exempt | 23.1 | 192 |
| | hand (palm), exempt | 23.6 | 161 |
| | fingers, exempt | 21.3 | 90.7 |
| | held beaker, exempt | −0.3 (resting on it) | 70.1 |
| | forearm link 6, not exempt | 17.2 | 256 |
| | forearm link 5, not exempt | 15.4 | 265 |
| | link 4 / upper arm, not exempt | 70.9 / 128 | 300+ |
| place (74.5 s to end) | wrist, exempt | 112 | 49.4 |
| | hand, exempt | 113 | 48.4 |
| | fingers, exempt | 111 | 46.0 |
| | held beaker, exempt | 67.3 | −0.5 (resting on it) |
| | forearm link 6, not exempt | 103 | 88.6 |
| | forearm link 5, not exempt | 104 | 92.7 |
| | link 4 / upper arm | 100 / 118 | 205 / 272 |

The non-exempt parts never came nearer than 15.4 mm to the bench (limit 10 mm, as before) or 88.6 mm to the hotplate (its margin is 10 mm + 3 × 15.3 mm = 56 mm).

**Top speed inside the zones** (true gap inside the zone: bench 10 mm, hotplate about 56 mm; the filter's own zone sits somewhere else by the amounts in section 7a/b):

| part | bench zone | hotplate zone |
|---|---|---|
| wrist (link 7) | never inside | 0.030 m/s (63 samples) |
| hand | never inside | 0.035 m/s (68) |
| fingers | never inside | 0.175 m/s (86), at 82.1 to 82.4 s, which is the gripper opening, not arm motion |
| held beaker | 0.058 m/s (lifting off the bench, 5 samples over 0.04, 4 to 10 mm up) | 0.070 m/s on entry at 55 mm, falling to 0.04 within about 0.9 s |

So the arm (wrist, hand) stayed at or under the 0.04 m/s limit inside the zone. The held beaker entered the hotplate's zone at 0.07 m/s because the S-curve needs time to slow it (the limit starts when the filter thinks the beaker is inside, about 14 mm later than reality, see 7a). The gripper's own opening speed (0.175 m/s) is not limited by what I built. The filter's own measure (`exempt.json`, `zone_speed.top_in_zone`) says 0.83 m/s; that is one tick at 68.69 s where the finger capsule ends jump 5.5 mm as the grip settles during the lift, so it is finger motion too, not the arm. I did not split that number by part in the repo (reporting only); say if you want it.

**Contacts and force** (all contacts of any arm part or the beaker with either surface, every simulator step):
- No arm part touched the bench or the hotplate at any time.
- Beaker with the bench: resting on it from the start, max 2.64 N on one contact point, until it lifted off at 70.64 s.
- Beaker with the hotplate: first touch at 81.52 s (2.2 N), then small forces; spikes of 6.4 N at 81.55 s and 4.8 to 10.6 N between 82.05 and 82.18 s while the fingers open (the beaker settles as the hand lets go); at rest 0.5 N on a contact point (the weight is shared over many points). Peak **10.6 N on a single contact point at 82.18 s**. I have no baseline for this number (main's observer run was not asked for).

## 6. Seeds 1, 2 and 3: with the rule, with the rule off, and on main

| seed | branch with the rule | branch, rule switched off | main |
|---|---|---|---|
| 1 | SUCCESS 18.65 mm | FAILURE 100.71 mm (Dec 25, before the build) | SUCCESS 9.44 mm |
| 2 | **FAILURE** (pick: STALL at IN, hand stopped 6.1 mm short, 2 tries) | **FAILURE** (pick: STALL at IN, 23.0 mm short) | SUCCESS 3.76 mm |
| 3 | **FAILURE** (pick: STALL at DOWN, 41.2 mm short; then the recovery stalls) | **SUCCESS** 30.17 mm | SUCCESS 4.14 mm |

Runs: with the rule `data/logs/dec28/build_seed{1,2,3}.log` (outputs `data/m5/build_seed*`); rule off `base_seed{2,3}_off.log`; main `main_seed{2,3}.log`. 6 GB caps, one run at a time, 12 to 17 min each.

**Seed 2 (not caused by the build).** The pick is stopped by the hotplate, an object beside the beaker, which your rule does not exempt: the palm|hotplate pair is the brake pair for the whole IN move; the hotplate's camera sd in this run is about 17.8 mm, so its margin is 10 + 3 × 17.8 = 63 mm, and the hand sits inside that. This is the same mechanism as row M1067 (margin growth from the camera sd), now in the pick. With the rule the hand gets closer to its waypoint (6.1 mm against 23.0 mm) but still stops. The beaker is 75 mm from the hotplate's edge, so any hand that reaches the beaker is inside a 63 mm margin.

**Seed 3 (caused by the build).** The two branch runs follow the same joint angles (to the third decimal) until about 81 s: the forearm (link 5) is pressed against the bench's 10 mm margin while the hand goes down for the pick, and the push solver is working (status KONG_PUSH). At 81.28 s with the rule the solver reaches its 10-round limit, fails its shape re-check and the filter holds the arm (HOLD, reason SHAPE_RECHECK) for the next 2.4 s, until the routine gives up; with the rule off the solver converges in 7 rounds, carries on and the pick works. The rule removes the palm and wrist pairs against the bench from the push, and the solver then ends in a different place; it is a sensitive spot, not a bug I could point to in the new code. I did not change anything.

Whole-task summary: with the build the branch passes 1 of 3 seeds, the same count as without it (a different one), main passes 3 of 3.

## 7. The two read-only questions (nothing changed)

### 7a. Why the filter's held beaker sits 14 to 17 mm above the real one at the landing

**Plain answer:** the filter places the held beaker once, when the grasp is confirmed, rigidly in the hand's frame and never updates it. The real beaker then slides down between the finger pads while it is lifted and carried, so the filter's beaker drifts above the real one.

Evidence (run B of the margin measurement, `plugin_runs/run_20261227_192547.npz` against the episode log; z of the beaker's base, filter minus true):

| time | phase | filter minus true (mm) |
|---|---|---|
| 66.1 s | at the grasp (CLOSE) | +0.1 |
| 67.3 s | start of the lift | +0.1 |
| 68.9 s | lifting | +2.9 |
| 69.3 s | lifting | +6.5 |
| 70.6 s | start of the place | +6.4 |
| 72.6 s | OVER, carrying | +11.0 |
| 73.4 s | start of DOWN | +12.6 |
| 74.2 s | landing | **+13.8** |

It grows steadily (about 2 mm each second) from the lift on; sideways the offset stays within 1 mm of its value at the grasp. The Dec 22 held-depth measurement found the same slide (seed 1: from +0.2 mm to +21.9 mm over a hold). Code: `HeldTracker._attach` (`src/safety_filter/touch.py:409-418`) stores the held object's pose in the hand frame once (`off_pos`, `off_rot`) from the filter's world entry of the beaker at the grasp (a command-named object: `world.find(name)`), and `HeldTracker.placed` (`touch.py:504-512`) puts it at `hand + off_pos` every tick. Nothing in the filter sees the slide. The cause of the slide itself is physical (finger grip force 1.9 to 2.2 N from part B, pad friction, a 0.2 kg glass beaker with liquid); I did not study it further.

What it means now: (1) before this build it happened to cancel the 15 mm line that stops a held beaker above the bench; (2) with your rule the landing surface is exempt, so the offset no longer has to cancel anything there; (3) it still matters for anything NOT exempt: the real beaker bottom can be up to 14 mm lower than the filter thinks, which eats a 10 mm margin against a neighbouring object; (4) the filter's zone for the speed limit starts about 14 mm late for the held beaker (it enters the hotplate zone at 0.07 m/s, section 5).

Options (not chosen): leave it and list it; re-estimate the held offset during the carry from a sensor (a weight reading or a camera look at the held beaker), which is a design change; add a downward allowance to the held shape equal to an assumed maximum slide (a new number); reduce the slide itself (grip force or pad friction; links to part B); for the exemption, measure the held gap with the allowance only for the zone test.

### 7b. Source of the 22 mm bias along the camera's line of sight (hotplate)

**Plain answer:** it is the geometry of a bounding box. The locator aims at the centre of the detection box and treats that as the object's mid-height centre; for a box-shaped object seen from above at an angle, the centre of its outline in the image is lower than the image of its 3-D centre, which pulls the estimate toward the camera. The locator has a correction only for round objects, and the claimed sd has no term for it.

Measured with the exact camera (believed camera pose equals the true pose: 0 mm, 0.0°; seed 1 place-start stance, range 0.605 m, ray 45.9° to the bench, no noise; throwaway `~/scratch/m5/bias_b.py`, output in `data/logs/dec28/bias_b.log`):

| step | pixel (u, v) of the box centre | located, error along the line of sight |
|---|---|---|
| the true mid-height centre's own pixel | (334.14, 155.04) | 0.0 mm (the locator is exact for the right pixel) |
| ideal outline of the true hotplate (base 180 × 180 × 60 mm plus the 150 × 150 mm plate to 68 mm) | (334.66, 160.80) | **−18.5 mm** (across −1.9) |
| ideal outline of the catalogue box (180 × 180 × 68 mm) | (334.81, 159.48) | −14.3 mm |
| the stand-in's actual box (noise off) | (335.36, 161.52) | −20.7 mm (across −3.6) |
| the run's fused estimate, 4 looks (Dec 27 measurement) | | −22.2 mm |

So: about −18.5 mm is the outline geometry (the centre of the outline is 5.8 pixels below the image of the true centre, because the outline's top edge is the far edge of the plate and its bottom edge is the near edge of the base, and the object is deeper than it is tall); about −4 mm of that comes from the catalogue box being the hull of the hotplate, not its real two-part shape (−14.3 against −18.5); about −2 mm is the stand-in's box being 0.7 pixel larger than the ideal outline (pixel coverage); about 1.5 mm I did not attribute (fusion of 4 looks). Camera pose error is not part of it. The locator's round-object correction (`locator.py`, row M710: `bias_coef × radius / R`) is a variance term for cylinders; `known_radius` returns 0 for a box.

Options (not chosen): model the outline's centre for box objects exactly (the code already projects a cylinder's rim to predict its box in `expected_box_px`, M901; the same projection of the catalogue's box, using the real two-part hotplate shape, would give the offset for any view, no tuned number); aim at the box's bottom edge instead of its centre (needs the footprint's yaw, which is unknown, M1066); add the expected bias to the claimed sd in quadrature (honest but it grows the margins that already stall the pick); more viewpoints (the bias changes sign with the view angle, so it would average partly; the 4 looks here come from one viewpoint).

## 8. Not done, noticed, decisions

**Not built / not done**
- Nothing about merging: not merged, not pushed.
- A split of the plugin's top-speed number by part (reporting only).
- No separate test file in the repo for the stack logic (the 41 checks live in the throwaway); say if you want them as `experiments/surface_exemption_test.py`.
- No baseline for the landing force on main.

**Noticed, not changed**
- `SURFACE_ZONE_SPEED_M_S = None` in `src/safety_filter/config.py` is a placeholder; the number is read from `PICK_PLACE_CFG` when the plug-in is built.
- Seed 2 on the branch (any setting) is stopped by the hotplate's camera margin in the pick (row M1067 again, a neighbour).
- Seed 3: the push solver holds in a spot where it used to converge (section 6).

**Needs a decision (David)**
1. Whether to merge `hotplate-camera`. I recommend NOT merging: with the build it passes seed 1 only (it passes seed 3 only without the build), and main passes all three.
2. Seed 2: the hotplate beside the beaker keeps its camera margin in the pick (63 mm here). Your rule does not cover neighbours. Options: leave; a different margin for an estimated allowed-contact surface beside the object; wait for a smaller sd; a different sd rule. All are choices of margin or sd.
3. Seed 3: the rule changes the push solver's path. Options: investigate the push solver at this spot (read-only study first), keep link 6 or link 5 in a different class, or accept.
4. "Wrist" = link 7 only (my reading); fingers: the zone speed limit does not slow the gripper's own opening and closing (0.175 m/s measured). Confirm both.
5. The zone speed 0.04 m/s from `min(slow_speed_m_s, place_creep_m_s)`: you said no confirmation is needed; listed for the record.
6. The held-beaker slide (7a): leave, or add an allowance or a re-estimate.
7. The box outline bias (7b): model it, change the aim, or add it to the sd.

## 9. Full suite on the branch

Tag `build_dec28`, started 06:18, ended 10:25 (4 h 07 min), in a detached tmux session, one test at a time; summary `data/logs/suite_build_dec28_summary.txt` in the worktree. **126 of 136 pass.** The 136th test is the new part A whole-task test (`pipeline_perception_success_test`), which passes (3 of 3 checks). The 10 failures are exactly the same 10 that fail on main (suite `shab_main`, 125 of 135) and on the branch before this build (125 of 135); no test failed that did not fail before, and none that failed before passes now. I fixed none of them.

The 10: `forced_drop_held_test`, `forced_finger_push_test`, `gripper_force_test`, `mpvi_monitor_test`, `no_peeking_guard_test`, `reach_map_restamp`, `safety_filter_braking_rest_latch_test`, `safety_filter_guard_landing_test`, `safety_filter_step_limit_test`, `search_display_isolation_test` (reasons in the Dec 25 to 27 reports; the three safety-filter ones are the "default switch is on" tests of section 2).

What the suite does not show: no suite test runs a whole plan with the camera on for seeds 2 and 3, so the suite cannot see the two seed failures of section 6. Docs (README, design plan, decisions log) were committed to the branch at 06:1x, after the suite had started; I did not check whether any test reads those files; none of the 10 failures or the 126 passes looks related to them.
