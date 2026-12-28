# Seed 2: why the pick stops at the hotplate, and what the margin could be (read-only, part 1 of 2)

Written for: David, to decide how a neighbouring hotplate should enter the margin in the pick. Nothing was fixed or chosen. No source, config, model or test changed (checked: `git status` clean in the main tree and in the `hotplate-camera` worktree apart from the pre-existing `deps/` noise). Work from branch `hotplate-camera` at 704a4432 (rule M1068 on). Throwaway scripts are in `~/scratch/m6/` (outside the repo); the three analysis scripts and the extra-looks script were written by Haiku subagents from exact briefs and then run and read by me. Simulations: one at a time under `run_capped.sh`, 6 GB.

## 0. What was run

| run | what | result | files |
|---|---|---|---|
| Original (Dec 28 04:17) | seed 2, rule on, filter on, perception | FAILURE: pick IN not reached (20.1 mm short), retry STALL 6.1 mm short | `data/logs/dec28/build_seed2.log`, `data/m5/build_seed2_obs.json`, recording `plugin_runs/run_20261228_041923.npz` |
| Shadow (new, 14:46) | seed 2, same code, filter in SHADOW (filter runs and records, the robot gets the raw command = the planned path), observer on | SUCCESS, place offset 44.79 mm; pick OVER 60.00 s, DOWN 62.41, IN 65.99, CLOSE 69.22, UP 70.23, place from 75.73 s | `data/logs/dec28/m6_shadow_seed2.log`, `data/m5/m6_shadow_seed2_obs.json`, recording `run_20261228_144833.npz` (15.7 min) |
| Looks (new, 15:07) | the neck looks at the hotplate from the seed 2 pick stance, no driving, 4 stand-in noise seeds, 24 looks at one aim or 63 looks over 21 aims | see section 3 | `data/m5/m6_looks_C0.json` (1.8 min) |

Why a shadow run: with the filter on the hand never gets past the margin, so only the planned path shows how much room the pick needs. In the shadow run the pick completes (the beaker is grasped, lifted and placed, 44.79 mm off).

Distances: "true" = the simulator's positions. "Filter shapes" = the filter's own capsules for the arm (`src/safety_filter/shapes.py`) against the true hotplate box (0.18 x 0.18 x 0.068 m at 0.80, 0.66, top 1.028), the same method as the Dec 27 margin report. "Observer" = MuJoCo collision geoms (a different, slightly different geometry; the filter's finger and palm capsules are bigger).

## 1. Smallest true distance to the hotplate along the planned pick (shadow run)

Observer, MuJoCo geoms, mm (the hotplate is a neighbour: the beaker stands 75 mm from the plate edge):

| phase (t, s) | left link7 | left hand | left finger | left link6 | left link5 | right arm (closest part) | beaker |
|---|---|---|---|---|---|---|---|
| OVER 60.00-62.41 | 169.1 | 156.6 | 86.9 | 235.7 | 243.4 | 189.6 (hand) | 75.0 (resting) |
| DOWN 62.41-65.99 | 187.2 | 148.2 | 101.3 | 246.4 | 265.2 | 189.6 (hand) | 75.0 |
| IN 65.99-69.22 | 108.5 | **51.1** | 54.4 | 147.7 | 172.2 | 189.6 (hand) | 75.0 |
| CLOSE 69.22-70.23 | 108.6 | 51.1 | 60.3 | 147.6 | 172.2 | 189.6 (hand) | 74.7 |
| UP 70.23-75.73 | 105.9 | **49.6** | 56.7 | 147.6 | 172.2 | 189.5 (hand) | 68.8 (held) |

Filter shapes against the true hotplate box, closest shapes, mm (palm = `left_palm_2`; fingers are exempt from the world, M289, so they never limit):

| phase | palm (left_palm_2) | link7 (left_link7_1) | link6 / link5 | left finger (exempt) |
|---|---|---|---|---|
| OVER | 129.7 | 146.7 | >140 | 63.8 |
| DOWN | 135.4 | 175.4 | >140 | 88.2 |
| IN | **52.5** | 110.0 | 143.4 | 33.3 |
| CLOSE | **52.5** | 110.0 | 143.4 | 33.3 |
| UP | **49.8** | 106.4 | 143.4 | 36.6 |

Forearm links, the right arm and the common body are far (all above 100 mm, the body above 369 mm). The only part that comes close is the palm of the picking hand: the pick is a palm|hotplate problem from IN on, and the closest approach is in UP (49.8 mm), while the beaker is carried away.

**Largest margin each phase could carry without a stall** (true hotplate position, planned path). A palm against an allowed-contact surface stops AT its margin (`stop_gap`, `braking.py:295-302`), so the cap is the palm gap itself. An arm link against a world object stops at margin + 20 mm (`PUSH_STOP_BEYOND_M`), so its cap is its gap minus 20 mm. The held beaker against the hotplate has margin 0 and no sd.

| phase | palm cap | link7 cap (gap - 20) | cap of the phase (mm) | = 10 mm + 3 sd, so sd at most (mm) |
|---|---|---|---|---|
| OVER | 129.7 | 126.7 | 126.7 | 38.9 |
| DOWN | 135.4 | 155.4 | 135.4 | 41.8 |
| IN | 52.5 | 90.0 | **52.5** | **14.2** |
| CLOSE | 52.5 | 90.0 | 52.5 | 14.2 |
| UP | 49.8 | 86.4 | **49.8** | **13.3** |

The estimated hotplate is not in the true place, and the filter's gap is to the ESTIMATE. With the real run's estimate (shifted +13.9 mm in x, +41.1 mm in y; the x shift moves the box toward the hand) the same planned path gives palm gaps of 92.2 (OVER, link7 108.4 - 20 = 88.4 is the cap), 97.5 (DOWN), **38.5** (IN and CLOSE) and **35.2** (UP) mm, so the caps drop to 38.5 mm in IN and 35.2 mm in UP, and the sd caps to 9.5 and 8.4 mm. I checked this reconstruction against the failed run's own recording: at 76.0 s the filter's recorded brake gap was 45.4 mm (palm|hotplate), margin 63.4 mm, room -18.0 mm; my reconstruction gives 45.0 mm at 76.02 s on that path. So the numbers above are the filter's numbers.

(Only the x error of the estimate matters for this palm: the hand is beside the hotplate in x, so an error in y moves the box along the palm's side and changes the gap little. A shift of the estimate by (-3.8, +20.4) mm, which is what 15 viewpoints leave on average in section 3, gives palm gaps of 56.2 mm (IN) and 52.9 mm (UP): larger than the true ones.)

## 2. The hotplate estimate at the pick

From `perception_kinds_log.csv` of the original run (hotplate rows):

| time (s) | sd (mm) | true error xy (mm) | error x, y (mm) | sightings fused |
|---|---|---|---|---|
| 42.55 first | 58.9 | 112.6 | +32.1, +108.0 | 1 |
| 43.75 | 37.2 | 80.1 | +23.3, +76.6 | 7 |
| 44.95 | 25.1 | 68.1 | +25.3, +63.2 | 13 |
| 47.95 to 113.15 (every row, including the pick at 59.75 and every IN) | **17.8** | **43.4** | **+13.9, +41.1** | 28, rising to 353 |

The estimate does not change once the robot has parked (47.95 s): 325 more sightings from the same viewpoint add nothing, by design (M479). At the pick the sd is 17.8 mm (so the margin is 10 + 3 x 17.8 = 63.4 mm), and the true error is 43.4 mm: 2.4 sd, so even 3 sd only just covers it, and the 14 mm x error is exactly the direction that matters for the palm. The sd falls to 14.4 mm only at 113.15 s (after a recovery look).

## 3. More looks from more neck angles (no driving)

Method: the seed 2 stance (base pose and arm joints from the recording at 59.75 s, the beaker left on the bench where it may partly hide the hotplate), the stand-in detector with the full noise model (config C0), stand-in seeds 2 to 5, base pose = truth (so no localizer error), one frame per 0.2 s. "same" = 24 frames at the first aim (pan -3, tilt 41 deg). "many" = 21 aims (pan -36 to +36 deg in 12 deg steps, tilt 0, +12, -12 deg around the first aim) with 3 frames each = 63 frames. Means over the 4 seeds. The fusion counts a new viewpoint only when the neck turns more than 10 deg or the base moves 0.3 m.

| looks | aims | viewpoints | sd (mm) | true error xy mean (max) (mm) | along the line of sight (mm) | across (mm) |
|---|---|---|---|---|---|---|
| same, 1 to 24 (all the same aim) | 1 | 1 | 18.9 | 20.5 (30.5) | -17.2 | -7.1 |
| many, 1 to 3 | 1 | 1 | 26.3 | 28.6 (37.6) | -18.4 | +16.6 |
| many, 12 | 4 | 2 | 15.9 | 25.3 (35.5) | -23.0 | +5.0 |
| many, 18 | 6 | 3 | 12.1 | 28.6 (33.0) | -27.3 | -4.5 |
| many, 24 | 8 | 5 | 10.6 | 26.6 (32.1) | -24.7 | -6.8 |
| many, 30 | 10 | 6 | 9.3 | 24.2 (34.2) | -23.1 | -5.6 |
| many, 40 | 13 | 8 | 7.9 | 19.4 (26.9) | -17.9 | -7.1 |
| many, 50 | 17 | 11 | 6.9 | 20.6 (26.9) | -20.2 | -3.3 |
| many, 60 | 20 | 14 | 6.0 | 21.6 (26.9) | -20.3 | -6.7 |
| many, 64 (all) | 21 | 15 | **5.9** | **21.0 (25.3)** | -19.2 | -7.7 |

- **The sd levels off near 6 mm** after about 15 viewpoints (63 frames); the curve is about 1/sqrt(viewpoints) with a floor term (floor 4.9 mm at 14 viewpoints). Repeating the same aim changes nothing (rows "same").
- **The true error does NOT level off to the sd.** It stays about 20 mm (17 to 28 mm) from the first looks to the last, almost all of it along the line of sight (-19 mm, toward the robot): this is the box-centre bias of the Dec 27 report, which no number of looks removes. At 15 viewpoints the error is 3.5 sd (21 / 5.9), so the filter's number then under-reports the error; 10 mm + 3 sd = 27.7 mm is about the size of the real error plus 7 mm.
- The replay's error at one viewpoint (about 20 to 30 mm) is smaller than the real run's 43 mm: the real run's estimate was built during the approach from earlier stances with the believed base pose; this replay starts fresh at the stance with the base pose equal to the truth. I could not reproduce the 43 mm in the replay, so I do not know how much of it a few extra looks would remove in the real run (they would add viewpoints to a fusion already holding the approach ones, which here start at 28 sightings and one set of viewpoints; the sd after the approach is 17.8, about the single-viewpoint value).

**Does 10 mm + 3 sd fit the room?** Room (cap) at IN and UP with the estimate as it was (section 1, last paragraph): 38.5 and 35.2 mm. With the margin made of 3 sd at the values above:

| viewpoints | sd | margin 10 + 3 sd | fits cap 49.8 (true box)? | fits 35.2 (estimate of the real run)? | fits 52.9 (estimate after 15 viewpoints, mean error)? |
|---|---|---|---|---|---|
| 1 (the real run) | 17.8 | 63.4 | no (13.6 over) | no (28.2 over) | no |
| 2 | 15.9 | 57.7 | no | no | no |
| 3 | 12.1 | 46.3 | yes (3.5 spare) | no | yes |
| 5 | 10.6 | 41.8 | yes | no | yes |
| 8 | 7.9 | 33.7 | yes | yes (1.5 spare) | yes |
| 15 | 5.9 | 27.7 | yes (22 spare) | yes (7.5 spare) | yes (25 spare) |

So the margin fits once the sd is below about 13 mm (true box) or 8 mm (the real run's estimate error), which in this replay takes 3 to 8 viewpoints; with 8 or more it fits in every case I computed.

**How long do the looks take?** The replay takes one frame every 0.2 s and does not wait for the neck, so its clock is not the real time. From the config (`HEAD_CFG["speed_limit_deg_s"] = 60`, minimum-jerk move time = 1.875 x step / 60; `PERCEPTION_CFG` rate 5 Hz, delay 0.15 s; no settle time exists in the config) I estimate: a 12 deg step = 0.375 s, three frames = 0.6 s, so about 1.0 s per aim; the two row changes of the 21-aim sweep (72 deg back) cost 2.25 s each. 8 viewpoints (13 aims, 40 frames) is about 13 s; 15 viewpoints (21 aims, 63 frames) about 25 s; 3 viewpoints (6 aims) about 6 s. These are calculated, not run. The robot would stand still for this time before the pick. (Noticed: the production look path takes each new aim without waiting for the neck, `source.py` `_look_aim`, while the sweep path waits; so the real wait may differ.)

## 4. Options if it does not fit (no choice made; each gives up something)

1. **More neck looks from different angles before the pick (no driving).** Gives: sd 12 mm at 6 s, 8 mm at 13 s, 6 mm at 25 s; the margin fits. Gives up: 6 to 25 s of standing, one more routine to trigger and to end, and the error stays about 20 mm: the sd then under-reports (3.5 sd), so the margin is smaller but not safer in the direction of the box bias.
2. **Remove the box-centre bias first** (the Dec 27 item: the locator corrects only round objects). Gives: an estimate whose error is as small as its sd, so a smaller sd could be trusted. Gives up: new locator work (not built); it was measured at -20 mm along the line of sight only for this stance.
3. **A smaller sd factor, or the sd not added for the palm against a neighbour.** With 10 mm only the palm fits (38.5 mm cap) at any sd. Gives up: the 3-sd cover (the real error here, 14 mm in x, would then take 10 mm of the base margin).
4. **Treat a neighbour allowed-contact surface like the target for the palm** (no margin, speed-limited, like M1068). Gives: the pick goes through. Gives up: any margin to an object next to the target (the same trade as the exemption, for an object the hand is not handling).
5. **Plan the pick with more room**: a stance or approach that keeps the palm farther from the neighbour (the palm is 50 mm from the plate edge at its closest; the beaker is 75 mm from it). Gives: nothing to change in the margin rule. Gives up: a clearance term in the stance search and the grasp plan (not built); whether this layout leaves any room was not measured.
6. **Wait for a better estimate (a smaller sd from the approach).** Gives nothing by itself: the sd is frozen at 17.8 mm from the end of the approach (the estimate is the same from 47.95 s to 113 s).

## 5. Not measured

- Only one seed (2) and one stance. The other seeds' hotplate sd and error at their picks were not measured (seed 1's place used 15.3 mm).
- The replay uses the true base pose; a localizer error would add to every estimate and does not shrink with looks.
- The looks were not run through the real look routine, the neck's real travel time, or a real settle time; the times in section 3 are calculated.
- The shadow path is the planned path of this seed; with the filter on, the arm's path to the grasp also changes (the filter pushes it), so gaps in a filtered run would differ.
- The observer's geometry (MuJoCo geoms) and the filter's capsules differ by about 5 to 20 mm for finger and palm (observer hand 51.1 mm, finger 54.4; filter palm 52.5, finger 33.3). I used the filter's shapes for the caps, since they decide the stop.
- Exempt fingers and the held beaker (margin 0 against the hotplate) were not counted as limiting.

## 6. Decisions for David

1. Which option (or none) for a neighbour hotplate in the pick (section 4). The numbers: the cap is 49.8 mm (true box) or 35.2 mm (the real run's estimate); the margin now 63.4 mm.
2. If looks are wanted: how many viewpoints and where in the sequence (a look routine before the pick would cost 6 to 25 s).
3. Whether to tackle the box-centre bias before trusting a small sd.
