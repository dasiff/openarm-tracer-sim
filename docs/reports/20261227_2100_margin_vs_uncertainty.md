# Place moves: the room the safety filter can spare against the uncertainty the camera can reach (measurement only)

Written for: David, to decide how an estimated supporting surface should enter the safety margin. Nothing was fixed or chosen. No source, config or test changed; throwaway scripts are in `~/scratch/m5/` (outside the repo). Seed 1 throughout; the base pose in these runs is simulator truth (belief = truth in the recordings), so camera-pose error is zero here (see item 3).

## 0. What was run
| run | what | filter | result | log |
|---|---|---|---|---|
| A | main, seed 1, perception, hotplate = truth | on | SUCCESS, 9.44 mm (same as the Dec 25 run, 7864 filter calls; my first "shadow" setting did not take effect) | `data/logs/dec27/run_A.log` |
| B | same, place on the hotplate | shadow (robot gets the raw command: the planned path) | SUCCESS, 4.53 mm, OVER took its planned 2.5 s | `run_B.log`, recording `plugin_runs/run_20261227_192547.npz` |
| C | place on a bench spot (the beaker's original xy 1.0, 0.66, bench top z 0.96; only plan_place's destination is moved) | shadow | first place lands, then the oracle check (hotplate) fails and the plan retries (ignored) | `run_C.log`, `run_20261227_193831.npz` |
| D | same bench place | on | first place lands ("blocked" cue); retry stalls (ignored) | `run_D.log`, `run_20261227_200119.npz` |
| looks | 25 to 64 detection frames at the seed 1 place-start stance, base = truth, beaker taken off the bench, 1 to 8 seeds, noise sources switched on and off | n/a | see items 3 and 4 | `data/logs/dec27/looks_*.log`, `data/m5/looks_*.json` |

Method for item 2: replay each recording's joint state (150 Hz, every third tick) through the filter's own robot shapes (`src/safety_filter/shapes.py`), take the distance of every arm capsule, and of the held beaker, to the TRUE destination box (hotplate box 0.18 x 0.18 x 0.068 at 0.80, 0.66, top 1.028; bench top box top 0.96). "True beaker" = the beaker's position from the episode log. The filter's own held shape is listed separately because it differs (item 2, note c).

## 1. How the filter does it today (file:line)
- **The number taken as sd.** The perception source writes the fused scalar `sigma_m` into the entry: `src/perception/source.py:1145` (beaker), `:1204` (kinds) on main; on the branch the hotplate entry `:1260/:1301/:1333`. That scalar is the fusion's `max(1/sqrt(sum 1/s_i^2), floor/sqrt(n viewpoints))` (`src/perception/fusion.py:105-118`), and each `s_i` is the locator's sd ALONG the line of sight (`src/perception/locator.py:15-20, 150-152`: "the fusion takes sigma_m as one number, so it is conservative across"). The filter reads it as `position_sd_m` (`src/safety_filter/world.py:123`), documented as "horizontal".
- **Same in every direction.** It is one distance. `_rule` (`src/safety_filter/touch.py:60-69`) adds `MARGIN_SD_FACTOR x position_sd_m` (`src/safety_filter/config.py:48`, 3.0) to the pair's margin, and the pair's gap is a plain distance between shapes: the added room is a shell around the object, equal up, down and sideways. There is no per-axis form. The sd is horizontal, yet the shell also grows upward, where the locator claims no uncertainty at all (`locator.py:140-141`: z is set to the bench height by construction).
- **Which pairs carry the sd** (`touch.py:86-112`): arm link vs world object `arm-world` (`:112`, margin 0.01 + 3 sd); palm vs an allowed-contact surface `palm-surface` (`:109`, 0.01 + 3 sd); held beaker vs a world object that is not allowed-contact `held-world` (`:107`, 0.01 + 3 sd). Fingers are exempt (`:102`, M289). A fixture (the bench top, lab map) has sd 0.
- **Held beaker vs the destination surface.** Hotplate (allowed contact): `held-surface` with margin 0 and no sd (`touch.py:105-106`; `config.py:38`, `HELD_SURFACE_MARGIN_M = 0`), speed ceiling 0.05 m/s. This is the same on main and on the branch: the beaker may touch the hotplate whatever its sd. The bench top is not allowed-contact: `held-world`, margin 0.01, work surface.
- **Where the hand stops.** `stop_gap` (`src/safety_filter/braking.py:295-302`): a pair with an approach ceiling (held-surface, palm-surface) stops at its margin; other pairs at margin + 20 mm (`PUSH_STOP_BEYOND_M`), or margin + 5 mm on a work surface (the bench top, `config.py:56`). The hotplate is not flagged as a work surface (`config.py:135-139`).
- **Main vs the branch.** Main: the hotplate entry is truth, sd 0: link7 stops at 10 + 20 = 30 mm from the plate box. Branch: sd 15.3 mm gives margin 10 + 45.9 = 55.9 mm and a stop line of 75.9 mm. The recording of the failed branch run (`plugin_runs/run_20261225_230019.npz`, ticks 74 to 82.5 s) shows exactly this: the braking pair `left_link7_1|hotplate` at margin 0.0559, gap 76.9 mm, room 1 mm (481 ticks), then `left_palm_2|hotplate` (183 ticks). The planned path wants to go to 72.9 mm (item 2), which is under the 75.9 mm stop line: that is the stall.
- Cost already on main: with the filter on and sd 0, the place OVER took 6.8 s against 2.5 s planned (895 of 1026 ticks were KONG_PUSH, `run_20261225_224618.npz`); in shadow it takes the planned 2.5 s.

## 2. Room we can spare along the place (true positions, planned path)
"Stop line" = base margin + the stop beyond (above). "Room" = true gap minus stop line = the most that 3 sd may add without a stall (isotropic). The sideways and up/down caps are the largest shell added only sideways, or only upward, that every sd-carrying pair survives (bisection on the replayed path). Pairs counted: arm links, palm, true held beaker (held-surface on the hotplate carries no sd and is not counted).

**Place on the hotplate (run B; surface = hotplate box)**
| phase | closest sd-carrying pair | true gap mm | stop line mm | isotropic room mm | sideways-only cap mm | up/down-only cap mm |
|---|---|---|---|---|---|---|
| OVER | link7 (left_link7_1) | 72.9 | 30 | 42.9 | 266 | 43.2 |
| DOWN | link7 | 36.8 | 30 | **6.8** | 59.0 | **6.9** |
| OPEN | link7 | 34.7 | 30 | **4.7** | 53.7 | **4.7** |
| LIFT | link7 | 35.4 | 30 | **5.4** | 56.4 | **5.5** |
| BACK | link7 | 133.3 | 30 | 103.3 | 279.7 | 103.5 |
| HOME | link7 | 142.2 | 30 | 112.2 | 284.0 | 133.0 |
The next pairs after link7: palm (left_palm_2) 25.6 mm room at DOWN, link7_2 23.4 mm. The held beaker reaches 0.0 mm at the landing (by design, no sd on that pair). The bench top (a fixture, sd 0) is never close: room at least 52 mm.

**Place on the bench (run C shadow = the planned path; run D filter on)**
| phase | closest pair | true gap mm (C / D) | stop line mm | isotropic room mm (C / D) | sideways cap mm | up/down cap mm |
|---|---|---|---|---|---|---|
| OVER | true held beaker | 107.5 / 100.8 | 15 | 92.5 / 85.8 | 300+ | 92.5 / 85.8 |
| DOWN | true held beaker | **0.0 / 0.4** | 15 | **-15.0 / -14.6** | 0 | 0 |
| OPEN | forearm link6 | 19.4 / 31.0 | 15 | **4.4** / 16.0 | 300+ | 4.4 / 16.0 |
| LIFT | link6 | 21.1 / 31.0 | 15 | **6.1** / 16.0 | 300+ | 6.1 / 16.0 |
| BACK | link4 | 110.4 / 110.7 | 15 | 95.4 / 95.7 | 300+ | 95.5 |
| HOME | link4 | 119.4 / 117.3 | 15 | 104.4 / 102.3 | 300+ | 105.3 |
The hotplate beside the bench spot (0.20 m away) is never limiting there (room at least 124 mm, sideways 125 to 132 mm in DOWN to LIFT).

Notes:
- (a) The bench top is a lab-map fixture with sd 0 today, so no sd margin applies to it. The table is the room IF a bench height ever came from perception.
- (b) **Bench DOWN has no room even at sd 0:** the held-world rule stops a held beaker 15 mm above the bench (margin 10 + 5), but a landing needs 0. In run D the filter does let it land ("blocked" cue at hand z 1.0325 m, 7 mm above target), because the filter's own held-beaker shape sits **13.8 mm (hotplate, B) to 13.8 to 17 mm (bench, C and D) above the real beaker** at landing (the filter's `held_ends` bottom z 1.0416 against the true bottom 1.0278 at t = 74.2 s in run B). That offset happens to cancel the 15 mm line. It was not investigated (noticed, not changed): its cause is probably the pad-match placement of the held primitive, but I did not verify that.
- (c) For the hotplate the offset does not matter (zero margin).
- (d) The stop lines come from my reading of `touch.py:94-112` and `braking.py:295-302`; they reproduce the recorded stall (75.9 mm line, 76.9 mm gap) and the base-margin behaviour of run A. The room figures use recorded ticks (every third); the filter does not log ticks while the arm rests, so landing instants are not sampled.
- (e) The replay uses the arm's measured joints in shadow runs; the beaker pick in B to D differs from run A (the filter not shaping the pick), so the paths are the planned ones, not A's.

**How far the beaker can miss sideways and still rest fully on the plate.** The plate is 150 x 150 mm (`models/objects/hotplate.xml`: `task_hotplate_top_plate` half 0.075) and the beaker base is a disc of radius 0.035 m. The whole base is on the plate while the centre is within 75 - 35 = **40 mm** of the plate centre on each axis (56.6 mm along a diagonal, only if both axes are within 40 mm). The oracle's success check allows the centre to be **65 mm** off per axis (`src/oracle.py:243`, half extent 0.075 - 0.01); the beaker's centre passes the plate edge at 75 mm. The failed branch run ended 66.1 mm off in x: just outside the oracle's limit.

## 3. Uncertainty by direction and by source (hotplate estimate at the seed 1 place-start stance; range 0.60 m, camera 45 degrees above the bench plane)
Direction (by construction, `locator.py:140-152`, `fusion.py:105-118`):
- **Up/down: claimed sd 0, measured error 0.0 mm.** The locator sets z to the bench top (`pos[2] = surface_z`) and adds the catalogue height; nothing is measured vertically. A real height error (a hotplate of another height, a bench not at the map height) would appear nowhere in the sd.
- **Along the line of sight:** this is the sd the filter gets: `R x sigma_px / f / sin(alpha)`; here one detection is 6.55 px = 21.8 mm.
- **Across the line of sight:** the formula says along x sin(alpha) = 0.70 x along (15 mm for one detection); measured rms across 12.8 mm (8 seeds), against 25.0 mm along.

By source (single viewpoint; `looks_C*.json`; mean error is the bias, "scatter" is the standard deviation over seeds; claimed sd is the filter's number):
| source (how isolated) | along mean mm | along scatter mm | across mean mm | across scatter mm | z mm | claimed sd mm | does more looks shrink it? |
|---|---|---|---|---|---|---|---|
| fit method + geometry only (no random noise, 1 seed) | **-22.2** | 0 | 1.9 | 0 | 0.0 | **0** | no: identical on every look and viewpoint; not in the sd |
| steady offset only (offset 3 px, wobble 0; 4 seeds) | -18.7 | 6.0 | 4.5 | 5.8 | 0.0 | 17.6 | only with new viewpoints (neck turned more than 10 degrees); the same viewpoint never |
| per-look wobble only (wobble 2 px, offset 0; 4 seeds) | -18.2 | 10.4 | 3.9 | 6.7 | -0.0 | 10.2 | by design the same viewpoint counts once (M479), so repeated looks do nothing; new viewpoints shrink it as 1/sqrt(n) |
| everything on (8 seeds) | -19.9 | 15.2 | 5.3 | 11.6 | -0.0 | 20.3 | see item 4 |
- The -22 mm along bias is the dominant error and is not random. A box object's bounding-box centre is not the projection of its mid-height centre; the locator has a bias term only for round objects (`locator.py:24-26`, `known_radius` is 0 for a box). I did not isolate the mechanism further.
- Camera and base pose: zero in these runs (belief = truth, checked at t = 40, 60, 74.3 and 80 s: 0.0 mm and 0.0 degrees; the camera takes the believed base pose, `camera_frames.py:243`). With a localizer a base error would add to the estimate one to one in xy, and a heading error psi adds R x psi sideways (about 10 mm per degree at 0.6 m). Not measured here. It does not shrink with more looks from the same base position.
- The viewpoint offset (3 px) is a steady error redrawn only after a turn of more than 10 degrees or a move of more than 0.3 m (`fusion.py:95-100`, config `redraw_angle_deg`, `redraw_move_m`); the model assumes each redraw is independent. A real detector's bias would probably repeat between nearby neck angles; that is an assumption of the stand-in, not a measurement.

## 4. How low it can go (neck only, no driving; same stance; 8 seeds for the full noise model)
Mean over seeds of the fused sd and the TRUE horizontal error of the hotplate estimate; "viewpoints" = viewpoints counted by the fusion.
| looks (frames) | same viewpoint only: viewpoints, sd, true error mean (max) | neck at 6 aims (12 degrees apart): viewpoints, sd, error mean (max) | neck at 21 aims (up to 36 degrees pan, 12 tilt): viewpoints, sd, error mean (max) |
|---|---|---|---|
| 1 to 3 | 1, 20.3, 25.4 (51.3) | 1, 20.3, 25.4 (51.3) | 1, 26.2, 27.6 (47.0) |
| 12 | 1, 20.3, 25.4 (51.3) | 2, 16.3, 22.1 (39.6) | 2, 16.2, 24.8 (37.2) |
| 18 to 25 | 1, 20.3, 25.4 (51.3) | 4, 11.9, 22.8 (30.8) | 4.9, 11.3, 22.5 (39.7) |
| 36 | n/a | n/a | 6.9, 9.1, 20.9 (35.2) |
| 48 | n/a | n/a | 9.9, 8.0, 19.1 (30.6) |
| 64 | n/a | n/a | 14.6, 6.7, 20.5 (27.3) |
- Repeating looks from one viewpoint changes nothing (the stand-in counts a viewpoint once): sd stays at 20.3 mm.
- New neck angles lower the claimed sd roughly as 17.6 mm / sqrt(viewpoints) (about 12 mm at 4, 8 mm at 10, 6.7 mm at 15 viewpoints) and flatten out at the neck's range, but the TRUE error stays near 20 mm (the bias of item 3), flattening at about 19 to 21 mm.
- **Does the claimed sd cover the true error?** At one viewpoint the error is within 1 sd in 50 % of runs and within 3 sd in 100 %. At 4.9 viewpoints within 1 sd 12 %, within 3 sd 88 %. At 14.6 viewpoints within 1 sd 0 %, within 3 sd **38 %**: the claimed sd keeps shrinking while the error does not.
- Not measured: more viewpoints by driving (not allowed); other stances; the real detector; a localizer's base error.

## 5. Compare (sd the margin needs, 3 x sd, against the room of item 2)
The sd that each phase tolerates = room / 3. Reachable sd by neck-only looks: 20.3 mm (1 viewpoint), 11.9 (4), 8.0 (10), 6.7 (15). Margin needed = 3 x sd: 61, 36, 24, 20 mm.
| phase on the hotplate | isotropic room (max sd = room/3) | sideways-only cap (max sd) | up/down-only cap (max sd) |
|---|---|---|---|
| OVER | 42.9 mm (14.3 mm): reachable from 3 viewpoints on | 266 (all) | 43.2 (14.4) |
| DOWN | 6.8 (**2.3**) | 59.0 (19.7): reachable from 2 viewpoints | 6.9 (2.3) |
| OPEN | 4.7 (**1.6**) | 53.7 (17.9): from 2 viewpoints | 4.7 (1.6) |
| LIFT | 5.4 (**1.8**) | 56.4 (18.8): from 2 viewpoints | 5.5 (1.8) |
| BACK, HOME | 103 and 112 (all) | all | all |
**Plainly: more looks alone cannot work with the isotropic margin of today.** DOWN, OPEN and LIFT tolerate an sd of 1.6 to 2.3 mm and the lowest sd the neck can reach is 6.7 mm (about three times too big), and that number is itself optimistic (independent redraws). The limit is the upward direction (link7 above the plate, 4.7 to 6.9 mm of room), where the locator claims sd 0. Even with enough looks the claimed sd would miss the true error (the 20 mm bias is not in it), and a 20 mm error is half the 40 mm the beaker can miss and still rest fully on the plate.

Options (listed, not chosen; each with what it gives up):
1. **Margin from the sd sideways only** (no growth upward; the vertical sd is 0 by construction). Fits: DOWN, OPEN, LIFT then tolerate 18 to 20 mm of sd (2 or more viewpoints). Gives up: any real height uncertainty is unprotected; needs a per-axis rule in `touch.py` (new code, not a number).
2. **A smaller factor than 3, or a margin cap for supporting surfaces** (a number). Gives up: the statistical cover M941 chose; with sd 20 mm and factor 0.23 the room fits, which is no cover at all.
3. **Treat the hotplate like the held-surface pair for the arm too** (zero sd margin for pairs with an allowed-contact surface: palm-surface and the links). Gives up: protection of the arm from a hotplate that is further out than estimated, the danger the sd margin exists for (a hot surface).
4. **Do not widen for an object whose geometry is known and fixed (catalogue height and footprint), only for its measured position.** Same as 1 in effect; gives up the same.
5. **Reduce the claimed uncertainty honestly instead**: remove the 22 mm bias (a box-centre model for box objects) and add viewpoints. Gives up: engineering time; does not reach 2 mm; the stand-in's independence assumption flatters the result.
6. **Take the sd from the error actually seen** (bias plus scatter, not the scatter alone). Makes the margin bigger (20 mm bias + sd), so worse for the room; gives up fit with M941's reading of sd.
7. **Keep the isotropic margin and plan the place waypoints with it** (hold the hand higher above the plate, `setdown_gap_m` etc.). Gives up: the beaker's drop height and the place's decided geometry (M089 family); the DOWN room is 6.8 mm, so this alone cannot make 46 mm of margin.
8. **Hotplate position from truth** (main's way, sd 0). Gives up: the point of Part 2.

## What was not measured
Other seeds' stances and other hotplate positions; a localizer's base pose error; the real (non-stand-in) detector; looks from driving; the hotplate flag as work surface; the cause of the 14 to 17 mm offset of the filter's held beaker; the stall under the branch filter at other sd values (only the measured 15.3 mm run and the replay of its stop line).

## Decisions for David
1. Which of options 1 to 8 (or none): how an estimated supporting surface enters the margin (M1067).
2. Whether the filter's held-beaker offset (13.8 to 17 mm above the real beaker at landing) should be investigated: it makes the bench landing work today.
3. Whether the box-centre bias of -22 mm along the line of sight (hotplate) should be modelled in the locator.
