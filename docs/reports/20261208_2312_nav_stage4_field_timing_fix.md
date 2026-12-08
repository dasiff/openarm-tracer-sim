# Navigation stage 4 fix: two-sided field (NAV-5) and scan timing (NAV-6)

Date: 2026-12-08. Branch navigation-localizer (worktree openarm-tracer-sim-navigation). Not pushed.
Decisions: David, 2026-12-08 (rows NAV-5 and NAV-6 in docs/mpvi_decisions.md; NAV-4 has an updated-by note).

## Summary

1. **Field rule (NAV-5).** The distance grid the filter scores against now gives a beam that ends INSIDE an obstacle its depth
   (distance to the nearest free cell), not zero. A beam that runs past a surface is penalised, like a mapping drive's outline map.
   Free cells are unchanged. The start mask still comes from the solid occupancy, so the inside of the storage cabinet is never a start.
   AMCL's scoring formula and all scoring settings are unchanged (hit sd 0.04 m, 60 beams, floor 0.1, sum of cubes).
2. **Scan timing (NAV-6).** Before this fix the scan was scored at the odometry pose when the update ran, not when the scan was taken.
   The scan used was 0.04 s old at the median and 0.08 s at the worst. The fix scores each scan at its own pose, as AMCL does, and applies
   the later motion afterwards.
3. **Does scan timing explain the backward lean? Yes.** After the field fix alone, the sideways lean was gone (across 1.18 mm), but the
   along-track error was still about −5.6 mm on the A2 drive (−5 to −9 mm along the 8 m drive). With the timing fix the along-track
   median is +1.3 mm (A2) and the lean is 0.9 mm.
4. **Filter accuracy now (A2, 20 seeds):** median 0.40 cm, worst 1.87 cm, 20 of 20 under 2 cm, honest share 1.000. Before the timing fix,
   with the field only: median 0.64 cm, worst 2.57 cm, 19 of 20 under 2 cm.
5. **Surprises.**
   - The built field reproduces variant 6 of the scoring comparison (ea086ba) exactly: A2 median 0.64 cm, lean 6.5 mm.
   - The timing fix adds a second motion split per update, so each split update gets one extra noise draw. The alphas (NAV-4) were derived
     for whole 5 cm updates and are not re-derived. The reported spread fell from 1.83 cm to 1.68 cm on A2 (honest share still 1.000).
     This is recorded as PROVISIONAL in NAV-6.
   - The map test's cache check steps the physics (see "Not done / needs David").

## Scan age and the pose used

Code reading, before the fix (src/localizer.py, `add_scan` and `maybe_update`): `add_scan` kept the scan's ranges and states, with no time
and no odometry pose. `maybe_update` predicted the particles from the odometry at the last update to the odometry NOW (the update's tick) and
then scored the scan there. So the filter scored the scan at the LATER pose (the update's), as the brief suspected.

Measured scan age on the A2 drive (the update's tick minus the tick of the scan it used; 20 seeds, 10 Hz scans; the same in both runs,
since the scans and the update rule did not change):

| drive | updates | median age | worst age | share of updates using a scan of age 0 |
|---|---|---|---|---|
| A2 | 1294 | 0.040 s | 0.080 s | 19.8 % |
| 8 m long | 6844 | 0.040 s | 0.080 s | 19.5 % |

Pose used: before the fix, the update-time pose. After the fix, the scan's own tick pose (the motion from the last update to the scan is applied
before scoring; the motion from the scan to now after it).

## Map test (experiments/localization_map_test.py), in full

Log: data/logs/nav5/map_test_20261208_2225.log. Exit 0; 11 of 11 checks pass; 10.2 s.

| check | expected | measured | result |
|---|---|---|---|
| 1 known geometry | leg cells occupied, outside free, walls occupied, bench top footprint free | as expected | PASS |
| 2 distance grid | five known points within 0.02 m of geometry | worst difference 0.0100 m | PASS |
| 3 endpoint check (1 cm) | every usable endpoint within 0.02 m, noise off, 23 poses | 6919 of 6919; worst 0.0100 m | PASS |
| 4 start mask | 3 stage 1 poses in; bench leg, outside room, near-wall point out | as expected; half-width 0.3104 m | PASS |
| 4b cabinet interior (new) | cabinet centre occupied, depth at least 0.5 m, not in start mask | occupied; depth 0.610 m; not in mask | PASS |
| 5 cache: second load | from cache, same grids | source cache, 0.142 s | PASS |
| 5 cache: loose stool moved in running sim | map unchanged | stool moved 0.60 m; map identical | PASS |
| 5 cache: changed cell size | rebuilds | built | PASS |
| 5 cache: changed field rule (new) | rebuilds; config rule rebuilds back | built (other rule); built back | PASS |
| 5 cache: stool start moved in a test scene copy | map identical (key covers the model, so a rebuild is expected) | identical | PASS |
| 6 loose furniture listed | stool among the 10 excluded | yes | PASS |

Information only (no pass line): with noise on, 5538 of 6919 usable endpoints within 0.02 m. The old beam-tracing diagnostic agrees on 885
of 936 beams (94.55 %). Both as before.

Map: 1256 x 1256 cells at 1 cm; build 0.56 s; cache 0.89 MB.

## Filter checks

Drives: A2 (681 ticks, 1 m forward, 90 degrees left, 1 m forward) and the 8 m long drive (3261 ticks). Same 20 seeds as the pull-in sweep
(localizer_test.PULL_IN_SEEDS), realistic odometry, real lidar scans with noise on, placed kinematically at each scan tick (every 5 ticks, 10 Hz).
Nothing is stepped for the drives. Driver: experiments/localizer_field_timing_check.py. Results:
data/logs/nav5/field_built_20261208_2228/field_timing_built_field.json and data/logs/nav5/field_fix_20261208_2250/field_timing_built_field_timing_fix.json.

Column key: median and worst position error (cm); under 2 cm = count of 20 seeds; median heading (deg); median along and across (mm, the
signed median of each component); lean = size of the mean error vector (mm); median error size (mm, the median of the seeds' position error);
honest = share of all updates with position error at most 2 times the reported spread; spread = median reported spread over all updates (cm);
eff = median effective particle count after the last update; resamples = median per seed; time = average and worst time per update (ms).

### A2 drive (last update of each seed)

| run | median cm | worst cm | <2 cm | heading deg | along mm | across mm | lean mm | size mm | honest | spread cm | eff | resamples | time ms (avg / worst) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| built field | 0.64 | 2.57 | 19/20 | 0.025 | −5.57 | 1.18 | 6.50 | 6.39 | 1.000 | 1.83 | 330.5 | 12.0 | 5.34 / 30.47 |
| built field plus timing fix | 0.40 | 1.87 | 20/20 | 0.019 | +1.34 | −0.10 | 0.89 | 3.99 | 1.000 | 1.68 | 328.9 | 12.0 | 3.22 / 17.40 |

### 8 m long drive, by metre (the update nearest each metre, 20 seeds)

| metre | run | median cm | worst cm | <2 cm | heading deg | along mm | across mm | lean mm | size mm | eff |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | built field | 0.68 | 2.58 | 19/20 | 0.029 | −2.33 | −2.28 | 5.41 | 6.78 | 432.3 |
| 1 | + timing fix | 0.93 | 1.71 | 20/20 | 0.036 | +5.77 | −1.47 | 4.80 | 9.33 | 423.8 |
| 2 | built field | 0.57 | 2.57 | 19/20 | 0.029 | −5.11 | 1.35 | 6.29 | 5.68 | 335.6 |
| 2 | + timing fix | 0.43 | 1.87 | 20/20 | 0.021 | +1.34 | −0.14 | 0.94 | 4.28 | 357.2 |
| 3 | built field | 0.56 | 1.81 | 20/20 | 0.037 | −5.18 | 0.51 | 5.62 | 5.58 | 373.4 |
| 3 | + timing fix | 0.59 | 1.67 | 20/20 | 0.042 | +2.52 | −0.87 | 2.72 | 5.87 | 375.0 |
| 4 | built field | 0.92 | 2.42 | 19/20 | 0.030 | −9.14 | 0.28 | 9.01 | 9.16 | 314.0 |
| 4 | + timing fix | 0.39 | 2.07 | 19/20 | 0.018 | +1.02 | 0.21 | 1.71 | 3.86 | 313.4 |
| 5 | built field | 0.80 | 2.14 | 19/20 | 0.034 | −7.67 | 0.30 | 7.33 | 8.04 | 396.4 |
| 5 | + timing fix | 0.54 | 1.33 | 20/20 | 0.027 | −1.06 | −0.02 | 0.29 | 5.36 | 339.6 |
| 6 | built field | 0.83 | 1.64 | 20/20 | 0.025 | −7.40 | 1.71 | 7.82 | 8.31 | 368.7 |
| 6 | + timing fix | 0.39 | 1.29 | 20/20 | 0.021 | +0.06 | 0.92 | 0.64 | 3.86 | 282.4 |
| 7 | built field | 0.85 | 1.90 | 20/20 | 0.038 | −8.29 | 0.60 | 8.41 | 8.47 | 328.8 |
| 7 | + timing fix | 0.33 | 1.49 | 20/20 | 0.021 | −0.12 | −0.34 | 1.57 | 3.32 | 345.8 |
| 8 | built field | 0.60 | 2.11 | 19/20 | 0.021 | −5.69 | 1.42 | 7.29 | 6.02 | 387.8 |
| 8 | + timing fix | 0.62 | 1.37 | 20/20 | 0.015 | +2.41 | 0.60 | 0.58 | 6.22 | 327.4 |

Whole long drive (all updates of 20 seeds): honest share 1.000 in both runs; median spread 1.57 cm (built field) and 1.40 cm (fix);
median resamples 68.5 and 65.0; time per update average 3.93 and 3.92 ms, worst 63.68 and 21.79 ms (other jobs were running on the VM,
so the timing is noisy).

Reading: the across-track lean is gone in both runs. The along-track bias of −5 to −9 mm at metres 2 to 8 is the backward lean the brief
asked about; the timing fix removes it, to between −1 and +6 mm. At metre 1 the fix moves the along-track error from −2.3 to +5.8 mm, while
the lean stays near 5 mm; the metre-1 numbers are the least stable, and the fix does not make them worse overall.

## Quick checks (experiments/localizer_test.py, on the fixed filter)

Log: data/logs/nav5/localizer_quick_20261208_2251.log (JSON beside it). Exit 0. All PASS:

| check | result |
|---|---|
| believed model: 3 m straight drive position spread | target 0.0600 m, measured 0.0602 m |
| believed model: 90 degree turn heading spread | target 3.6000 deg, measured 3.6214 deg |
| believed model: 90 degree turn cross-term position | target 0.0100 m, measured 0.0100 m |
| believed model: 1 m drive cross-term heading | target 0.5000 deg, measured 0.4998 deg |
| A1 standing still (50 scans) | 0.277 cm, 0.015 deg, 0 updates |
| A2 pull-in (one seed) | last update 0.62 cm, 0.04 deg |
| A3 replay | identical |
| pull-in, 20 seeds | median 0.45 cm, worst 1.10 cm; heading median 0.019 deg, worst 0.052 deg; 20 of 20 under 2 cm and 1 deg |
| A4 timing (500 particles, 60 beams) | average 5.64 ms, worst 10.39 ms over 200 updates (noisy; other jobs running) |
| B loose-furniture share (50 start-mask poses) | average 2.51 %, worst 7.69 %; none above 20 % |

## Not done / needs David

- **Not pushed.** The branch is 13 commits ahead of origin/navigation-localizer and 33 ahead of origin/main (counted after the records commit).
- **Physics stepped by the map test.** The map test (as written, run in full as asked) steps the physics: the stool check runs 200 physics steps,
  and the base settle (lidar_test.settle_base_height) runs 750 physics steps (1 s). The brief said no physics stepping; I ran the test as specified and did not change it.
  I did not run the staging drives or the manual baseline, and I wrote no stepping code.
- **Alphas not re-derived for the split.** NAV-6's split adds a second noise draw per update. The alphas (NAV-4) are unchanged; the reported
  spread fell 1.83 to 1.68 cm on A2. Deciding whether the alphas should be re-derived is open.
- **Timing measurements are noisy.** The VM was shared with another job (the neck session's grid_neck run); the per-update times are not clean.
- **Earlier reports describe the old filter.** Reports be97f3a, 9848bcd and ea086ba were made before the field and timing fixes. They were not
  re-run; their numbers stand as records of that state. The variant script's penalised-passthrough helper is now the built field.
- **Localization picture not re-rendered.** experiments/localization_map_picture.py was not run after the field change.
- **Stage 5 not built.** The filter still starts from a known start (the oracle stand-in).

## Files

Added: experiments/localizer_field_timing_check.py; this report.
Changed: src/localization_map.py (field rule, `_field`, solid-occupancy start mask, key and VERSION localization_map_v6);
src/robot_specs.py (LOCALIZATION_MAP_SPECS field_rule); src/localizer.py (scan timing, UpdateRecord scan_age_s);
experiments/localization_map_test.py (checks 4b and the field-rule cache check); docs/mpvi_decisions.md (NAV-5, NAV-6, NAV-4 updated-by note);
docs/design_plan.md (13.1); docs/progress.md.

Commits: d248b9d (part 1, map field rule and its test), 9a7299d (part 2, scan timing, driver, records).
