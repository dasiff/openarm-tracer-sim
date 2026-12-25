# Two approved fixes (Dec 25, second brief): results

Main, local, not pushed, full suite not run.

## Item 1: expected values that follow from the hotplate's 0.068 m height (commit b7252fc2, row M1055)

| Test | Old expected | New expected | How the new value follows |
|---|---|---|---|
| safety_filter_touch_test (catalogue z half size / centre above bottom) | 0.03 / 0.03 m | 0.034 / 0.034 m | plate top 0.064 + 0.004 = 0.068 (hotplate.xml); half = 0.034. x, y half sizes stay 0.09 (base footprint) |
| perception_catalogue_furniture_test known_height("hotplate") | 0.06 m | 0.068 m | twice the catalogue z half size 0.034 |
| perception_kinds_test PLATE_MID z offset; catalogue box centre | +0.03; top - 0.03 | +0.034; top - 0.034 | box centre = entry top minus the z half size |

Each alone: touch exit 0; furniture exit 0; kinds 56 of 56; safety_filter_spec_test 27 of 27 (6 GB cap); safety_filter_sequential_push_test exit 0 (6 GB cap). Logs data/logs/dec25/b1_*.

## Item 2: four gaps of b5b8dc3a (commit a361468d, row M1056)

Before = b7252fc2, after = a361468d, perception_*, forced_* and safety_filter_touch_test, each alone (data/logs/dec25/before_2, after_2, before_2b).
No difference in exit code or in pass counts in any test:

- all perception_* tests exit 0 before and after; the pass counts of the counted ones are identical (kinds 57 lines, release_slip 85, robot_moves 56, shared_source 26, spawn_wait 17, unsettled_depth 22);
- forced_end_of_run, forced_failed_pick_rule, forced_hidden_not_moved, forced_moved_hidden, forced_removed_beaker, safety_filter_touch: exit 0 before and after;
- forced_slip_test: exit 0 before and after (same output);
- forced_drop_held_test and forced_finger_push_test: exit 1 before and after (TypeError, _depth_sighting called with the old arguments at experiments/forced_scene.py:160; not caused by this change; left alone);
- forced_failed_pick_test: exit 1 before and after with identical output (checks 3 to 6 fail because the place step is skipped after the failed pick, M944; 2 of 6 pass). It was not run before today's changes at all, so whether it passed at 02a65ddc is not known.

Not fixed (needs a new algorithm): review point (e), the depth locator assumes a round object and the hotplate's box is not exempt from the occluder mask.
Not tested end to end: gap (a) with two different objects released in one run.

## Item 3: saved baseline comparison (nothing regenerated or overwritten)

`manual` scenario, clean worktrees, 84 rows, each run exit 0 (peak 3.3 GB):

- 02a65ddc (before today) and a361468d (after item 2; src is unchanged by the later commits): the two CSVs are byte-identical (cmp).
- Both against the CURRENT reference manual_reference_20261224_828ed3b.csv: every column max difference 0.000000, byte-identical yes, but cc_bench_compare exits 4 ("environment changed, results not comparable"): the baseline's environment record says libc 2.43-2ubuntu2.8, this machine now has 2.43-2ubuntu2.9. Numbers are identical anyway.
- held_pick_place_200g (CURRENT): not run. Its launcher data/bounce_check_20261103/run_mass.py no longer exists, and the bench tools do not read this baseline. No replacement was written.
- teleop and policy: NO_CURRENT in INDEX.csv, so nothing to compare. data/cc_baseline holds only old retired bench outputs.

Logs: data/logs/dec25/bench/.
