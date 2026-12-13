# Forward creep build (NAV-40): creep to clear space before confidence, retry drive off

Date: 2026-12-13 07:46 UTC. Branch nav-forward-creep (worktree ot-forward-creep, from nav-nopeeking; base a0482b8). Commits: c2d5661 (build, NAV-40), d94859c (README), f38b037 and earlier WIP progress commits. NOT pushed.

## What changed

- `SELF_ORIENTATION_SPECS["allow_creep_while_lost"] = True` (new, src/robot_specs.py). The creep to clear space is made before confidence.
- `SELF_ORIENTATION_SPECS["allow_forward_before_confident"] = False` (unchanged value) now governs only the retry drive after a failed full turn.
- `creep_clearance_m` 0.10 m and `creep_max_m` 1.0 m: marked PROVISIONAL in the config comments (NAV-40). Values unchanged.
- src/self_orientation.py: the idle-state creep gate reads `allow_creep_while_lost`; the retry gate reads `allow_forward_before_confident`. Docstring updated.
- experiments/self_orientation_check.py: new flag `--strict-n7` (both switches False, for comparison). `--allow-forward` now sets only the retry switch (the creep stays on, as in the build). Neither flag edits the config.
- experiments/nav_n7_forward_gate_test.py: the old N7-off checks now mean both switches off (the helper sets both). Added 6 checks for the build (creep on, retry off).
- README and docs/design_plan.md navigation section updated. Decision row NAV-40 in docs/mpvi_decisions.md.

## Creep check (confirmed in code)

`_creep_tests` (src/self_orientation.py) runs on every scan while in the creep state. Each scan it re-checks the clear circle on the raw lidar scan, then the creep limit (`creep_done_m` >= `creep_max_m`), then `forward_clear` (the raw-scan strip ahead of the footprint, creep_step_m plus creep_clearance_m). Blocked strip or limit reached: stop with "no clear space to turn". Speed is `lost_drive_speed_mps` (0.15 m/s). The pose estimate is not read. `creep_done_m` is an odometry distance counter, used only for the 1.0 m limit.

## Tests

| Test | Result |
|---|---|
| experiments/nav_n7_forward_gate_test.py | 17 of 17 (exit 0) |
| experiments/self_orientation_test.py | exit 0 |
| experiments/nav_follow_localizer_test.py | exit 0 |

## Self-orientation study, 30 starts (same seed and starts in all three runs)

Starts 0-19 realistic, 20-24 none, 25-29 harsh (odometry error levels). Pass line 95 percent (study's PASS line; no run reached it).

| Variant | Flags | Realistic | None | Harsh | Total | Misses (reason) | False confidence |
|---|---|---|---|---|---|---|---|
| (a) build: creep on, retry off | none | 17/20 | 4/5 | 2/5 | **23/30** | 7 starts end "full turn failed: N7 forbids the retry drive" (4, 5, 14, 21, 25, 28, 29) | 0 |
| (b) N7 strict: both off | --strict-n7 | 17/20 | 3/5 | 2/5 | **22/30** | 8: 7 retry-drive stops as above, plus start 24 "start not clear: N7 forbids the creep" | 0 |
| (c) both on | --allow-forward | 19/20 | 5/5 | 4/5 | **28/30** | 2: start 14 "could not find position" (3 tries); start 25 handed over WRONG (15.5 cm, 0.09 deg) | **1** (start 25, 15.5 cm) |

Creep use: (a) and (c) creep once, start 24 (0.03 m), success. No creep reached the 1.0 m limit. (b) does not creep.

Sanity check: (b) matches the Job 11 N7 run (22/30, same eight misses). (c) matches the Job 11 allow-forward run (28/30, start 14 and start 25 false confidence). Both are reproduced exactly.

Result files: data/logs/forward_creep/so_a_build/, so_b_strict/, so_c_both/ (self_orientation_check.json; git-ignored). Logs: data/logs/forward_creep/studies_20261213_0434.log and so_*_20261213_0434.log.

## Reading

- The build (a) gains start 24 (the creep) and no false confidence; it still stops at the seven retry-drive starts.
- The retry drive is what gains the other starts (in (c)). Its cost is the start 25 false confidence, which is a filter/handover effect after the drive (see docs/reports/20261213_0427_n7_forward_read.md, section 5).
- Creep-on alone adds one start (24, 0.03 m) and the study shows no false confidence from it.

## PROVISIONAL values (not measured)

- creep_max_m = 1.0 m (NAV-40)
- creep_clearance_m = 0.10 m (NAV-40)
- Unchanged, from earlier rows: lost_drive_speed_mps 0.15 m/s, creep_step_m 0.10 m, the belt values 0.03 m and 0.02 rad (NAV-15).

## Needs a decision (David)

1. Keep the build (a): creep on before confidence, retry drive off. 23 of 30, no false confidence. Seven starts still stop and report.
2. Strict N7 (b): both off, 22 of 30, no false confidence.
3. Allow the retry drive too (c): 28 of 30, one false confidence (start 25, 15.5 cm). Needs a fix or a stricter check after the drive first (options from the read report: a stricter confidence test before handover; not measured).
4. The PROVISIONAL values: creep_max_m 1.0 m and creep_clearance_m 0.10 m. Keep, or set other values. Not measured in any variant beyond the one 0.03 m creep.

## Not done

- No push (rule: push only when a feature is complete and reviewed; the question above is open).
- No change to the lidar near-field stop or the belt values.
- The study was run once per variant (no repeats with other seeds).
