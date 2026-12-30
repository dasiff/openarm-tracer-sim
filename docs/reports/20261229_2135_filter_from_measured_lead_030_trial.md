# Trial 2: the filter starts from the measured joints, command may lead by 30 mrad (rows M1093, M1094)

Written 2026-12-29, 9:35 pm EST, on branch hotplate-camera. No push, no merge. Seed 2 once with the switch on and the 30 mrad lead: tag m17 (data/m7/m17_seed2, recording run_20261230_022059.npz). Two earlier attempts at the same run are not usable: m14 hung at sim time 69 s and was lost (its ARMS data are identical to m17's, see below); m15 was aborted at 1.4 s after a 40 minute stall of the process (no data). Compared with m12 (switch off) and m13 (3.33 mrad step).

## Plain summary

**The 30 mrad lead did not make the arm fast enough.** David's number is built as a setting (`filter_from_measured_lead_rad`, 0.030 rad, used only with `filter_from_measured` on; default off, row M1093): the command may lead each joint's measured angle by up to 30 mrad and the filter checks that whole distance from the measured pose. With it on:

- **First arm move (ARMS): not in its normal time.** It took 28.5 s (1.5 to 30.0 s), against 10.2 s with the switch off (and a 30 s limit, which it met with 1.4 s to spare; m13's 3.33 mrad step missed it).
- **The pick failed, so DOWN of the place and the place were never reached.** The first pick move (OVER, planned 2.3 s) was "not reached after 13.0 s: 115.2 mm and 6.3 deg from the waypoint"; the recovery move BACK also timed out (62.6 mm, 13.2 deg after 15.5 s); the pick failed after 2 tries, segment 3 (the place) was skipped, and the run ended at 115.2 s as FAILURE (place offset 200 mm = nothing placed). The beaker never left the bench.
- **Link 6 never came near the hotplate** (true distance at least 226.8 mm all run), so there is no link 6 gap or DOWN to compare with m12.

**Why: the 30 mrad is not the limit that binds.** The speed limits of the braking layer (hand speed cap 0.2 m/s; 0.04 m/s inside a surface's danger zone) work by taking a small step per tick: speed times the tick (0.04 m/s x 6.7 ms = 0.27 mm, about 0.6 mrad). With the switch off that step is added to the last COMMAND, so the command moves at the limit speed and the arm follows it. With the switch on the step is added to the MEASURED pose each tick, so the command is never more than that tiny step ahead of the arm, and the arm (which covers a lead in about 60 ms) moves at about the step divided by 60 ms. Measured: in ARMS the braking layer's own profile says 0.20 m/s (the cap) but the arm moved at 0.099 rad/s (the 30 mrad was never used: the largest lead sent was 15 mrad); in the pick OVER the profile says 0.04 m/s and the arm moved at 0.0094 rad/s with a median lead of 0.6 mrad. So starting the braking layer from the measured pose throttles every speed limit to roughly a quarter to a half of what it states, and much more for the slow 0.04 m/s zones. The clip to 30 mrad only comes into play when the braking layer does not limit.

**Elsewhere in the run (new pushes and shortened steps).** No HOLD at all. In ARMS: 247 KONG_PUSH ticks on the right palm against the torso (none with the switch off) and 1028 STEP_SHORTENED on the head bracket plate against left link 1 (136 with the switch off), both because the arm spends 28 s instead of 10 s near those margins. During the failed-pick recovery 814 STEP_SHORTENED ticks on the eagle camera body against left link 1.

## Results (m17 against m12 and m13)

| | m12 (off) | m13 (3.33 mrad step) | m17 (30 mrad lead) |
|---|---|---|---|
| ARMS move | 10.2 s | timed out at 30 s | 28.5 s (limit 30 s) |
| ARMS: arm speed, median max-joint | 0.232 rad/s | 0.056 rad/s | 0.099 rad/s |
| ARMS: braking profile hand speed (median) | 0.036 m/s | not read | 0.200 m/s (the cap) |
| ARMS: largest lead sent over the measured arm | 0.137 rad (command ahead) | 3.3 mrad | 15.0 mrad |
| pick OVER: arm speed, median | 0.207 rad/s | not reached | 0.0094 rad/s (profile 0.040 m/s) |
| outcome | FAILURE at the place (119.74 mm) | PLAN_FAILED in ARMS | FAILURE in the pick (OVER and BACK not reached) |
| DOWN / place reached | DOWN 85.1 to 89.1 s | no | no |
| filter status, whole run | PASS 4063, STEP_SHORTENED 1026, KONG_PUSH 3646 | PASS 4500 | PASS 8606, STEP_SHORTENED 1842, KONG_PUSH 253, HOLD 0 |
| link 6 gap / true distance | 17.4 / 89.3 mm (DOWN) | never near | never near (true at least 226.8 mm) |
| contact with hotplate | 45.4 N peak | none | none (hotplate moved 0.0 mm) |
| contact with bench | beaker resting 3.81 N | 0.6 N | 0.6 N (beaker's own weight; never lifted) |

The ARMS rows of m17 equal those of m14 (PASS/KONG_PUSH/STEP_SHORTENED 253 and 1028, lead median 0.0059 and max 0.0150, speed 0.099): the run is repeatable and m14's partial data are the same measurement.

## Tests

safety_filter_step_limit_test (switch off): exit 0, 24 checks, peak 2.74 GB, log data/logs/m1093_step_limit_test_0021.log. Not run with the switch on (no such test exists).

The m17 run used the code of commit 69b76bda (M1093); the later forearm change (M1095) was switched off for it inside my throwaway observer (it sets the forearm list back to the old one), so the lead trial is not mixed with the forearm change.

## Needs a decision (David)

1. **The braking layer and the measured start conflict.** Starting the braking layer from the measured pose throttles every speed it enforces (the 0.2 m/s cap, the 0.04 m/s zone limit, the S-curve), whatever the lead number. Options (none built; each is a design choice): (a) start only the filter's CHECK from the measured pose (candidate = measured + up to 30 mrad), but keep the braking layer's step added to the last command sent, as now; (b) add the braking step to the measured pose but let the lead be the 30 mrad whenever the braking layer's step is shorter (this makes the 30 mrad the limit, so the speed limits would be set by the lead, not by the profile); (c) leave the switch off and keep the 10 mm + 3 sd margin rule as it is.
2. The failing speed check and the speed-limit problem are left as they are.

## Taste and design decisions I made (options considered)

1. The lead is NOT scaled by the ticks since the last call (David: "up to 30 mrad per joint"); alternative: the old per-tick multiplier.
2. With the switch on, `presend_step_limit` has no effect on the clip (the lead replaces it); alternative: take the smaller of the two.
3. Setting name `filter_from_measured_lead_rad`, in SAFETY_FILTER_PLUGIN_CFG next to the switch (alternative: the BRAKING dict).
4. The bridge-off/replay gap of M1091 is gone in this mode (the lead applies whatever the bridge does).
5. The m14 hang and m15 abort were rerun once as m17 under the same code (not a new design choice; the forearm change was switched off in the observer so it does not mix in).

## Files

Code: commit 69b76bda (src/safety_filter_plugin.py, src/task_config.py, row M1093). Scripts: docs/reports/20261228_build_task2_data/phase_status.py, cmp_m12_m13.py, read_parts.py.
