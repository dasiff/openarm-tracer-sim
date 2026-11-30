# Ramp fix, repeatable stance selection, drop logging, and the one-case diagnosis of the moved-layout drop (2026-11-30)

Branch `main`, local. Nothing pushed. Commits: `b5fac8a` (item 1), `1204947` (item 2a), `80698fd` (item 2c), `187dfcd` (item 3), and this report (item 5). Decision rows M353 (ramp fix), M354 (seed path), M355 (drop logging).

Written for: David (the ramp fix, the reproducibility of the stance search, and the cause of the moved-layout drop).

## Correction to the report of 2026-11-30 00:13

That report said that pinning the sampler seed did not reproduce the failing run's stance, and attributed the seeds the wrong way round. The failing run (log `data/logs/stance_select_moved_20261129_2301.log`) used sampler seed **650575485**. The rerun that passed used **4071112586**. The seed-pinning experiments were then run with the wrong seed. With the right seed, the stance reproduces (item 2 below). The statement "the seed is not the whole explanation" is withdrawn.

## Plain-language summary

- **Item 1, ramp fix (approved, committed).** The loop's "hold re-send" no longer restarts a ramp that is still in progress. With the bridge on (the default), the scripted held run and the policy-stream run are byte-identical to before the fix. With the sag layer off, `target_mode_test` passes all 16 checks; with it on (the default), 9 of 16 pass. The 7 failing checks come from the sag layer changing the held target on every tick, so a ramp runs toward a moving end point. That needs a decision from you (see below).
- **Item 2, repeatable stance selection.** The sampler's seed was not passed through the pipeline, so it could not be pinned. It can now. With the failing run's own seed, four selection-only runs chose the same stance as the failing run: (0.9738, 1.0785), pedestal 0.0775. Each run's seed is also written into its run record.
- **Item 3, drop logging.** A new trace tool records, every tick, the gripper command, the finger travel and forces, which bodies touch the beaker, the arm's contacts with the bench, hotplate and pedestal, the beaker's pose, the arm's joints, the hand position and the pedestal height. A held run gives the same first 14 columns as the earlier tool, byte for byte.
- **Item 4, one-case diagnosis.** The failing stance, forced in place of the sampler, drops the beaker. Two forced runs are byte-identical. The contrast stance at pedestal 0.133 passes. The cause: at the low pedestal, the arm cannot reach the place pose. It stalls with the beaker already on the hotplate and the gripper still closed. The recovery then retracts the arm, and the beaker tips in the grip and falls out. The gripper never opened.

## Item 1: the ramp fix

**Change.** In `src/control_loop.py`, the hold re-send is tagged `continue_ramp`. `apply_cmd` then keeps a ramp that is still in progress for an actuator, and starts a new one only when no ramp is running for that actuator. Real commands are unchanged.

**Checks.**

| check | result |
|---|---|
| bridge ON, scripted 30 Hz held run: every recorded array (`ctrl`, `basevel`, `gripforce`, `heldmass`, `hashes`, `initial_state`) | byte-identical to before the fix |
| bridge ON, policy-stream run (3 s, sag on): per-tick CSV and `ctrl` | byte-identical |
| `target_mode_test`, sag off | 16 of 16; the linear ramp error is 0 |
| `target_mode_test`, sag on (the default) | 9 of 16; the 7 failing ramp-shape checks differ by up to about 5e-4 rad and the end-value checks by a whole ramp |
| `command_bridge_test` | 21 of 21 |
| `cc_loop_tests`, `gripper_force_test`, `cc_mode_tests` | exit 0 |

**Decision needed (sag layer and ramps).** With the sag layer on, the sag correction changes the held target on every tick. A ramp started from the old value then runs toward a moving end point, so the 25-step line is not reproduced exactly. Options: (a) the sag correction is applied after the ramp, so the ramp runs toward the raw source target; (b) the sag correction is frozen during a ramp (the same freeze the sag layer already uses for held-mass ramps). This changes the output of every bridge-off run with the sag layer on. Not applied.

## Item 2: repeatable stance selection

**(a) Seed in the run record.** `src/episode_runner.py` writes `stance_search.sampler_seed` and `stance_search.full_check_seed_pin` into the recording's `meta.json`. Checked on a held run: `recording_meta.json` carries sampler seed 4071112586 and `full_check_seed_pin: null`. Commit `1204947`.

**(b) Why pinning seemed not to work.** The cause was my mistake (the wrong seed, see the correction above), not a process effect. Also checked, and ruled out for the candidate list:
- The `FullCheck` cache is per instance (`self.cache`), not on disk.
- The full check's random starts are seeded per check from the clock when `seed_pin` is `None`. Pinning the full check's seed did not change the stance (see d).
- The candidate list is fixed by the sampler seed before any full check runs (`iter_verified_stances`, `rng.choice` with the A9 weights, then the body-check gate).
- The stance-search logs, the pipeline and the dry run have no time budget that changes the answer; `sampler_max_draws` is a count.

**(c) Fix: a missing seed path.** `make_pipeline_task(stance_seed=...)` passes the seed to `apply_stance_selection(seed=...)`, which passes it to `iter_verified_stances`. The default is `None` (the clock), as before. Commit `80698fd`, decision row M354.

**(d) Check: the same pinned seed gives the same stance.** Four selection-only runs with sampler seed 650575485:

| run | full-check seed | chosen stance (x, y) | pedestal |
|---|---|---|---|
| P1 | clock | (0.9738, 1.0785) | 0.0775 |
| P2 | pinned 1 | (0.9738, 1.0785) | 0.0775 |
| P3 | pinned 1 | (0.9738, 1.0785) | 0.0775 |
| P4 | pinned 1 | (0.9738, 1.0785) | 0.0775 |

The failing run's candidate list is reproduced: candidate 1 at (0.9210, 1.1334) fails the full check, candidate 2 at (0.9647, 1.0815) fails it, candidate 3 at (0.9738, 1.0785) passes it and its dry run.

## Item 3: drop logging

`experiments/drop_trace.py`, commit `187dfcd`, decision row M355.

- **Byte check.** A held run (default layout, sampler seed 4071112586) written by the earlier tool and by the new one: the first 14 columns are byte-identical (after the line endings are normalised; the old file's last column carries `\r`, which `cut` exposes). `status` and `current` are still blank, and `F_fingers_N` is still 0, because they are kept as they were. The new columns are: `segment_status`, the normal and tangential force of each finger body, `beaker_touch` (every body touching the beaker, with its normal force), `arm_contacts` (the arm's groups against the bench, hotplate and pedestal), the left arm's joints `left_q1`–`left_q7`, `hand_tcp_x/y/z`, and `pedestal_m`. The last four were added after the byte check; they only append columns, but that was not re-checked.
- **Finding about the logging itself.** The fingertip geoms in the old `F_fingers_N` do not touch the beaker; the beaker is held by other geoms. `beaker_touch` shows which bodies do touch it.

## Item 4: the one-case diagnosis

**(a) Forced stance.** The failing run's stance (base position (0.9738250, 1.0785374), heading −2.3152418 rad, pedestal 0.0775375 m) was forced in place of the sampler by `drop_trace.py --force-stance`. It passed the body check, the full check and the dry run. Two runs: **PLAN_FAILED** at segment 4 (place), 14,343 ticks, both runs. The two trace files are **byte-identical**. So the drop reproduces, and it reproduces exactly as the original failing run did in tick count.

**An error in the first attempt.** The first forced runs did not force anything: the hook patched the wrong module, so the sampler ran instead. Those results (a success and a pedestal 0.133 run) are void. The hook now patches `src.edge_sampling`, and the logs show `[forced] full check PASS` and `[forced] dry run PASS`, with no sampler lines.

**(b) Timeline of the failing run** (segment 4 is the place; times in s; travel is the finger joint in mm; `Fn` is each finger's normal force in N; tilt in degrees; arm error is the largest joint tracking error in rad):

| time | event | key numbers |
|---|---|---|
| 62.2 | gripper closes on the beaker | command 0.000; travel 40.9 → 37.6 mm; `Fn` about 8 N per finger |
| 67.0–68.0 | lift | beaker z 0.960 → 1.031 m; tilt 2.0° at 67.0 |
| 69.7 | place segment starts (OVER, then DOWN) | arm error 0.08 |
| 70.0–72.5 | move over the hotplate | tilt 0.9–2.4°; arm error 0.08 → 0.14 |
| 74.0 | beaker meets the hotplate | z 1.028 m (hotplate top); hotplate force 1.3 N; arm error 0.13 |
| 74.0–81.4 | DOWN stalls | the hand stays about 3 mm above the contrast run's place height (1.095 against 1.092 m); the elbow is about 0.25 rad more bent (q4 1.00 against 0.75); arm error 0.12–0.13; gripper still closed |
| 81.44 | DOWN not reached after 9 s (6.7 mm and 1.1° short); the orchestrator retries and retracts the arm to its zombie pose with the gripper closed | — |
| 81.5–82.0 | **first tilt**: the beaker starts to rotate in the grip | tilt 0.02° → 1.18°; hotplate force 2.1 N; tangential force on finger A 0.2 → 1.5 N; normal forces unchanged (about 8 N) |
| 82.5–85.5 | the beaker tips in the closed grip | tilt 6.1° → 13.6° → 24.6° → 58.4° → 75.8°; hotplate force 2.5 → 3.2 N |
| 86.0–92 | beaker slides down and settles, still held | z 1.06 → 0.98 m; tilt 2–4°; gripper still closed |
| 91.9 | second attempt starts (DOWN again) | — |
| 94.5–97.0 | the beaker leaves the grip and falls | tilt 17.6° → 63° → 85° → 90°; hotplate force 3.2 → 3.9 N; travel 37.6 → 33.9 mm |
| 97.01 | drop monitor fires; the plan fails | "finger opening 33.9 mm, it held 37.6 mm"; the oracle says not held |

**Answers.**
- **Did the gripper open on command, or did the beaker slip?** The gripper never opened. Its command stayed closed (0.000) from 62.2 s to the failure. The travel falls from 37.6 to 33.9 mm only at 96–97 s, when the beaker is already lying at 90°: the fingers close further onto nothing as the beaker leaves. So the brief's "beaker moved out from between the fingers" is right, and the opening did not fall before an OPEN command: there was none.
- **What touched what, and when?** Beaker and hotplate touch from 74.0 s. The beaker is in contact with the two fingers throughout (about 8 N each). The arm's contacts with the bench, the hotplate and the pedestal are **zero** in both runs (none of the logged arm groups touches those surfaces). The hotplate force grows as the beaker tips onto its rim (1.3 → 3.9 N).
- **Tilt and fingertip forces at the start of the slip.** The tilt starts at 81.5–82.0 s, from 0.02° to 1.2°. The normal forces do not change. The tangential force on finger A rises from 0.2 to 1.5 N. The grip is not lost at that point; the beaker rotates in the closed fingers.
- **Arm pose.** At 75 s the hand is in the same place in both runs (1.095 m against 1.092 m; x and y within 3 mm). The joints differ: the elbow (q4) is 1.00 rad against 0.75 rad, shoulder yaw (q1) −0.72 against −0.71, the wrist (q7) 0.09 against −0.14 (0.23 rad apart), and the others within 0.05 rad. So at the low pedestal the arm reaches the same hand point with a more bent elbow, and it cannot follow the place target: the tracking error stays at 0.13 rad from 74 to 81 s, against 0.07 rad by 84 s in the contrast run. The likely reason is that the elbow is loaded close to its torque limit at this configuration. That is not measured; the trace has no torques.
- **The first wrong thing:** the place DOWN stalls at 74 s, with the arm unable to reach its waypoint (6.7 mm short) at the low pedestal. The gripper has no reason to open until DOWN completes, so the beaker stays gripped on the hotplate.
- **The second wrong thing (the one that starts the tip):** the recovery after the DOWN timeout retracts the arm while the gripper is still closed and the beaker is pressed on the hotplate. The beaker begins to rotate within 0.5 s of the retract.

**(c) Contrast.** The same base position and heading with pedestal 0.1333704 passes the full check and the dry run, and succeeds: SUCCESS, 12,708 ticks. The place DOWN completes, the gripper opens at about 77 s, and the beaker is released on the hotplate at z 1.028 m.

**(d)** The drop reproduces with the forced stance, so there is nothing left to explain by a difference between runs.

**(e) Conclusion, with the evidence.** The cause is the combination of the low pedestal (0.078 m) and the place recovery. At 0.078 m the stance's place pose needs a bent elbow that the arm cannot track (0.13 rad error), so the place DOWN stalls with the beaker on the hotplate. Because the gripper opens only after DOWN completes, the recovery then retracts the arm with the beaker still gripped and pressed on the hotplate, and the beaker tips out of the closed grip. The dry run and the full check both passed this stance, so the stance selection did not see the stall. The evidence for the stall: the arm error and the hand position (table above). The evidence for the recovery: the first tilt starts within 0.5 s of the retract. The evidence for "the stance selection misses it": the dry run passed.

**Proposed fixes (need David's decision):**
1. **Recovery:** when a place DOWN times out with the beaker on the hotplate, open the gripper (or hold position) before the retract. This changes what the orchestrator does after a failed place. **David's decision.**
2. **Stance checks:** the place's tracking under the simulated arm (not only the IK pose) should be part of the full check or the dry run; this stance would then be rejected. This changes which stances are accepted. **David's decision.**
3. **Pedestal:** prefer pedestal heights with a clear tracking margin at the place (the contrast's 0.133 m succeeds). Same as 2 in effect. **David's decision.**
4. Separately: the sag-layer question on ramps (item 1). **David's decision.**

## Test results

- Control-loop and bridge tests after the ramp fix: `command_bridge_test` 21 of 21; `cc_loop_tests`, `gripper_force_test`, `cc_mode_tests`: exit 0.
- `target_mode_test`: 16 of 16 with sag off; 9 of 16 with sag on (default).
- Byte checks: bridge-on held run and policy run identical; held-run old columns identical.

## What was NOT changed

- The sag layer, its configuration and the place pose are unchanged; the stance search's default (clock seed) and its checks are unchanged.
- The recovery and the stance checks are unchanged (only proposed).
- `target_mode_test` is unchanged, and it still fails 7 checks with the sag layer on.
- The pre-fix comparison of the forced stance (the drop with the old hold re-send) was attempted, and the command was denied. It is not done. So the drop is shown with the post-fix code only; whether the ramp fix changes the place stall has not been tested.
- Nothing was pushed.

## Technical block

- Ramp fix: `src/control_loop.py` (hold re-send `continue_ramp`; `apply_cmd` fresh mask), commit `b5fac8a`.
- Seed path: `src/mpvi_pipeline.py` (`make_pipeline_task(stance_seed=...)`), `src/stance_select.py` (`apply_stance_selection(seed=...)`), commit `80698fd`.
- Run record: `src/episode_runner.py` (`record_meta["stance_search"]`), commit `1204947`.
- Drop tool: `experiments/drop_trace.py`, commit `187dfcd`.
- Decision rows: M353 (ramp), M354 (seed path), M355 (drop logging), in `docs/mpvi_decisions.md`.
- Outputs (scratchpad, outside the repo): `scratchpad/fix/cmp2/forced_fail_1` and `forced_fail_2` (byte-identical traces, 14,343 ticks, no pose columns), `scratchpad/fix/cmp2/contrast` (12,708 ticks), `scratchpad/fix/cmp3/forced_fail` and `contrast` (with pose columns), `scratchpad/fix/cmp/old_default.csv` and `cmp/new_default/` (the byte check), `scratchpad/fix/probe/P1–P4.json` (repeatability).
- Ramp captures: `scratchpad/fix/base_scripted`, `fix_scripted`, `base_policy`, `fix_policy`.
