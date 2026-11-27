# Sag rule switch and head-to-head, measure vs nudge (SF-139, 2026-11-27)

Branch `safety-filter`, worktree `openarm-tracer-sim-sf-d`. Switch commit `0d0af52`. Runs under `data/logs/h2h_20261126/` (git-ignored). One MuJoCo process at a time. Nothing pushed. No production default changed: David chooses the default.

Written for: David (the head-to-head before choosing the default).

## Plain-language summary

**Status.** The switch is built and verified. All runs in the head-to-head finished. Two tables are NOT valid yet and are marked below: item 1 (teleop, the pause detection does not find the pauses under the correction on) and item 4 (move and stop, the stop detection does not match the joint motion). Those two need a fix before anyone reads their numbers.

**Where the measure rule holds up better.**
- Blocked arm (unreachable target, 10 s): the measure rule's correction grows to 16.8 mm / 49 mrad and overshoots 23 mm after release, for 5.5 s. The nudge rule reaches the 40 mm / 100 mrad clip within the 10 s hold, and after release it overshoots 49.7 mm for 1.2 s, with 5 clip ticks after release.
- Bridge off (policy B and D): the nudge rule reaches the clip (B: 38 mm and 77 clip ticks; D: 40 mm and 3295 clip ticks). The measure rule stays inside the clip for B and reaches it for D (596 ticks).
- Timing: the nudge layer costs about 0.22 ms mean and 0.74 ms p99 per call, against 0.17 ms and 0.55 ms for measure. Both are far below a control tick.

**Where the nudge rule holds up better or at least as well.**
- Five poses with the mass error, 2 s after each stop: nudge is at or below measure on 4 of 5 poses (0.2 to 0.65 mm against 1.1 to 2.7 mm). At the home pose, 1 s after the stop, nudge is worse: 11.1 mm against 2.4 mm for both measure and no correction. Nudge also drives the home-pose correction to the 40 mm clip (9 ticks).
- Zero-mean held-still control: both stay bounded (nudge 7.8 mm / 22 mrad, measure 1.3 mm / 3.8 mrad).

**Surprises.**
- Correction off fails the held run even on normal physics (PLAN_FAILED at the pick, both physics cases). Both rules succeed. So the correction is needed for the held run at all, not only under the mass error.
- Under the unreachable target the measure rule also keeps growing in the last 2 s of the hold (growth flag True), so it is not bounded either. The nudge rule's growth flag is False only because it has already sat at the clip.
- The release overshoot is the main difference between the rules in the blocked arm: nudge 49.7 mm against measure 23.0 mm, and the nudge rule's overshoot lasts 1.2 s against 5.5 s for measure.
- In the held run, the nudge rule's weighed mass is 0.1118 kg against 0.1250 kg for measure (normal physics). With the mass error: off 0.1329, nudge 0.1250, measure 0.1274 kg. The weighing reads the correction, so the correction changes the weight estimate. This is worth a look before either rule is chosen.

**Tests.** Under both rules the sag-feedback, command-bridge, bridge-clamp, bridge-shrink, source-view and all 18 safety-filter tests exit 0. `held_mass_ramp_test` exits 1 under BOTH rules: it imports `_sag_trim_step`, which the stage-2 change (6de6b4c) removed from `src/sag_layer.py`. This predates the switch and is not fixed here. `sag_layer_test`, `sag_relax_test` and `sag_solver_free_test` read the measure rule's `est` and time constant T. They now print SKIP and exit 0 under nudge (measure-only); under measure they pass as before.

**Verification (bit-identical).** Measure policy B seed 1 (CSV and joints CSV), held normal and held perturbed: byte-identical to the pre-switch runs. Nudge policy B seed 1: byte-identical to the test-only run of report 20261125_1724.

## What is not finished

1. **Item 1, teleop: not valid.** The stop detection used the reference (under the correction on, the reference keeps moving, so no stops were found) and then the source target (it has NaN ticks, so no stops either). The earlier analysis measured the pause through the out-of-view ticks, where the logged error is NaN. The table below shows n/a for the nudge and measure columns. The correction columns (largest correction, clip ticks) are still usable.
2. **Item 4, move and stop: not valid.** The schedule's stop times do not match the joint motion (the arm holds still from about 5.5 s to 7.0 s, while the schedule says 7.6 s). Using the joint speed to find stops gives a spurious stop during a move, so the post-stop errors are not reliable. The stage-2 move analysis (`experiments/stage2_teleop_offset_analysis.py moves`) would give the reference numbers, but the attempt to run it on a folder layout was refused by the Bash permission check, so it has not been run.
3. **Held run, hand error against the plan for 5 s after release.** The window covers the whole move to HOME, so the value is the travel error, not the tracking error. It is about 85 mm for both rules and does not separate them. Use the correction points and the outcome instead.
4. **Robustness note.** `climb_perturb_diag.py` writes its log inside an exit hook. A failed save still gives exit 0 (the first nudge move runs had no `calls.npz` and still exited 0). The nudge rule's logging was fixed (`last_hand_error`, logging only; `move.npz` of the rerun is byte-identical to the first try) and those runs were redone.

## Method notes

- Held run: `data/logs/replay_check_20261125/weigh_wrapper.py` around `experiments/climb_perturb_diag.py run` with `data/logs/gap_held_shim.py --liquid 0.100`, as in report 20261125_1659. The four points come from `liftoff_ticks.csv`: the first WEIGH tick, the first "pick: UP" tick (weighed mass = `mass_kg` there), the first "place: OPEN" tick (before the ramp-out), and the first "place: LIFT" tick (at release). The per-tick `C_p` and `C_r` are the hand-space corrections.
- Blocked arm: `experiments/sag_blocked_arm.py`. A 1.5 s warm-up settles both arms and the free base; the settled left pose is the test's home. Hold: left arm pinned, bridge emulated, unreachable target = home + 0.01 rad on joint 3 (or zero-mean sweep of joints 1 and 2 for the control). Release: arm free, physics on.
- Five poses: `experiments/climb_perturb_diag.py static --rule ... --correction ...`, with the mass error (its default). Hand error = target pad minus settled pad, 1 s and 2 s after each stop.
- Bridge off: `experiments/policy_stream_test.py --bridge off --perturb on --hold-s 6 --seconds 30`, seed 1.
- Timing: `experiments/sag_timing_probe.py` wrapping the policy B seed 1 stream (mass error, 6 s hold).

## Tables

Items 1 and 4 are excluded here until they are fixed (see above). Full tables: `data/logs/h2h_20261126/tables.md`, generated by `experiments/sag_rule_h2h_tables.py`.

### 2. Held run, normal physics (bridge on), off / nudge / measure

| | off | nudge | measure |
|---|---|---|---|
| outcome | PLAN_FAILED | SUCCESS | SUCCESS |
| weighed mass (kg) | n/a | 0.1118 | 0.1250 |
| correction, before weighing | n/a | n/a | n/a |
| correction, end of weighing | n/a | t 64.92 s, |C_p| 7.47 mm, |C_r| 26.29 mrad | t 64.67 s, |C_p| 4.19 mm, |C_r| 19.54 mrad |
| correction, before ramp-out | n/a | t 71.67 s, |C_p| 6.80 mm, |C_r| 27.83 mrad | t 74.09 s, |C_p| 6.11 mm, |C_r| 21.79 mrad |
| correction, at release | n/a | t 73.07 s, |C_p| 6.57 mm, |C_r| 27.04 mrad | t 75.49 s, |C_p| 6.08 mm, |C_r| 21.70 mrad |
| largest correction, |C_p| (mm) / |C_r| (mrad) | 0.00 / 0.00 | 10.51 / 38.28 | 7.72 / 25.86 |
| clip ticks | 0 | 0 | 0 |
| hand error vs plan, 5 s after release: mean / max (mm) | n/a | 85.13 / 239.51 | 85.44 / 242.74 |

### 2. Held run, deliberate mass error (bridge on), off / nudge / measure

| | off | nudge | measure |
|---|---|---|---|
| outcome | PLAN_FAILED | SUCCESS | SUCCESS |
| weighed mass (kg) | 0.1329 | 0.1250 | 0.1274 |
| correction, before weighing | n/a | n/a | n/a |
| correction, end of weighing | t 64.72 s, |C_p| 0.00 mm, |C_r| 0.00 mrad | t 65.21 s, |C_p| 5.95 mm, |C_r| 25.25 mrad | t 64.67 s, |C_p| 1.68 mm, |C_r| 19.07 mrad |
| correction, before ramp-out | n/a | t 71.96 s, |C_p| 8.28 mm, |C_r| 28.91 mrad | t 73.74 s, |C_p| 10.19 mm, |C_r| 30.13 mrad |
| correction, at release | n/a | t 73.36 s, |C_p| 8.12 mm, |C_r| 28.36 mrad | t 75.14 s, |C_p| 10.16 mm, |C_r| 30.04 mrad |
| largest correction, |C_p| (mm) / |C_r| (mrad) | 0.00 / 0.00 | 13.28 / 42.52 | 11.22 / 32.67 |
| clip ticks | 0 | 0 | 0 |
| hand error vs plan, 5 s after release: mean / max (mm) | n/a | 84.98 / 239.57 | 85.35 / 242.43 |

### 3. Blocked arm: held still with the unreachable target (10 s), then released (10 s); zero-mean control (10 s held)

| | off | nudge | measure |
|---|---|---|---|
| unreachable: |C_p| at end of hold (mm) | 0.00 | 40.00 | 16.81 |
| unreachable: |C_r| at end of hold (mrad) | 0.00 | 100.00 | 48.80 |
| unreachable: largest |C_p| during hold (mm) | 0.00 | 40.00 | 16.81 |
| unreachable: grows in the last 2 s of the hold | False | False | True |
| unreachable: clip ticks during hold | 0 | 672 | 0 |
| release: target move (mm) | 3.43 | 3.30 | 3.36 |
| release: overshoot past the target (mm) | 0.62 | 49.69 | 23.01 |
| release: time more than 1 mm past the target (s) | 0.00 | 1.20 | 5.45 |
| release: largest hand error (mm) | 3.43 | 49.72 | 23.02 |
| release: largest |C_p| after release (mm) | 0.00 | 40.00 | 16.85 |
| release: clip ticks | 0 | 5 | 0 |
| zero-mean control: largest |C_p| (mm) / |C_r| (mrad) | 0.00 / 0.00 | 7.78 / 22.49 | 1.32 / 3.81 |
| zero-mean control: grows in the last 2 s | False | False | False |

### 5. Five poses with the mass error (static holds): hand error 1 s and 2 s after each stop (mm)

| pose | 1 s: off | 1 s: nudge | 1 s: measure | 2 s: off | 2 s: nudge | 2 s: measure |
|---|---|---|---|---|---|---|
| home | 2.42 | 11.15 | 2.42 | 2.73 | 2.00 | 2.73 |
| pick (held run tick 9300) | 1.91 | 1.53 | 1.91 | 1.37 | 0.58 | 1.37 |
| policy B path t=7.4 s | 3.36 | 7.27 | 3.36 | 2.91 | 0.20 | 2.91 |
| policy B path t=13.4 s | 2.44 | 3.60 | 2.44 | 2.22 | 0.52 | 2.22 |
| policy B path t=21.4 s | 1.91 | 0.61 | 1.91 | 1.06 | 0.65 | 1.06 |
| peak |C_p| over the holds (mm) | 6.60 | 40.00 | 6.60 | | | |
| ticks at the 40 mm clip | 0 | 9 | 0 | | | |

### 6. Bridge OFF, report only: policy B and D, seed 1, mass error, 6 s hold (no off column: correction off is not part of this item)

| | B nudge | B measure | D nudge | D measure |
|---|---|---|---|---|
| largest |C_p| (mm) | 38.41 | 6.78 | 40.00 | 40.00 |
| largest |C_r| (mrad) | 100.00 | 20.92 | 100.00 | 100.00 |
| clip ticks (40 mm or 100 mrad) | 77 | 0 | 3295 | 596 |
| hand error, last 2 s (mm) | 0.17 | 0.12 | 0.25 | 1.42 |

### 7. Timing per tick (policy B seed 1, mass error, 6 s hold; the probe wraps the layer and the bridge, ms per call)

| | off | nudge | measure |
|---|---|---|---|
| sag layer, mean (ms) | 0.0020 | 0.2249 | 0.1709 |
| sag layer, 99th percentile (ms) | 0.0065 | 0.7447 | 0.5482 |
| sag layer, calls | 5214 | 5214 | 5214 |
| bridge, mean (ms) | 0.0375 | 0.0382 | 0.0436 |
| bridge, 99th percentile (ms) | 0.2567 | 0.2838 | 0.2740 |

