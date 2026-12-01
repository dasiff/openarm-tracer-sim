# gripper_force_test, loop B: what moves the left finger-pad height, relax on and off

Date 2026-12-01. Diagnosis only: no change to src/ or to any test. Per-tick logger: `scratch/4d5f/gf_pause/gf_pad.py` (outside the repo, patches classes at run time). Two runs of experiments/gripper_force_test.py unchanged, one at a time: `GF_RELAX=on` (log `data/logs/gf_pad_on_20261201_2024.log`, exit 1: 23 of 24 checks, the known failure) and `GF_RELAX=off` (log `data/logs/gf_pad_off_20261201_2024.log`, exit 0: 34 of 34). Per-tick CSVs in `scratch/4d5f/gf_pad/on` and `.../off`. Nothing pushed.

## Correction to report 20261201_2030

Report 20261201_2030 says the weigh rise dips from 0.328 to 0.177 mm during the lift search with the relax on, and that this dip delays the lift-off. That is wrong. The value 0.328 is the stale rise from the earlier weigh of the same loop: the lift helper's rise field is only refreshed from the second lift tick. The real rise during the lift search is −0.03 mm at 59.5 s and −0.05 mm at 59.8 s, rising to +0.32 mm at 62.0 s. The dip does not exist. The other conclusions of that report still hold: the lift-off delay, the mass-ramp arithmetic (0.5 N/s, 0.051 kg/s) and the sampling window inside the weigh hold.

## Method

Left arm, one row per control tick, filled at the tick's first physics step (the tick's target as sent):
- pad_z: world height of the finger-pad point (the weigh helper's pad point).
- tau: the raw joint target sent to the servos (the loop's `tau_cmd`, before the gravity feedforward).
- ctrl: data.ctrl after the gravity feedforward (the motor target). This is about 66 mm above the measured pad, the feedforward offset, so it is not a tracking error and it is not used below.
- dz_tau = 1000 · J_z · (tau − measured): the raw target's height above the measured pad, mm. J_z is the pad height's sensitivity to the left joints at that tick (the Jacobian of the tcp body at the pad point).
- dz_sag = 1000 · J_z · (sag output − sag input): the sag correction's effect on height, mm.
- Stage targets (src, relax, sag in/out) are recorded where they occur. They are blank on ticks with no command.

The target height is the pad height plus dz_tau. Between two ticks, Δpad = Δtarget − Δgap, where gap = dz_tau.

## Side-by-side timeline, 57.5 to 62.5 s (absolute, mm)

Pad is the finger-pad height. "tgt−pad" is dz_tau, the raw target above the measured pad. "sag" is the sag correction's height. "rise" is the weigh helper's rise above its lift-off base; the base is 1006.870 (relax on) and 1007.696 (relax off), and the values are only valid while the weigh is in the lift state.

| t (s) | Relax ON pad | tgt−pad | sag | rise | Relax OFF pad | tgt−pad | sag | rise |
|---|---|---|---|---|---|---|---|---|
| 57.50 | 1006.664 | +3.206 | +0.018 | (stale) | 1006.664 | +3.206 | +0.018 | (stale) |
| 58.00 | 1006.839 | −0.181 | +0.013 | (stale) | 1007.194 | +2.757 | +0.115 | (stale) |
| 58.50 | 1006.835 | −0.223 | −0.033 | (stale) | 1007.489 | +3.079 | +0.730 | (stale) |
| 58.75 | 1006.945 | −0.367 | −0.068 | (stale) | 1007.736 | +3.101 | +0.997 | (stale) |
| 59.00 | 1006.904 | −0.360 | −0.100 | (stale) | 1007.715 | +3.374 | +1.249 | (stale) |
| 59.25 | 1006.868 | −0.353 | −0.129 | (stale) | 1007.696 | +3.655 | +1.511 | (stale) |
| 59.50 | 1006.837 | −0.325 | −0.132 | −0.033 | 1007.699 | +3.692 | +1.539 | +0.002 |
| 60.00 | 1006.823 | −0.312 | −0.132 | −0.046 | 1007.763 | +3.628 | +1.539 | +0.067 |
| 60.50 | 1006.885 | −0.374 | −0.132 | +0.016 | 1007.897 | +3.494 | +1.539 | +0.201 |
| 61.00 | 1006.984 | −0.472 | −0.132 | +0.114 | 1008.273 | (lift-off at 60.69 s: weigh released) | +1.539 | (idle) |
| 61.50 | 1007.045 | −0.534 | −0.132 | +0.175 | 1008.373 | +3.019 | +1.539 | (idle) |
| 62.00 | 1007.185 | −0.675 | −0.132 | +0.316 (lift-off) | 1008.360 | +3.032 | +1.539 | (idle) |
| 62.50 | 1007.283 | −0.772 | −0.132 | (idle) | 1008.292 | +3.101 | +1.539 | (idle) |

Weigh states, relax state and stage are as in report 20261201_2030 (relax on: relax 57.54–58.54 s, weigh hold 58.65–62.01 s; relax off: weigh hold 58.65–60.69 s).

## What moves the pad, with the numbers

**1. The premise is not in the data.** During the lift search (59.28–62.0 s) the relax-on pad does not fall 0.15 mm. It is 1006.868 at 59.25 s, reaches its low point of 1006.823 at 60.0 s (−0.045 mm) and then rises. The only fall of about 0.15 mm in the relax-on run is from its peak at 58.75 s (1006.945) to 60.0 s (1006.823), which is −0.12 mm, and most of that happens before the lift search starts.

**2. The fall before the lift (58.75 to 59.75 s, relax on): −0.123 mm of pad height.** The decomposition gives:
- target height: −0.067 mm (tgt−pad goes from −0.367 to −0.311 mm, so Δtarget = Δpad + Δgap = −0.123 + 0.056). Of this, the sag correction accounts for −0.064 mm (from −0.068 to −0.132 mm). The raw target itself moves only −0.003 mm.
- gap: the measured pad sinks by −0.056 mm relative to its raw target (tgt−pad grows by +0.056 mm).

So the sag correction is the main part of the target change, and the servo gap is the other part. Neither is caused by the lift itself, since the sag correction reaches its final value at 59.25 s, before the weigh's lift starts at 59.28 s.

**3. At the relax end (58.5 to 58.75 s, relax on) the pad rises 0.110 mm.** Δtarget = −0.034 mm (the sag correction goes from −0.033 to −0.068 mm), and the gap changes by −0.144 mm, so the pad moves up relative to the raw target. The relax-off run shows no such gap change in the same window (its gap moves +0.022 mm while its sag correction rises by +0.27 mm). So the gap change at the relax end is specific to the relax-on run. Its cause is not established: the candidates are the gripper closing (fingers 43.9 to 38.2 mm at 58.55 to 58.64 s) and the source's first command after the relax end.

**4. During the lift search itself (59.5 to 60.5 s), the target is flat and the gap does the moving.** In both runs the raw target height is almost constant during the lift (relax on: Δtarget ≈ 0 mm; relax off: Δtarget ≈ 0 mm, its sag correction is flat at 1.539 mm). The pad rises because the measured pad moves relative to the target:
- relax on: gap changes by −0.049 mm, pad +0.048 mm in 59.5 to 60.5 s;
- relax off: gap changes by −0.198 mm, pad +0.198 mm in the same window.

The mass ramp is the same in both runs. The gap responds about four times more in relax off. The cause of that difference is not established. The sag correction is not the cause, because it is flat during the lift in both runs. The most likely cause is the held-mass feedforward state at the relax end, but the logs have no feedforward value per tick to show it.

**5. The sag correction is the largest difference between the runs.** The relax removes the trim it had built up at release: at 58.75 s the trim is −0.068 mm (on) and +0.997 mm (off). Over the next 1 s the relax-off trim rises to +1.539 mm; the relax-on trim settles at −0.132 mm. With relax on, the target height is therefore about 4.9 mm below its relax-off value during the lift (1006.51 mm against 1011.39 mm at 59.5 s: pad plus tgt−pad, −0.33 mm against +3.69 mm above the pad), while the pad itself is 0.86 mm lower (1006.84 against 1007.70 mm).

## Answer to the question

- The pad does not fall 0.15 mm during the lift search with relax on. The lift search moves the pad by −0.05 mm at most, then it rises, and the rise crosses 0.3 mm at 62.0 s.
- The fall that does occur (−0.12 mm, 58.75 to 59.75 s) is about half target and half gap. The target part is mostly the sag correction (−0.064 mm of −0.067 mm). The gap part (−0.056 mm) is the measured pad sinking below its raw target. That pair is the pattern of the sag correction settling after the relax ends, with the servo gap following it.
- Of the three candidates in the question: (a) the arm target change when the relax ends is small: the raw target height moves −0.03 mm at the relax end and −0.07 mm from 58.75 to 59.75 s; (b) the sag correction is the largest single term, moving the target by −0.13 mm by 59.25 s with the relax on, against +1.54 mm with it off; (c) something else: the gap change at the relax end (−0.144 mm, relax on only) and the slower gap response during the lift (−0.05 mm against −0.20 mm in 1 s). Those two are not explained by the logged quantities.

## Not established

- Why the sag correction goes to −0.13 mm with the relax on but to +1.54 mm with it off. The sag layer holds its trim while the command stands still, and the relaxed command stands still; the logs do not show the layer's internal state, so this is a reading of the numbers, not a proof.
- Why the gap moves 0.144 mm at the relax end, and why the gap responds four times less to the same mass ramp with the relax on. The logs have no gravity or held-mass feedforward per tick. A next run would add those values (the feedforward offset `ff_off`, the held-mass estimate, and the source's commands per tick) to the same wrapper.
- The true beaker mass. Both weighed estimates (0.135 and 0.068 kg) are the ramp value at lift-off, not a measurement.

## Commits

- 3b5d113: progress entry before the runs.
- This report (committed with the correction to 20261201_2030).
