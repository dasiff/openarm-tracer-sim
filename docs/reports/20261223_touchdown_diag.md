# Touchdown diagnostic: what accounts for the 4 to 9 mm touchdown error (seeds 1-3)

Written for: David. Read-only study: no change in src/, tests or config. Merge (Part 1) was NOT made, so the runs are on `postplace-fix` (25f0b662, has the clock fix), not on a merged main.
Runs: the place-drop report's pipeline runs (experiments/pipeline_pick_place_run.py --seed N --perception --sighting-log), logging only through ~/scratch/touchdown_diag/td_run.py, every 2nd simulator step from 55 s. All three reproduce the earlier summaries exactly (place_offset_mm 8.74 / 3.56 / 4.19; SUCCESS).
Analysis: ~/scratch/touchdown_diag/analyze_td2.py (identity beaker - plate = (pad - T) + (T - plate - o) checked on every row it is used; residual 0). Numbers in mm, (x, y), norm in bars.

## 1. Where the sag trims come from (file and line, branch postplace-fix)
- Learned during the run, not saved. `src/sag_layer.py:120` `self.est = np.zeros(7)` (each run starts at zero; no file is loaded anywhere; the layer is built per run at `src/control_loop.py:713`).
- Updated at `src/sag_layer.py:217`: `est += dt/T * (predicted - measured - est)`, T = 2 s (`task_config.py:861` measure_T_s). Skipped while a held-mass ramp runs (line 207), while the open catch holds (209), while the bridge suspends the arm (203). It keeps learning through the whole DOWN, up to the landing tick (est last changed 0.011 s before landing on all seeds).
- Applied at lines 246-247 (`dq = scale * est`, `cmd = q_src + dq`; clip 40 mm / 0.1 rad); the hand-space equivalent is `self.C["p"]` (line 255). The vertical trim is the z part of the same C_p (no separate learned value). At 55 s (the handoff) seed 1 already holds a trim of (-0.9, +2.0, -1.6) mm, learned while driving.

## 2. Sag trim just before touchdown and over the landing ramp (hand space, mm)
| seed | C_p x,y at -0.05 s | change over the landing ramp (true +0.30 s minus -0.05 s; corrected after review) | z at -0.05 s |
|---|---|---|---|
| 1 | (0.47, -0.42) | (-0.01, +0.08) | -2.8 |
| 2 | (-1.39, +1.30) | (0.00, 0.00) | -2.3 |
| 3 | (0.16, +0.86) | (-0.01, +0.06) | -2.6 |
(The first version of this table used rows 1 s later: the analysis script drops rows that have no reference, so its '+0.30 s' was +1.0 s. The 'final +0.5 s' beaker position in section 3 is likewise at +1.0 s; the beaker had settled, values agree.)
The trim does not move at landing (the estimate keeps its value during the ramp). It was +19 mm in z before the clock fix (earlier report); now -2 to -3 mm.

## 3. The split (identity: beaker - plate = (pad - T) + (T - plate - o); o = pad - beaker, true; plate centre true, scoring only)
T = the DOWN target = the OVER move's final commanded pad position (checked equal to the DOWN reference during the creep).
pad - T = IK/source (pad at the source's command q_in, minus T) + sag trim (pad at q_out minus pad at q_in, exact forward kinematics) + servo/load (true pad minus pad at q_out).
T - plate - o = in-hand shift during the carry (T - plate - o at the end of OVER; at plan time T - plate equals the turned true in-hand offset exactly, so this term is NOT an estimation error: it is how much the beaker moved in the fingers during OVER, including the turn) + in-hand shift during DOWN (o at the end of OVER minus o now).
Two moments are shown because the beaker touches the plate well before the controller declares landing: FIRST CONTACT (beaker bottom < 1 mm above the plate top) and PRE-HOLD (0.01 s before the landing tick; the landing tick itself replaces the target by the measured hand, so its "target" is not meaningful).

| seed | moment | beaker - plate | hand error (pad - T) | = IK/source | + sag trim | + servo/load | target error | = in-hand shift during the carry (OVER) | + in-hand shift during DOWN |
|---|---|---|---|---|---|---|---|---|---|
| 1 | first contact (-0.60 s) | (12.62, -1.11) 12.67 | (10.03, -1.94) 10.21 | (8.75, -1.58) | (0.45, -0.86) | (0.83, 0.50) | (2.59, 0.83) 2.72 | (1.89, 0.53) | (0.70, 0.30) |
| 1 | pre-hold (-0.01 s) | (9.11, -1.10) 9.18 | (3.30, -2.45) 4.11 | (3.92, -0.13) | (0.56, -0.33) | (-1.18, -1.99) | (5.81, 1.35) 5.96 | (1.89, 0.53) | (3.92, 0.81) |
| 1 | final (+0.5 s) | (8.68, -1.04) 8.74 | | | | | | | |
| 2 | first contact (-0.29 s) | (1.31, 3.57) 3.80 | (0.83, 2.52) 2.65 | (1.11, 2.49) | (-1.42, 1.29) | (1.14, -1.26) | (0.48, 1.05) 1.15 | (-0.03, 1.32) | (0.51, -0.27) |
| 2 | pre-hold | (1.28, 3.32) 3.55 | (0.80, 2.36) 2.49 | (1.04, 2.42) | (-1.39, 1.31) | (1.14, -1.38) | (0.48, 0.96) 1.07 | (-0.03, 1.32) | (0.52, -0.36) |
| 2 | final | (1.24, 3.34) 3.56 | | | | | | | |
| 3 | first contact (-0.33 s) | (3.97, -2.14) 4.51 | (2.37, -2.70) 3.59 | (1.00, 0.44) | (0.26, 0.46) | (1.10, -3.59) | (1.60, 0.56) 1.69 | (0.28, 0.69) | (1.32, -0.13) |
| 3 | pre-hold | (3.77, -1.95) 4.25 | (1.60, -2.67) 3.11 | (0.97, 0.41) | (0.15, 0.93) | (0.48, -4.01) | (2.18, 0.72) 2.30 | (0.28, 0.69) | (1.89, 0.04) |
| 3 | final | (3.73, -1.89) 4.19 | | | | | | | |
Sag trim contribution (norm) at first contact / pre-hold: seed 1 0.97 / 0.65 mm, seed 2 1.92 / 1.91, seed 3 0.53 / 0.94.

## 4. What accounts for each seed's error (corrected after the Opus review)
- Seed 1 (8.74 mm): the beaker slid about 15 mm DOWN through the fingers during the carry (place OVER): the pad-to-beaker-bottom height rose from 63.0 to 78.3 mm (about 2.2 mm/s, with 16 N finger force; seeds 2 and 3 slid about 2 mm). The place was planned from the 63 mm height, so the beaker bottom reached the plate about 15 mm before the hand reached its planned height. The DOWN also started 18.9 mm short of its horizontal target (the OVER move hands over within the 20 mm blend radius, `task_config.py:459`; seed 2 started 19.3 mm short and ended at 3.56 mm, so the blend radius alone does not explain seed 1). So the beaker touched the plate 0.60 s before landing was declared, with the hand still 10.2 mm short of target (IK command 8.8 mm behind; the IK command trailed its reference by at most 8.5 mm inside DOWN). Landing was declared late because the blocked cue only runs during the creep and the pad was still rising (about 3 mm/s, above its 2 mm/s limit); the load cue fired at the end. Between contact and landing the beaker slid 3.5 mm along the plate toward the target and shifted 3.3 mm in the fingers (0.8 mm of the 4.0 mm shift in DOWN happened before contact). At the last tick the hand was still 4.1 mm short. Hand rotation instead of finger slip cannot be ruled out for those 3.3 mm (no orientation logged). Sag trim: 0.65 to 0.97 mm.
- Seed 2 (3.56 mm): almost all the IK/source term (1.04, 2.42) mm: the IK stage output stays 2.6 to 2.9 mm short of its own reference for the last 0.8 s. The sag trim (-1.39, +1.31) and the servo/load term (1.14, -1.38) nearly cancel (sum (-0.25, -0.07)): the trim removes the droop. In-hand shift 1.1 mm, beaker moved 0.25 mm from contact to landing.
- Seed 3 (4.19 mm): hand error 3.1 to 3.6 mm. About 3 mm of it (y, -3.6 to -4.0) is the arm's droop in the air (already there at -0.7 s, 9 mm above the plate, so not contact) that the sag trim had not yet removed: the trim is learned with a 2 s time constant and was still moving (y from -0.97 mm to +0.93 mm over the last second). Combined sag trim plus servo/load (true pad minus the source command) at pre-hold: 2.39 / 0.26 / 3.14 mm for seeds 1/2/3. Shift of the beaker in the fingers: 1.3 to 1.9 mm in DOWN.
Note on the labels: 'servo/load' (true pad minus the pad at the trim-corrected command) is the sum of two large terms that nearly cancel (the gravity offset, about -10 to -20 mm, and the servo's deflection, +9 to +20 mm); the meaningful figure is sag trim plus servo/load together (above). 'Sag trim at most 2 mm' is true numerically (largest 1.92 mm), but in seed 3 the lag of the trim is worth about 3 mm.
In short: the hand does not reach the commanded target at touchdown (2.5 to 4.1 mm at the end, 10 mm at first contact on seed 1 because the beaker had slid 15 mm down in the grip and touched early); the target's own error (in-hand shift) is 1 to 2.7 mm at contact (up to 6 mm on seed 1 after the slide along the plate).

## 5. Not established / limits
- Why the IK stage output stays 1 to 3 mm short of its own reference, and what the servo/load residual is made of (the IK residual `ik_err` and the actuator torques were not logged). The wrist friction band in the sag layer's own docstring (10 mrad) is of the right size but was not tested.
- The world model's plan-time belief about the beaker was logged without a refresh, so it can be stale; it is not used here. The "estimate" term above is measured from true positions and the commanded target instead.
- Runs on postplace-fix 25f0b662, not a merged main (no merge was made). One run per seed (the runs are deterministic: all three reproduce the earlier numbers exactly).
- No code change was made. Seed 1's cause suggests nothing is wrong with the fix; whether the 20 mm blend radius or the DOWN's xy convergence should change is David's decision.

## 6. Opus review (read-only, fresh agent)
Confirmed: all 54 table numbers within 0.05 mm, the final values, the section 1 code lines, no saved-value loader. Corrections applied above: seed 1's 15 mm slide in the grip during the carry (missed), the relabelled 'estimate' term, the +0.30 s column, the combined sag-trim figure, the 18.6 mm lag (was in OVER, inside DOWN at most 8.5 mm), 'pinned by friction' (the beaker slid 3.5 mm along the plate), the descent speed, 'first contact' (<1 mm) possibly a beaker resting tilted on its edge (gap plateau 0.4 to 0.5 mm; load cue shows only 20% of the weight on the plate at landing on seeds 2 and 3). Not checkable: slip versus hand rotation, what the servo/load residual is made of.
