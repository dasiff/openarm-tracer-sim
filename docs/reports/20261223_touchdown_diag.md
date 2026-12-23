# Touchdown diagnostic: what accounts for the 4 to 9 mm touchdown error (seeds 1-3)

Written for: David. Read-only study: no change in src/, tests or config. Merge (Part 1) was NOT made, so the runs are on `postplace-fix` (25f0b662, has the clock fix), not on a merged main.
Runs: the place-drop report's pipeline runs (experiments/pipeline_pick_place_run.py --seed N --perception --sighting-log), logging only through ~/scratch/touchdown_diag/td_run.py, every 2nd simulator step from 55 s. All three reproduce the earlier summaries exactly (place_offset_mm 8.74 / 3.56 / 4.19; SUCCESS).
Analysis: ~/scratch/touchdown_diag/analyze_td2.py (identity beaker - plate = (pad - T) + (T - plate - o) checked on every row it is used; residual 0). Numbers in mm, (x, y), norm in bars.

## 1. Where the sag trims come from (file and line, branch postplace-fix)
- Learned during the run, not saved. `src/sag_layer.py:120` `self.est = np.zeros(7)` (each run starts at zero; no file is loaded anywhere; the layer is built per run at `src/control_loop.py:713`).
- Updated at `src/sag_layer.py:217`: `est += dt/T * (predicted - measured - est)`, T = 2 s (`task_config.py:861` measure_T_s). Skipped while a held-mass ramp runs (line 207), while the open catch holds (209), while the bridge suspends the arm (203). It keeps learning through the whole DOWN, up to the landing tick (est last changed 0.011 s before landing on all seeds).
- Applied at lines 246-247 (`dq = scale * est`, `cmd = q_src + dq`; clip 40 mm / 0.1 rad); the hand-space equivalent is `self.C["p"]` (line 255). The vertical trim is the z part of the same C_p (no separate learned value). At 55 s (the handoff) seed 1 already holds a trim of (-0.9, +2.0, -1.6) mm, learned while driving.

## 2. Sag trim just before touchdown and over the landing ramp (hand space, mm)
| seed | C_p x,y at -0.05 s | change over the landing ramp (+0.30 s minus -0.05 s) | z at -0.05 s |
|---|---|---|---|
| 1 | (0.47, -0.42) | (-0.01, +0.09) | -2.8 |
| 2 | (-1.39, +1.30) | (+0.11, -0.08) | -2.3 |
| 3 | (0.16, +0.86) | (-0.04, +0.07) | -2.6 |
The trim does not move at landing (the estimate keeps its value during the ramp). It was +19 mm in z before the clock fix (earlier report); now -2 to -3 mm.

## 3. The split (identity: beaker - plate = (pad - T) + (T - plate - o); o = pad - beaker, true; plate centre true, scoring only)
T = the DOWN target = the OVER move's final commanded pad position (checked equal to the DOWN reference during the creep).
pad - T = IK/source (pad at the source's command q_in, minus T) + sag trim (pad at q_out minus pad at q_in, exact forward kinematics) + servo/load (true pad minus pad at q_out).
T - plate - o = estimate (T - plate - o at the end of OVER) + in-hand slip (o at the end of OVER minus o now).
Two moments are shown because the beaker touches the plate well before the controller declares landing: FIRST CONTACT (beaker bottom < 1 mm above the plate top) and PRE-HOLD (0.01 s before the landing tick; the landing tick itself replaces the target by the measured hand, so its "target" is not meaningful).

| seed | moment | beaker - plate | hand error (pad - T) | = IK/source | + sag trim | + servo/load | target error | = estimate | + in-hand slip |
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

## 4. What accounts for each seed's error
- Seed 1 (8.74 mm): the descent started with the hand 18.9 mm (horizontally) short of the target: the OVER move hands over to DOWN once within the blend radius (`task_config.py:459`, 20 mm) and DOWN starts from where the pad is. DOWN descends at 40 mm/s while the arm closes the horizontal gap slowly (the IK command trails its reference by 18.6 mm at -1.5 s and still 4.4 mm at -0.1 s). The beaker touched the plate 0.60 s before landing was declared, with the hand still 10.2 mm short of target. While the hand kept creeping down and sideways the beaker, pinned by friction on the plate, slipped 3.9 mm in the pads and moved 3.5 mm toward the target. The declared landing still had the hand 4.1 mm short plus the slip. Sag trim: about 1 mm of it. Plan-time estimate of the in-hand offset: 2 mm.
- Seed 2 (3.56 mm): small. The hand ends 2.5 mm from its target, almost all in y, and stays so: the IK stage's output stays 2.6 to 2.9 mm short of its own reference for the last second (not converging); the sag trim moves the hand (-1.4, +1.3) mm, which adds to the y error (pad ends +2.4 mm in y). Target (planning) error 1.1 mm. Beaker moved only 0.25 mm from contact to landing.
- Seed 3 (4.19 mm): hand error 3.1 to 3.6 mm, mostly the servo/load term in y (-3.6 to -4.0 mm: the arm sits that far from the pose its own command points to, under the held beaker's load); IK/source 1.0 mm; sag trim 0.5 to 0.9 mm; target (planning) error 1.7 to 2.3 mm, of which in-hand slip 1.3 to 1.9 mm.
In short: the hand does not reach the commanded target at touchdown (hand error 2.5 to 4.1 mm at the end, 10 mm at first contact on seed 1), the target's own error is 1 to 2 mm at contact (up to 6 mm on seed 1 after the slip), and the sag trim contributes at most 2 mm.

## 5. Not established / limits
- Why the IK stage output stays 1 to 3 mm short of its own reference, and what the servo/load residual is made of (the IK residual `ik_err` and the actuator torques were not logged). The wrist friction band in the sag layer's own docstring (10 mrad) is of the right size but was not tested.
- The world model's plan-time belief about the beaker was logged without a refresh, so it can be stale; it is not used here. The "estimate" term above is measured from true positions and the commanded target instead.
- Runs on postplace-fix 25f0b662, not a merged main (no merge was made). One run per seed (the runs are deterministic: all three reproduce the earlier numbers exactly).
- No code change was made. Seed 1's cause suggests nothing is wrong with the fix; whether the 20 mm blend radius or the DOWN's xy convergence should change is David's decision.
