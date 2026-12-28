# Part B: why `gripper_force_test` fails at 33 of 34 (read-only measurement)

Date 2026-12-28 (runs 2026-12-27 22:18 to 2026-12-28 03:50). No test, source or config changed. Throwaway scripts: `~/scratch/m5/B2_grip.py`, `B3_grip.py`, `probe.py`, `queueB*.sh`. Data: `data/m5/B2/`, `data/m5/B3/`, logs `data/logs/dec27/B1_*`, `B2_*`, `B3_*`.

## 1. The first failing commit (each run left to finish, clean worktree, 4 GB)

| Commit | What it is | Result | Time | The 2 N closing: finger forces (N), mean | Peak memory |
|---|---|---|---|---|---|
| 297754d4 | before the hotplate became a free body | **34 of 34** | 9 min 1 s | [1.938, 2.100], 2.019 | 2.8 GB |
| 0ff70690 (= c21b2c4a~1) | Step 1: hotplate free-jointed, but not yet placed (sits at the origin) | **34 of 34** | **2 h 31 min** | [1.966, 2.069], 2.018 | 2.8 GB |
| c21b2c4a | Step 2: the hotplate's place is written as qpos | **33 of 34** | 9 min 14 s | [1.884, 2.154], 2.019 | 2.8 GB |

**c21b2c4a is the first commit where the check fails.** (At 0ff70690 the test passes but takes 2.5 hours; I let it finish as asked. Why it is slow was not investigated; the hotplate sits at the origin there.) The suite's 33/34 on main today is the same failure with the same numbers, [1.884, 2.154].

## 2. What the failing check measures, its limit and margin
Check: "closing 2.0: each finger's contact force is the limit within the beaker's weight along the closing axis" (`experiments/gripper_force_test.py`, free beaker, 2 N limit). It sums the contact force each finger puts on the beaker along the hand's closing axis (mean over the last 1 s of a 3 s closing) and requires `|force - 2.0| <= beaker weight x |closing axis z| + 0.02 N` for each finger. The beaker weighs 0.2 kg (1.962 N), so the allowance is `1.962 x |z| + 0.02`.

| Commit | closing axis z | Allowance | Largest finger error | Margin |
|---|---|---|---|---|
| 297754d4 | (printed ±0.10 before the 0.02) = about 0.12 N | 0.12 N | 0.100 N | +0.02 N |
| c21b2c4a | about 0.12 N (z = -0.051 in the reproduction) | 0.12 N | 0.154 N | **-0.034 N** |
| 0ff70690 | about 0.14 N | 0.14 N | 0.069 N | +0.071 N |

So the check passed before with only 0.02 N to spare (1% of the force), and the commit moved the worst finger by 0.054 N. Everything else is unchanged: both actuators sit at the 2.00 N limit, the mean contact force is 2.019 N in all three (within the 3% check), the fingers are at 38.1 / 38.3 mm in all three.

## 3. Reproduction at main with the hotplate fixed, movable and far (2 N closing after the 1 N closing, as in the test; `data/m5/B3/`)
First a note: a version of my script with the 2 N closing alone (`data/m5/B2/`) did **not** reproduce the failure ([2.008, 2.030]), because in the real test the 2 N closing follows a 1 N closing in which the beaker slips and settles. The B3 runs below repeat the real order and **reproduce the test's numbers exactly** ([1.884, 2.154] at the base position).

| Case | Grasp arm solution | closing axis z | Finger forces read (N) | Largest error | Result |
|---|---|---|---|---|---|
| movable (main), beaker as is | "bin 0", joint margin 18.3 deg, clearance 19.5 mm | -0.051 | **[1.884, 2.154]** | 0.154 | **fails** |
| movable, beaker -10 mm in x | bin 0 (17.7 deg, 18.8 mm) | -0.061 | [1.904, 2.143] | 0.143 (allowance 0.140) | **fails by 0.003 N** |
| movable, beaker +10 mm in x | bin 1 (10.0 deg, 10.2 mm) | +0.061 | [1.950, 2.090] | 0.090 | passes |
| "far" (movable, placed 3 m away) | bin 1 (10.0 deg, 10.9 mm) | +0.062 | [1.954, 2.088] | 0.088 | passes |
| "fixed" (weld to the bench) | bin 1 (10.0 deg, 10.9 mm) | +0.062 | [1.966, 2.069] | 0.069 | passes |
| "fixed", beaker +10 mm / -10 mm in x | bin 1 | +0.061 / +0.063 | [1.950, 2.090] / [1.949, 2.089] | 0.090 / 0.089 | pass |

Caveat on "fixed": my weld holds the hotplate at the pose the model had when it was compiled, not at its place on the bench (its contacts are with the world, like "far", not the bench). So "fixed" here is a second "hotplate not at its place" case. A hotplate **fixed at its place** was not measured at main; the historical measurement of that is 297754d4 above (same grasp solution as the failing movable case: margin 18.3 deg and clearance 19.5 mm, identical to the digit).

What was recorded for the main-branch movable base case (all in `data/m5/B3/movable_0_0.json`):
- **Finger force and travel:** [1.884, 2.154] N, fingers at 38.12 / 38.28 mm. Actuators 2.00 N each.
- **Beaker offset, tilt and creep during the closing:** moved -0.04, +0.04, -0.04 mm (x, y, z) over the whole 3 s closing; none in the last second (under 0.02 mm); tilt 0.03 to 0.20 deg.
- **Forces over time:** the finger forces were already at [1.913, 2.124] at 0.5 s, [1.878, 2.158] at 1.5 s and [1.907, 2.131] at 2.9 s, slope ±0.001 N/s in the last second: **settled when read**, not still moving. (In the bin 1 cases the forces drift 0.02 to 0.07 N/s in that window: still settling when read, but they pass.)
- **Contacts:** 63 contacts in total; the hotplate touches the bench (4 contacts) and nothing else, no hotplate-finger or hotplate-beaker contact.
- **Hotplate motion:** speed 0, displacement 0 mm. The movable hotplate does not move at all during the closing.
- **Solver and model, 297754d4 versus c21b2c4a (`probe.py`):** identical time step (1.33 ms), solver (Newton), 100 iterations, 10 no-slip iterations, cone, impratio. Differences: 7 more position coordinates and 6 more velocity ones (the free joint), hotplate mass 2.124 kg to 2.000 kg (total mass 17428.166 to 17428.042).

## 4. What it means
- **Not a different grip.** Same actuator force, same mean contact force (2.019 N), same finger travel, no creep, no hotplate contact. Only how the load is shared between the two fingers moved: 0.054 N, 2.7% of the force.
- **Gravity explains most of the split, not all.** The beaker's weight along a tilted closing axis loads one finger and unloads the other: 1.962 N x 0.051 = 0.100 N. The measured half-split is 0.135 N, so about 0.035 N is left over. That residue is the no-slip solver's uneven split (the test's own comment records an uneven split of about 1 N at the 10 N ceiling) and it changes with the tiny contact differences that a different model (one more free body, 0.124 kg lighter hotplate) gives.
- **What makes it flip between pass and fail is the arm pose, not the hotplate's physics.** With the hotplate at its place the grasp solver picks arm solution "bin 0" (hand axis tilted z = -0.05 to -0.06). With the hotplate absent or elsewhere, and for the +10 mm beaker, it picks "bin 1" (z = +0.06) and the split is smaller. At c21b2c4a the pose is the same bin 0 as at 297754d4, so the pose is not what moved between those two commits; the model change is.
- **A test or numerics effect, not a physical regression.** The allowance had a margin of 0.02 N and the model change took 0.054 N. 0.034 N out of 2 N, with the beaker not moving.
- **Does it relate to beaker slip in full runs?** On this evidence no. Slip needs the sum of the finger forces (unchanged at 4.04 N) times the friction coefficient to beat the weight; the lighter finger carries 1.88 N instead of 1.94 N and the beaker does not creep (0.04 mm in 3 s). Full pick-and-place runs grip with a different force and were not tested here.

## Needs a decision (David)
1. Widen the allowance (for example by the 0.035 N solver residue), or pin the arm solution for the test, or accept the failure as a known numerics effect. I changed nothing.
2. Why 0ff70690 takes 2.5 hours (hotplate at the origin) was not looked into; it is a commit that was only ever a stepping stone.
3. Why the grasp solver's choice between bin 0 and bin 1 depends on the hotplate's presence at its place (clearance 19.5 mm with it, 10.9 mm without) was not investigated; it affects the hand tilt in every grasp near the hotplate.

## Not done
A hotplate fixed at its own place at main (see the caveat in section 3); more beaker positions in y (the B2 set of shifts in y at the single-closing order showed the same bin 0 / bin 1 change, not repeated in the real order); other solver settings.
