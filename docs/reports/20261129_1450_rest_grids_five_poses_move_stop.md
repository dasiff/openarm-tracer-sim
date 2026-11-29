# At-rest grids: five static poses and move-and-stop, no correction / integrating rule / smoothing rule (2026-11-29)

Branch `safety-filter`, worktree `openarm-tracer-sim-sf-d`. Measurement only: no production change. Runs under `data/logs/rest_grid_20261129/` (git-ignored; new folder, nothing overwritten). One MuJoCo process at a time. Nothing pushed. Do not choose a default: David chooses it.

Names: **no correction** (sag layer off), **integrating rule** (`SAG_LAYER_CFG["rule"] = "nudge"`), **smoothing rule** (`"measure"`). Conditions: bridge on, safety filter off, deliberate model error on (`--perturb` for the move runs; the static test always has the error), held beaker weight compensated (the harness fix of report 20261125_1659).

Written for: David (the at-rest grids, before choosing the default).

## Plain-language summary

**Five static poses (model error on), 1 s after the stop.**
- No correction: 3.5, 5.2, 2.9, 4.6 and 0.6 mm at home, the pick pose and the three policy B poses; rotation 7 to 19 mrad.
- Smoothing (measure): 1.9 to 3.4 mm at 1 s at all five poses, rotation 4 to 14 mrad. Largest correction 3.5 to 5.6 mm.
- Integrating (nudge): best at 2 s on the policy poses and the pick pose (0.2 to 0.7 mm). Worst at home, the start transient: 11.2 mm and 30 mrad at 1 s, and the correction reaches the 40 mm / 100 mrad clip there.
- Where each wins at rest: integrating once the arm has held a pose for about 2 s; smoothing in the first second after a move and at the start transient.

**Move and stop (joints 1 to 4, model error on or off).**
- No correction: about 20 mm position error at 0.5 s for every row, and 48 to 55 mrad rotation at 0.5 s. Much of that is the arm still catching up at the stop, not the sag.
- Integrating has the smallest position error at 0.5 s in 5 of 6 rows (0.5 to 5.8 mm where it wins) and at 1 s in 4 of 6 rows. It has the smallest rotation error at 0.5 s in 5 of 6 rows (2.5 to 16.5 mrad); at 0.25 rad/s with normal physics smoothing is level (31.6 against 32.1 mrad).
- Smoothing is best at 1 s in the two 0.1 and 0.25 rad/s normal-physics rows (5.6 and 10.7 mm); at 0.5 s it is close to no correction on rotation at 0.5 rad/s (48 against 49 mrad).
- At 2 s, integrating is best in 4 of 6 rows. Smoothing is best in two rows: 0.1 rad/s normal (2.8 against 3.1 mm for integrating) and 0.5 rad/s with model error (16.2 against 16.9 mm).
- Both correction rules reach the 40 mm / 100 mrad clip in the move runs. The no-correction runs stay at exactly zero.

**Surprises.**
- The integrating rule's reference keeps creeping after a move (about 0.1 mrad/s, decaying over 3 s or more). With the stop criterion (1e-4 rad/s on every joint, until the next move) that creep is still above threshold at the next move in many correction runs. Reached stops per run: no correction 9 in every run; integrating 6 to 9; smoothing 5 to 6. The correction means are therefore over different subsets of stops. Read Table 3 with the means.
- The schedule's own stop times do not match the motion (the arm is slower than the schedule), so they are not used.

**Validity.** Every no-correction run has a largest correction of exactly 0.0 mm and 0.0 mrad, with the switch read as off. The integrating and smoothing runs read `nudge` and `measure` from the config with the switch on. All 21 runs are valid.

## Harness fix and changes

- `experiments/climb_static.py`: line 165 set the sag switch back to on before the (b) holds, so the old "no correction" static run was not uncorrected. The line is removed; the switch set at the top (`a.correction`) now holds. Each JSON has a validity block: the rule requested, the rule and switch read from the config at the end, the largest correction over the whole run, and `valid` (for no correction: the largest correction must be exactly zero).
- `experiments/climb_static.py`: rotation error (mrad) at 1 s and 2 s added next to position, and the largest correction during each hold.
- `experiments/move_stop_test.py`: rotation error recorded (`rerr`, rotation vector of the reference pad relative to the measured pad). It was never filled before, so the earlier move output had no rotation.
- `experiments/stage2_teleop_offset_analysis.py`: new subcommand `moves-motion` (the existing subcommands are unchanged): stops from the motion, position and rotation at 0.5, 1 and 2 s, validity check, JSON, and a `--sanity` print of the stop times against the reference speed.
- `experiments/rest_grid_tables.py`: builds the tables below from the JSON.
- Report 20261127_1745 section 5 (five poses) is corrected: its no-correction column was the invalid run and is replaced (see that report).

## Sanity check: stop times next to the joint motion (move-and-stop, 0.25 rad/s, normal physics, smoothing rule)

Stops from the motion (`moves-motion --sanity v0.25_normal_measure`): 6.37 s, 13.81 s, 22.21 s, 30.61 s, 39.01 s. The reference speed (0.1 s window, largest joint) falls from 0.23 to 0.45 rad/s in the 0.2 s before each stop to 0 after it.

The joint motion of this run, read from the reference speed: the first move runs about 2.5 to 6.0 s; the arm is still from 6.5 to 8.0 s; the next move runs 8.5 to 9.5 s; the reference creeps at 0.004 to 0.0001 rad/s from 10 to 12.5 s; the next move runs 13.0 to 13.5 s. So the creep after the second move has not dropped below 1e-4 rad/s before the next move, and that stop is not reached (the 13.81 s stop is the end of the 13.0 s move). The test's own `schedule.json` stop times (7.6, 11.2, 14.8, ...) are not used.

## Tables

## Table 1: five static poses, model error on (position mm and rotation mrad against the reference, 1 s and 2 s after each stop)

Reference = the source target (the static test has no bridge). Home is the start transient (the first hold of the run).

| pose | pos 1 s: no correction | integrating | smoothing | pos 2 s: no correction | integrating | smoothing | rot 1 s: no correction | integrating | smoothing | rot 2 s: no correction | integrating | smoothing | largest \|C_p\| in the hold (mm): none / integrating / smoothing |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| home (start transient) | 3.50 | 11.15 | 2.42 | 3.88 | 2.00 | 2.73 | 7.11 | 30.21 | 4.34 | 10.16 | 2.43 | 5.14 | 0.00 / 40.00 / 5.45 |
| pick (held run tick 9300) | 5.24 | 1.53 | 1.91 | 5.09 | 0.58 | 1.37 | 19.40 | 6.48 | 7.80 | 19.06 | 3.36 | 4.49 | 0.00 / 7.67 / 5.46 |
| policy B path t=7.4 s | 2.88 | 7.27 | 3.36 | 2.93 | 0.20 | 2.91 | 12.98 | 18.83 | 14.17 | 12.86 | 1.21 | 11.10 | 0.00 / 15.06 / 3.92 |
| policy B path t=13.4 s | 4.64 | 3.60 | 2.44 | 4.52 | 0.52 | 2.22 | 13.61 | 9.71 | 7.99 | 13.38 | 2.32 | 5.87 | 0.00 / 14.14 / 5.64 |
| policy B path t=21.4 s | 0.62 | 0.61 | 1.91 | 0.72 | 0.65 | 1.06 | 8.19 | 2.99 | 9.81 | 7.80 | 3.14 | 5.95 | 0.00 / 5.68 / 3.53 |

### Validity check (whole static run)

| case | rule requested | rule read from config | switch read | largest \|C_p\| (mm) | largest \|C_r\| (mrad) | valid |
|---|---|---|---|---|---|---|
| no correction | measure | measure | enabled=False | 0.0000 | 0.0000 | True |
| integrating rule (nudge) | nudge | nudge | enabled=True | 40.0000 | 100.0000 | True |
| smoothing rule (measure) | measure | measure | enabled=True | 6.5976 | 19.0715 | True |


## Table 2: move and stop (joints 1 to 4, 0.3 rad out and back, 4 cycles, 3 s holds; bridge on; safety filter off)

Each cell: mean over the stops that were reached, (range). Stops from the motion: the first tick after which the reference changes by less than 1e-4 rad/s on every joint until the next move (the reference speed is measured over a 0.1 s window). The number of reached stops is in Table 3. Hand error = pad of the reference minus pad of the measured joints.

### Position error (mm)

| speed (rad/s), physics | no correction 0.5 s | 1 s | 2 s | integrating 0.5 s | 1 s | 2 s | smoothing 0.5 s | 1 s | 2 s |
|---|---|---|---|---|---|---|---|---|---|
| 0.1, normal physics | 20.85 (1.80 to 44.51) | 21.25 (1.79 to 44.46) | 7.10 (1.79 to 10.30) | 0.50 (0.31 to 0.77) | 11.79 (0.26 to 30.61) | 3.13 (0.16 to 4.80) | 6.29 (0.93 to 7.97) | 5.59 (4.09 to 6.34) | 2.79 (1.75 to 4.67) |
| 0.1, model error | 20.41 (1.76 to 43.80) | 20.76 (1.76 to 43.74) | 6.23 (2.03 to 9.68) | 1.05 (0.15 to 5.10) | 1.02 (0.11 to 4.38) | 2.27 (0.05 to 3.86) | 6.44 (0.96 to 8.19) | 5.68 (3.98 to 6.51) | 2.80 (1.68 to 4.83) |
| 0.25, normal physics | 20.46 (1.99 to 43.99) | 21.30 (1.99 to 43.95) | 17.78 (2.41 to 44.34) | 12.87 (0.25 to 41.82) | 12.68 (0.19 to 49.17) | 6.79 (0.23 to 42.06) | 12.12 (0.93 to 15.38) | 10.65 (8.03 to 11.61) | 12.11 (3.78 to 42.16) |
| 0.25, model error | 20.50 (1.76 to 43.20) | 21.28 (2.73 to 43.14) | 17.77 (3.55 to 43.47) | 11.74 (0.31 to 41.94) | 10.36 (0.30 to 26.25) | 9.74 (0.31 to 42.11) | 12.32 (0.96 to 15.66) | 10.80 (8.06 to 11.85) | 12.02 (3.65 to 42.01) |
| 0.5, normal physics | 19.80 (1.31 to 42.90) | 21.37 (1.30 to 42.81) | 22.05 (1.32 to 42.94) | 1.19 (0.21 to 5.06) | 2.10 (0.20 to 13.10) | 12.86 (0.16 to 40.79) | 19.06 (0.93 to 39.14) | 16.74 (13.03 to 29.76) | 16.37 (8.10 to 40.90) |
| 0.5, model error | 19.88 (1.76 to 42.10) | 21.43 (2.48 to 42.04) | 22.29 (2.53 to 42.20) | 5.80 (0.22 to 32.56) | 3.26 (0.23 to 12.61) | 16.94 (0.23 to 41.00) | 15.24 (0.96 to 19.42) | 14.36 (13.18 to 15.04) | 16.19 (8.19 to 40.79) |

### Rotation error (mrad)

| speed (rad/s), physics | no correction 0.5 s | 1 s | 2 s | integrating 0.5 s | 1 s | 2 s | smoothing 0.5 s | 1 s | 2 s |
|---|---|---|---|---|---|---|---|---|---|
| 0.1, normal physics | 55.38 (11.56 to 110.03) | 56.63 (11.53 to 109.77) | 21.18 (11.46 to 30.85) | 2.52 (1.62 to 3.70) | 30.55 (1.46 to 77.78) | 9.95 (1.09 to 14.37) | 17.58 (2.73 to 23.26) | 15.83 (12.21 to 18.79) | 11.86 (9.62 to 12.96) |
| 0.1, model error | 53.96 (11.49 to 107.87) | 55.13 (11.46 to 107.59) | 18.54 (12.00 to 28.34) | 3.68 (1.09 to 14.64) | 3.86 (0.95 to 13.77) | 7.56 (0.65 to 11.30) | 17.86 (2.82 to 23.75) | 15.98 (11.95 to 19.20) | 11.96 (9.69 to 13.33) |
| 0.25, normal physics | 52.35 (10.59 to 106.92) | 54.81 (10.57 to 106.75) | 50.48 (12.66 to 108.27) | 32.14 (1.49 to 98.19) | 33.87 (1.48 to 126.51) | 18.55 (1.66 to 101.33) | 31.62 (2.73 to 40.46) | 28.31 (23.11 to 30.92) | 37.43 (16.28 to 98.38) |
| 0.25, model error | 51.92 (11.61 to 104.24) | 54.30 (11.56 to 104.00) | 50.24 (15.29 to 105.35) | 27.81 (1.72 to 98.05) | 29.14 (1.72 to 72.14) | 26.45 (1.76 to 101.58) | 32.00 (2.82 to 41.19) | 28.54 (23.15 to 31.46) | 37.31 (16.21 to 97.96) |
| 0.5, normal physics | 48.82 (6.65 to 100.60) | 53.17 (6.63 to 100.30) | 63.67 (6.74 to 100.74) | 4.95 (1.00 to 12.97) | 7.42 (0.92 to 37.46) | 31.62 (1.01 to 95.03) | 48.36 (2.73 to 102.17) | 42.36 (32.14 to 76.46) | 47.22 (18.75 to 92.79) |
| 0.5, model error | 48.40 (9.01 to 97.93) | 52.75 (8.96 to 97.70) | 64.09 (9.25 to 98.25) | 16.53 (1.05 to 86.58) | 11.58 (1.04 to 37.09) | 41.15 (1.57 to 95.60) | 38.04 (2.82 to 48.61) | 35.92 (32.32 to 41.02) | 48.15 (18.83 to 92.25) |

### Table 3: stops reached, validity, largest correction (move runs)

| speed (rad/s), physics | no correction: reached / moves without a stop; valid; largest \|C_p\| / \|C_r\| | integrating: same | smoothing: same |
|---|---|---|---|
| 0.1, normal physics | 9 / 1; True; 0.00 mm / 0.00 mrad | 8 / 5; True; 40.00 mm / 100.00 mrad | 5 / 5; True; 40.00 mm / 100.00 mrad |
| 0.1, model error | 9 / 1; True; 0.00 mm / 0.00 mrad | 6 / 7; True; 40.00 mm / 100.00 mrad | 5 / 5; True; 40.00 mm / 100.00 mrad |
| 0.25, normal physics | 9 / 1; True; 0.00 mm / 0.00 mrad | 9 / 5; True; 40.00 mm / 100.00 mrad | 5 / 5; True; 40.00 mm / 100.00 mrad |
| 0.25, model error | 9 / 1; True; 0.00 mm / 0.00 mrad | 8 / 5; True; 40.00 mm / 100.00 mrad | 5 / 5; True; 40.00 mm / 100.00 mrad |
| 0.5, normal physics | 9 / 1; True; 0.00 mm / 0.00 mrad | 8 / 6; True; 40.00 mm / 100.00 mrad | 6 / 4; True; 40.00 mm / 100.00 mrad |
| 0.5, model error | 9 / 1; True; 0.00 mm / 0.00 mrad | 6 / 7; True; 40.00 mm / 100.00 mrad | 5 / 5; True; 40.00 mm / 100.00 mrad |


## Commands (all run in this session; none blocked)

```
cd ~/projects/openarm-tracer-sim-sf-d && source .venv/bin/activate
bash data/logs/rest_grid_20261129/queue.sh        # 21 runs, one tmux session, log per run in each run folder
python experiments/stage2_teleop_offset_analysis.py moves-motion --root data/logs/rest_grid_20261129/move \
    --out data/logs/rest_grid_20261129/move_table.md --json data/logs/rest_grid_20261129/move_summary.json --sanity v0.25_normal_measure
python experiments/rest_grid_tables.py --root data/logs/rest_grid_20261129 --out data/logs/rest_grid_20261129/tables.md
```

The static runs: `experiments/climb_perturb_diag.py static --out <dir>/static --correction off|on --rule measure|nudge` (`data/logs/rest_grid_20261129/static/<case>/`). The move runs: `experiments/climb_perturb_diag.py run --out <dir>/calls.npz [--perturb] --correction off|on --rule ... -- experiments/move_stop_test.py --speed <v> --out <dir>/move` (`data/logs/rest_grid_20261129/move/v<speed>_<normal|perturbed>_<case>/`).
