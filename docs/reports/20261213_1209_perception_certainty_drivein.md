# Certainty during the drive in (perception on)

Date: 2026-12-13 12:09 UTC; updated 13:22 UTC with seed 3. Worktree `/home/vboxuser/projects/ot-certainty`, branch `perception-certainty-drivein`.
Scope: read-only measurement. No change in `src/` or `src/task_config.py`. Script `experiments/perception_drivein_changes.py` (pure numpy, commit 60bfaf7).

**Status: seeds 1, 2 and 3 are in. Layouts were not run (the runner has no layout argument; see Needs a decision).**

## 1. What was run

| run | command | outcome | note |
|---|---|---|---|
| seed 1 | `CAP_GB=6 bash experiments/run_capped.sh <log> python experiments/pipeline_pick_place_run.py --seed 1 --out data/logs/drivein/seed1_20261213_074827 --perception` | TIMEOUT (exit 1) | perception_log.csv and episode_log.csv are byte-identical to the Job 13 run `on_seed1_shared` (same code): the run is reproducible |
| seed 2 | same, `--seed 2`, out `seed2_20261213_092030` | TIMEOUT (exit 1) | the first attempt was killed at t = 42 s by my own queue stop (section 6); not used |
| seed 3 | same, `--seed 3`, out `seed3_20261213_094135` | SUCCESS (exit 0) | |

The runner has no stop-after-drive flag, so each episode ran whole. The outcomes are not the subject here: the pick fails in seeds 1 and 2 as in the earlier Job 13 reports. The drive is identical up to the handoff, so the drive-in numbers are not affected.

Layouts: not run. `pipeline_pick_place_run.py` has no layout argument. The Shabbat layouts (docs/reports/20261212_0040_layouts30_rerun.md) were run by another script; which one, and with which flag, needs an instruction (see Needs a decision).

Drive windows (from episode_log.csv phases): seed 1 DRIVE 23.4 s to CREEP_IN 43.9 s; seed 2 DRIVE 26.1 s to CREEP_IN 42.4 s; seed 3 DRIVE 24.3 s to CREEP_IN 81.6 s (a longer drive).

## 2. Method

Per run, from perception_log.csv (one row per detection frame, 5 Hz; the beaker is the confirmed one, or the first tentative one) and episode_log.csv (phase, and the logged base x, y, yaw):

- **Sighting update**: a row where the claimed sightings went up (the fusion took a frame's sightings). Most are from a used viewpoint and change nothing else (the estimate and sigma stay the same, M479).
- **Changing update**: a sighting update where the estimate or sigma also changed. Only these can trigger anything. The fusion shrinks sigma only at a new viewpoint, so "sigma shrank" is the exact new-viewpoint signal in the log.
- **Birth**: the first row where the beaker exists (no before-values).
- **Moved event**: the moved flag changed on that row (the fusion replaced the old object's estimate with a newborn's).
- Shift is the 3-D estimate change (mm). Shrink is 100 x (sigma before - after) / sigma before (negative = sigma grew).
- Viewpoint change since the previous update: base moved (m) and heading change (deg), from the logged base pose. Camera-to-beaker distance and bearing: from the base position (horizontal; bearing 0 = straight ahead, + = left). The camera's offset on the torso and its pitch are not in the logs, so these are approximate.
- Held rows are skipped. Only DRIVE and CREEP_IN rows are counted.
- ORACLE columns are not used in any number below.

## 3. Results

### 3.1 Per drive-in

| run | sighting updates | changing updates | sigma shrank (new viewpoint) | moved events | shift mm, changing (med / p90 / max) | shrink %, changing (med / p90 / max) |
|---|---|---|---|---|---|---|
| seed 1 | 83 | 7 | 6 | 1 (t 35.2 s, 3804 mm) | 10.1 / 1532 / 3804 | 21.9 / 25.2 / 25.2 |
| seed 2 | 85 | 4 | 3 | 1 (t 36.0 s, 4051 mm) | 21.6 / 2843 / 4051 | 16.8 / 23.5 / 25.2 |
| seed 3 | 219 | 12 | 11 | 1 (t 34.2 s, 3967 mm) | 11.6 / 41 / 3967 | 17.5 / 24.4 / 26.2 |

The p90 and max shift are set by the moved event. Without it (section 3.2) the shifts are 3.8 to 41.0 mm.

Per drive-in: sighting updates median 85 (range 83 to 219; seed 3 is high because its drive is 57 s long); changing updates median 7 (range 4 to 12). All changing updates fall in DRIVE; none in CREEP_IN. In seed 3 the last change is at 48.2 s, and the robot then drives on to 81.6 s with no change (the creep moves less than 0.3 m from the viewpoints already used).

Changing updates, seed 1 (t s: shift mm / shrink %):
36.2: 13.8 / 21.9; 37.4: 17.4 / 25.0; 38.8: 9.1 / 25.2; 41.0: 5.6 / 25.2; 41.8: 3.8 / 19.8; 43.0: 10.1 / 15.9.

Changing updates, seed 2:
37.0: 22.6 / 14.0; 38.2: 20.7 / 19.6; 41.2: 15.8 / 25.2.

Changing updates, seed 3 (t s: shift mm / shrink %):
35.2: 16.1 / 22.8; 36.4: 27.7 / 19.8; 37.6: 38.2 / 26.2; 39.2: 41.0 / 23.6; 41.2: 12.6 / 24.5; 42.0: 10.7 / 21.1; 42.8: 5.7 / 15.2; 43.6: 9.0 / 13.1; 45.2: 5.8 / 10.1; 47.4: 0.3 / 6.2; 48.2: 1.8 / 0.7.

Sigma: after the pre-drive ghost (21 mm) is replaced by the moved event it is 48.6 mm (seed 1), 34.6 mm (seed 2) or 51.1 mm (seed 3). Over the drive it falls to 10.7 mm, 17.9 mm and 12.1 mm.

### 3.2 Distributions without the moved event (20 changing updates, three seeds)

| quantity | median | p90 | max |
|---|---|---|---|
| estimate shift (mm) | 11.6 | 28.8 | 41.0 |
| sigma shrink (%) | 20.4 | 25.2 | 26.2 |

Every non-moved changing update shrinks sigma (new viewpoint). The smallest shrinks are at the end of seed 3 (0.7 % and 6.2 %), where the sigma is close to its floor.

### 3.3 Pre-drive ghost (birth before the drive)

In all three seeds the first detection (t 1.4 s, phase NAV: starting) creates a tentative beaker 1.14 m from the base, bearing 33 deg, with sigma 21 mm from one sighting. The position in the world differs by seed (the base starts elsewhere in each); the relative position is the same. In seed 1 the ORACLE column puts it 3.7 m from the beaker, so it is not the beaker. It stays the object's estimate until the moved event at 34 to 36 s, when the estimate jumps 3.8 to 4.1 m to a newborn object. By then the base had moved 1.1 to 1.5 m. The log shows only the one object; the newborn's frames before the move are not logged.

### 3.4 Thresholds: updates that would trigger the fast check, per drive-in

Counts over the changing updates of each drive-in. The moved event is listed apart because it fires every shift rule (it is 3.8 to 4.1 m).

| trigger | seed 1 | seed 2 | seed 3 | median per drive-in |
|---|---|---|---|---|
| estimate shift > 5 mm | 5 | 3 | 9 | 5 |
| estimate shift > 10 mm | 3 | 3 | 6 | 3 |
| estimate shift > 20 mm | 0 | 2 | 3 | 2 |
| sigma shrink >= 20 % | 4 | 1 | 5 | 4 |
| sigma shrink >= 50 % | 0 | 0 | 0 | 0 |
| sigma shrank at all (any new viewpoint) | 6 | 3 | 11 | 6 |
| shrink >= 20 % OR shift > 10 mm | 5 | 3 | 6 | 5 |
| moved event (fires every rule above) | 1 | 1 | 1 | 1 |

Counts exclude the moved event. With it, the rule "any shrink OR shift > 5 mm" gives 7, 4 and 12 (median 7), the same as the total of changing updates.

## 4. Reading

1. The drive-in gives few changes: 4 to 12 changing updates, of which one is the moved event and 3 to 11 are new viewpoints. Sighting updates are about 85 per drive-in, and 76 to 81 of them (seeds 1 and 2) change nothing.
2. Sigma falls 1 to 26 % at each new viewpoint, and the estimate moves 0.3 to 41 mm at each. Shifts larger than 10 mm are common in seed 3 (its drive is longer and goes through more viewpoints with larger motion), so the 10 mm and 20 mm rules differ more across drive-ins than the sigma rules do.
3. Almost all of the change is one event: the pre-drive ghost is replaced at 34 to 36 s. After that the estimate moves a few mm to tens of mm per viewpoint. A fast check tied to these thresholds would run on that replacement first. Whether it should run on a false first estimate is a design question (section 5).
4. The base-pose viewpoint test disagrees with the fusion's sigma shrink on 15 of 23 changing updates. The log has no camera pose, and the newborn's viewpoints are unlogged. The sigma-shrink count is used everywhere in this report instead.

## 5. Needs a decision (David)

1. **Trigger rule for the fast check.** Options, with the per-drive-in counts (non-moved, seeds 1, 2, 3):
   (a) any sigma shrink (a new viewpoint): 6, 3, 11 (median 6);
   (b) sigma shrink >= 20 %: 4, 1, 5 (median 4);
   (c) estimate shift > 5 / 10 / 20 mm: 5, 3, 9 / 3, 3, 6 / 0, 2, 3 (medians 5 / 3 / 2);
   (d) shrink >= 20 % OR shift > 10 mm: 5, 3, 6 (median 5).
   PROVISIONAL suggestion: (d). It fires on every sigma shrink of 20 % or more and every estimate jump above 10 mm, and it skips same-viewpoint sightings. Three drive-ins are enough to see the spread, not to fix the number; the thresholds are PROVISIONAL and should be tested on layouts before any fixed value is chosen.
2. **The pre-drive ghost.** One sighting about 1.1 m from the robot (not the beaker) becomes a tentative object with 21 mm sigma, in all three seeds. Options: (a) keep the one-sighting tentative with its sigma; (b) give a single far or unlikely sighting a larger sigma; (c) reject sightings outside the bench region. This is a detector or fusion rule (design plan section 18); not changed here.
3. **Viewpoint logging.** Log the camera position and forward direction per detection frame in perception_log.csv (a logging change in `src/perception/log.py`). This would let the viewpoint test be checked exactly. Not done (read-only task).
4. **Hotplate.** The chain detects only beakers, so the hotplate has no estimate or sigma and no updates. Decide whether the fast check must cover the hotplate.
5. **Shabbat layouts.** `pipeline_pick_place_run.py` takes no layout argument. Name the script and flag to use for the 3 to 5 layouts; they have not been run here.

## 6. Incidents and limits

- Seed 2, first attempt: at 09:17 I stopped my own queue shell (PID only) to respect the 150 s gap rule, and the tmux session closed with the running episode (killed at t = 42 s). The partial folder and its log are kept as `data/logs/drivein/seed2_ABORTED_0917_killed_by_my_queue_stop` and `log_seed2_ABORTED_0917.log`. The rerun (`seed2_20261213_092030`) is used.
- Only one beaker is in the log (the confirmed one, or the first tentative one). Other tentative beakers are not logged.
- Base pose is the logged pose (`episode_log.csv`), not the robot's localized estimate; the camera offset is not used.
- Three seeds, one layout-free configuration. Seed 3 is the only seed with a longer drive; no other layouts were run.
- All runs use the default odometry level and the default perception settings (PERCEPTION_CFG, PROVISIONAL values).

## 7. Files

- Script: `experiments/perception_drivein_changes.py` (commit 60bfaf7; the progress log is in dc9dab4, fbdd42b and the later progress commit).
- Runs: `data/logs/drivein/seed1_20261213_074827/`, `data/logs/drivein/seed2_20261213_092030/`, `data/logs/drivein/seed3_20261213_094135/` (git-ignored).
- Per-record CSV for seeds 1 to 3: `data/logs/drivein/records_seed1_3.csv` (git-ignored).
- Run logs: `data/logs/drivein/log_seed1_20261213_074827.log`, `data/logs/drivein/log_seed2_20261213_092030.log`, `data/logs/drivein/log_seed3_20261213_094135.log`.
