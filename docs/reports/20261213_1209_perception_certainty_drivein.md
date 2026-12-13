# Certainty during the drive in (perception on)

Date: 2026-12-13 12:09 UTC. Worktree `/home/vboxuser/projects/ot-certainty`, branch `perception-certainty-drivein`.
Scope: read-only measurement. No change in `src/` or `src/task_config.py`. Script `experiments/perception_drivein_changes.py` (pure numpy, commit 60bfaf7).

**Status: seeds 1 and 2 are in. Seed 3 is still waiting for the shared 6 GB slot (queued since 09:41 UTC, tmux `drivein_q3`). Layouts were not run (no layout argument in the runner). An addendum with seed 3 follows when it finishes.**

## 1. What was run

| run | command | outcome | note |
|---|---|---|---|
| seed 1 | `CAP_GB=6 bash experiments/run_capped.sh ... python experiments/pipeline_pick_place_run.py --seed 1 --out data/logs/drivein/seed1_20261213_074827 --perception` | TIMEOUT (exit 1) | perception_log.csv and episode_log.csv are byte-identical to the Job 13 run `on_seed1_shared` (same code, 6a2f5c4 or later): the run is reproducible |
| seed 2 | same, `--seed 2`, out `seed2_20261213_092030` | TIMEOUT (exit 1) | the first attempt (`seed2_ABORTED_0917...`) was killed at t = 42 s by my own queue stop (see section 6); it is not used |
| seed 3 | queued (`queue3_20261213.sh`) | pending | |

The runner has no stop-after-drive flag, so each episode ran whole (about 10 min each). Outcomes are not the subject here: the pick fails in these runs as in the earlier Job 13 reports, and that does not affect the drive-in numbers (the drive is identical up to the handoff).

Layouts: not run. `pipeline_pick_place_run.py` has no layout argument. The Shabbat layouts (docs/reports/20261212_0040_layouts30_rerun.md) were run by another script; which one, and with which flag, needs an instruction (see Needs a decision).

Drive windows (from episode_log.csv phases): seed 1 DRIVE 23.4 s, CREEP_IN 43.9 s, handoff 55.6 s; seed 2 DRIVE 26.1 s, CREEP_IN 42.4 s, handoff 52.9 s.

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

The p90 and max shift are set by the moved event. Without it (section 3.2) the shifts are 3.8 to 22.6 mm.

Per drive-in: sighting updates median 84 (range 83 to 85); changing updates median 5.5 (range 4 to 7). All changing updates fall in DRIVE; none in CREEP_IN (the creep moves less than 0.3 m from the viewpoints already used).

Changing updates, seed 1 (t s: shift mm / shrink %):
36.2: 13.8 / 21.9; 37.4: 17.4 / 25.0; 38.8: 9.1 / 25.2; 41.0: 5.6 / 25.2; 41.8: 3.8 / 19.8; 43.0: 10.1 / 15.9.

Changing updates, seed 2:
37.0: 22.6 / 14.0; 38.2: 20.7 / 19.6; 41.2: 15.8 / 25.2.

Sigma sits at 21 mm (the pre-drive ghost, section 3.3), then 48.6 mm after the moved event in seed 1 (34.6 mm in seed 2), and falls to 10.7 mm (seed 1) and 17.9 mm (seed 2) over the drive.

### 3.2 Distributions without the moved event (9 changing updates, both seeds)

| quantity | median | p90 | max |
|---|---|---|---|
| estimate shift (mm) | 13.8 | 21.1 | 22.6 |
| sigma shrink (%) | 21.9 | 25.2 | 25.2 |

### 3.3 Pre-drive ghost (birth before the drive)

Both seeds: the first detection (t 1.4 s, phase NAV: starting) creates a tentative beaker 1.14 m from the base, bearing 33 deg, sigma 21 mm (one sighting). It is not the beaker: the ORACLE column puts it 3.7 m from the beaker in seed 1. It stays the object's estimate until the moved event at 35 to 36 s, when the estimate jumps 3.8 to 4.1 m to a newborn object. By then the base had moved 1.3 to 1.5 m. The log shows only the one object; the newborn's frames before the move are not logged.

### 3.4 Thresholds: updates that would trigger the fast check, per drive-in

Counts over the changing updates of the drive-in. The moved event is listed apart because it fires every shift rule (it is 3.8 to 4.1 m).

| trigger | seed 1 | seed 2 | median per drive-in |
|---|---|---|---|
| estimate shift > 5 mm | 5 | 3 | 4 |
| estimate shift > 10 mm | 3 | 3 | 3 |
| estimate shift > 20 mm | 0 | 2 | 1 |
| sigma shrink >= 20 % | 4 | 1 | 2.5 |
| sigma shrink >= 50 % | 0 | 0 | 0 |
| sigma shrank at all (any new viewpoint) | 6 | 3 | 4.5 |
| shrink >= 20 % OR shift > 10 mm | 5 | 3 | 4 |
| moved event (fires every rule above) | 1 | 1 | 1 |

With the moved event counted, "shrank at all OR shift > 5 mm" gives 7 and 4 (median 5.5), the same as the total of changing updates.

## 4. Reading

1. The drive-in gives few changes: 4 to 7 changing updates, from one moved event and 3 to 6 new viewpoints. Sighting updates are about 84 per drive-in, but 76 (seed 1) and 81 (seed 2) of them change nothing.
2. Sigma falls 14 to 25 % at each new viewpoint, and the estimate moves 4 to 23 mm at each. So a 20 % sigma threshold and a 10 mm shift threshold catch much the same updates.
3. Almost all of the drive-in's change is one event: the pre-drive ghost is replaced at 35 to 36 s, after which the estimate moves only a few mm per viewpoint. A fast check tied to these thresholds would run on that replacement first. Whether it should run on a false first estimate is a design question (below).
4. The new-viewpoint count from the base pose disagrees with the fusion's sigma shrink on 8 of 11 changing updates. The log has no camera pose, and the newborn's viewpoints are unlogged. The sigma-shrink count is used everywhere in this report instead.

## 5. Needs a decision (David)

1. **Trigger rule for the fast check.** Options, with the per-drive-in counts (non-moved, seeds 1 and 2):
   (a) any sigma shrink (a new viewpoint): 6 and 3;
   (b) sigma shrink >= 20 %: 4 and 1;
   (c) estimate shift > 5 / 10 / 20 mm: 5 and 3 / 3 and 3 / 0 and 2;
   (d) shrink >= 20 % OR shift > 10 mm: 5 and 3.
   PROVISIONAL suggestion: (d). It fires on every sigma shrink of 20 % or more and every estimate jump above 10 mm, and it skips same-viewpoint sightings. Two drive-ins is too few to fix the numbers; the seed 3 run decides whether it holds.
2. **The pre-drive ghost.** One sighting at 1.1 m from the robot (not the beaker) becomes a tentative object with 21 mm sigma. Options: (a) keep the one-sighting tentative with its sigma; (b) make a single far or unlikely sighting carry a larger sigma; (c) reject sightings outside the bench region. This is a detector or fusion rule (design plan section 18); not changed here.
3. **Viewpoint logging.** Log the camera position and forward direction per detection frame in perception_log.csv (a logging change in `src/perception/log.py`). This would let the viewpoint test be checked exactly. Not done (read-only task).
4. **Hotplate.** The chain detects only beakers, so the hotplate has no estimate or sigma and no updates. Decide whether the fast check must cover the hotplate.
5. **Shabbat layouts.** `pipeline_pick_place_run.py` takes no layout argument. Name the script and flag to use for the 3 to 5 layouts.

## 6. Incidents and limits

- Seed 2, first attempt: at 09:17 I stopped my own queue shell (PID only) to respect the 150 s gap rule, and the tmux session closed with the running episode (killed at t = 42 s). The partial folder and its log are kept as `data/logs/drivein/seed2_ABORTED_0917_killed_by_my_queue_stop` and `log_seed2_ABORTED_0917.log`. The rerun (`seed2_20261213_092030`) is used.
- Only one beaker is in the log (the confirmed one, or the first tentative one). Other tentative beakers are not logged.
- Base pose is the logged pose (`episode_log.csv`), not the robot's localized estimate; the camera offset is not used.
- Three seeds at most; the seed 3 result is pending (section 1).
- All runs use the default odometry level and the default Job 13 perception settings (PERCEPTION_CFG, PROVISIONAL values).

## 7. Files

- Script: `experiments/perception_drivein_changes.py` (commit 60bfaf7; the progress log is in dc9dab4 and fbdd42b).
- Runs: `data/logs/drivein/seed1_20261213_074827/`, `data/logs/drivein/seed2_20261213_092030/` (git-ignored).
- Per-record CSV for seeds 1 and 2: `data/logs/drivein/records_seed1_2.csv` (git-ignored).
- Run logs: `data/logs/drivein/log_seed1_20261213_074827.log`, `data/logs/drivein/log_seed2_20261213_092030.log`.
