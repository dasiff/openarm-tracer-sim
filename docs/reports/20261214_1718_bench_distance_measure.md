# Bench distance: measurement (item 3e, measurement part)

Date: 2026-12-14, 17:18 UTC (results section updated when the replay run ends). Branch p3e-distance-measure (from main 2d3e673). Read-only: nothing in src/ or config changed.
Script: experiments/bench_distance_measure.py (commits 6f196df, f014999, b886441, fda1317).
Records: ~/runs/layouts30_shabbat/ (Shabbat rerun, code 9ac34ab, 30 layouts, run 2026-12-11/12). Not in the repo.

## Short answer

- The records cannot give (A) or (B) as asked. Two layouts (09, 14) reached a stance arrival and a creep. The other nine failed in DRIVE on the base clearance (base 40 to 50 mm, minimum 50 mm), so they have no arrival and no creep.
- The records have no true base pose and no localizer update times. The episode log's base columns are the robot's estimate (see "What the records hold"). The truth was taken by replaying each recording (script), for the 2 layouts that reached the creep. That is the 2 layouts used. The 30-layout run is still needed (see "Missing").
- Numbers below are PROVISIONAL. n is 2 arrivals and 2 creeps. Sigmas from 2 values are not a basis for the distances; they show the method runs.

## What the records hold (checked, no run)

| item | in the records? | note |
|---|---|---|
| episode_log.csv, 0.1 s rows, phase, commands | yes | 11 layouts have an episode log (00, 01, 03, 04, 05, 07, 09, 11, 14, 16, 19). The other 19 have none (no stance candidate). |
| base_x, base_y, base_yaw_deg | yes, but ESTIMATE | obs["base_pose"] is the world model's pose; in localizer mode (NAV_CFG base_pose_source = "localizer", the config default at 9ac34ab) it is the localizer's estimate (src/world_model.py 439/488, src/base_pose_source.py). A comment in src/control_loop.py (line 1149) still says "sim truth"; that comment is stale. |
| true base pose | no | no truth column anywhere in the layout folders. |
| localizer update log (localizer_log.npz, per update) | no | not written by the Shabbat runs. |
| CREEP_IN phase | layouts 09 and 14 only | 09: DRIVE 20.5 to 40.4 s, CREEP_IN 40.4 to 50.7 s. 14: DRIVE 21.3 to 46.3 s, CREEP_IN 46.3 to 56.8 s. |
| arrival_at_end_of_drive, base_pose_error_at_handoff | yes, but estimate minus TARGET | these are the estimate's distance to the staging target, not estimate minus truth. |
| DRIVE outcome | 9 of 11 failed | "DRIVE: clearance too small (base 39.5 to 49.8 mm; minimums 50 / 30 mm)" in layouts 00, 01, 03, 04, 05, 07, 11, 16, 19. No arrival. |

Estimate-to-target values from the summaries (not est minus truth):

| layout | arrival pos err (mm) | arrival yaw err (deg) | handoff: along / lateral (mm), pos err (mm), yaw (deg) |
|---|---|---|---|
| 09 | 5.36 | 0.104 | +3.36 / -2.57, 4.23, 0.217 |
| 14 | 9.73 | 0.115 | +4.06 / -3.41, 5.30, -0.057 |

## Missing (exactly)

1. True base pose at the arrival and during CREEP_IN. Not in the records. The replay (below) supplies it for layouts 09 and 14.
2. Localizer update times and the estimate at each update. Not in the records. The 0.1 s log cannot separate a scan jump from the odometry drift between updates, so B uses a proxy (see Method). A per-update log needs a run that writes localizer_log.npz.
3. Arrivals. Only 2 of 30 layouts reached the stance. A 30-layout run with the current DRIVE clearance gives at most 2 arrivals again. Whether DRIVE should stop short for the clearance is David's call, not measured here.

## Method

- Truth: the recording is replayed (src/replay.py, video off, verify off) and the base pose (src/oracle.base_pose) is read at every tick. Time-matched to the episode log's sim_time.
- Replay fidelity: the recording's own settle check cannot pass (the meta has no base_pose_source flag, so the exact check applies and fails on 1e-6 level differences at settle). The replay therefore pins the stand-in base pose and turns the check off, and the script reports the share of tick hashes equal to the recording and the base position difference at each recorded checkpoint. These fidelity numbers are the error bound on the truth.
- Goal (creep goal = staging pose): the estimate at the handoff plus the summary's handoff error (along, lateral, yaw).
- Arrival: the end of DRIVE. Error = estimate minus truth. Along = the goal heading (the stance heading; taken as the bench normal, an assumption), lateral, and heading.
- Creep: d = distance along the goal heading to the goal (positive = short of it). Jump proxy = change of estimated d minus change of true d between 0.1 s rows. Overshoot = max(0, -true d), i.e. how far the true base is past the aim. Combined = jump + overshoot per row.
- sigma: sample standard deviation (ddof 1). Percentiles by linear interpolation.
- Constants (PROVISIONAL, from the brief, not config): planned standoff 15 mm, 3 sigma margin.

## Results

Status at 17:56 UTC: the replay run is queued, not run. It was started at 16:17 UTC through run_capped at CAP_GB=6 (alone, as the brief asks) and has waited since for the 6 GB slot behind other workers' jobs. Its tmux session is bd3e_20261214_161712 and its log is data/logs/bench_distance/run_20261214_161712.log. Earlier attempts failed on code faults, fixed in commits f014999, b886441 and fda1317: the replay needed a localizer (pinned the stand-in), the recorded settle check cannot pass (the recording's meta has no localizer flag, so the check is off and the divergence is measured), and the Shabbat code tree has no tolerance helpers (the base index is computed in the script).

When it finishes, the numbers are in data/logs/bench_distance/summary.json (per layout: arrival along, lateral, heading; creep jump, overshoot and combined samples with n; replay divergence: share of tick hashes equal, first mismatch tick, base position difference at checkpoints). This section is then to be filled from that file.

No sigma, planned distance or alarm distance is given yet. With two arrivals and two creeps, any value would be a placeholder, not a number to use.

## Needs a decision

- Whether DRIVE should end short of the arrival when the clearance check fails at 40 to 50 mm (9 of 11 layouts). This is what limits the arrival count.
- Whether the estimate's "along the bench normal" equals the stance heading (assumed here).
- Whether the planned final distance is the staging pose (aim used here) or a 15 mm standoff from the bench edge (the brief's formula). The records do not give the bench edge position.
- Whether a localizer update log should be written in every run (needed for B).

## Not run

- The 30-layout measurement (needs truth replays for all layouts with a DRIVE; only 2 have an arrival).
- A per-update jump measurement (no update log).
- Any change to the controller or the localizer.
