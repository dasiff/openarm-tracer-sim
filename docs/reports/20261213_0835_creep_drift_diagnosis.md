# Creep-in drift diagnosis (seed 3 first; other seeds queued)

Date: 2026-12-13, 08:35 UTC. Branch creep-drift-diagnosis (from nav-nopeeking). Read-only item: no change in src/ or config.
Script: experiments/creep_drift_diagnosis.py (commits 750bfe7, 74a9cbe, cc477bf). Logs under data/logs/creep_drift/ (git-ignored).

**Status: INTERIM.** Only seed 3 has usable per-tick data. Seeds 1, 2, 4, 5 have not run. The current seed 3 rerun (tag r4, CAP_GB=6)
is queued in tmux session `creep_drift` and has been waiting for memory admission since 06:58 UTC (another worker holds a 6 GB job; this run
needs 7 GB free). Numbers below come from the earlier seed 3 run (tag r2, CAP_GB=4, same pipeline code, same seed, stopped at the end of
CREEP_IN). They are valid for world positions, heading, and the frame-invariant scan numbers (dot products and norms). Scan sharpness
per cm was logged in the creep-heading frame only, and the bench-frame sharpness is not available from r2.

## What the logs record

Per control tick in CREEP_IN: true pose (ORACLE), the filter's reported pose, the errors in the bench frame (toward = -y, along = +x)
and in the creep frame (along the chosen stance heading, lateral to it), the true heading error, and the odometry-only dead reckoning
from the creep start. Per filter update in CREEP_IN: usable beams (by hit class: bench leg, bench top/frame, other mapped geom, loose
furniture, unmapped), effective particles, prior and posterior against the truth at the scan, the scan-only best position on a
+-10 cm grid (heading at truth), the score of prior, posterior and truth on the same scan, and the score drop for +1 cm.

## Seed 3 (r2): one row

| quantity | value |
|---|---|
| CREEP_IN duration / travel along creep heading | 10.7 s / 192 mm |
| Stance (chosen) | xy (1.130, 1.002), yaw -159.4 deg (not the reference -90 deg) |
| True error to goal at creep start | 206 mm (this is the approach offset: 206 mm behind the goal) |
| True offset from goal line at start (creep lateral) | 9.4 mm (filter estimate: 7.7 mm) |
| True error to goal at end | 19.5 mm (filter estimate 9.8 mm; filter error 11.2 mm at end, worst 13.2 mm) |
| End error split, bench frame (toward / along) | 8.3 mm / 17.6 mm (sliding along the bench dominates) |
| End error split, creep frame (lateral / along creep) | 14.0 mm / about 13.6 mm |
| True heading error at start / end | 0.0015 deg / 0.088 deg |
| Estimated heading error at start | 0.151 deg |
| Lateral drift over the creep (true) | 4.6 mm over 192 mm |
| Lateral drift predicted from TRUE start heading error | 0.0 mm |
| Lateral drift predicted from ESTIMATED start heading error | 0.5 mm |
| Updates in CREEP_IN (all triggered by 5 cm travel) | 5 |
| Usable beams per update (median, min, max) | 52, 52, 52 |
| Effective particles (median, min) | 404, 206; 1 resample |
| Usable beams on mapped fixed geoms | 93% (bench legs 5%, bench top/frame 0%, other mapped 88%) |
| Usable beams on loose furniture (not in the map) | 7% |
| Scan-only best position vs truth (median abs, creep frame) | 2.9 mm along and 2.9 mm lateral; none at the grid edge |
| Score drop for +1 cm, along the creep (toward) | 1.5% (median) |
| Score drop for +1 cm, lateral to the creep | 5.0% (median) |
| Prior error at scan (median abs, creep frame) | 10.6 mm along creep, 3.0 mm lateral |
| Posterior error at scan (median abs) | 10.1 mm along creep, 2.9 mm lateral |
| Score of posterior / truth, prior / truth (median) | 0.991 / 0.984 |
| Filter shift vs scan pull (sum of |shift| vs sum of |pull|) | 1.8 mm vs 45.4 mm |
| Shift over pull (projection ratio) | 0.034 |

## Verdicts (seed 3 only; one seed is not enough to call a general cause)

**(i) Lidar sees only the bench legs near the bench, so sliding along the bench is poorly observed: NOT SUPPORTED for seed 3 as stated.**
- The end error is mostly along the bench (17.6 mm of 19.5 mm in the bench frame), so the error does lie in the direction the brief
  names. But the scan itself is not the cause: 5% of usable beams hit the bench legs, and 93% hit mapped geometry (the room, the cabinet,
  the walls). The scan-only best position is within 3 mm of truth on both axes.
- What is weak is the score's curvature along the creep direction: 1.5% per cm, against 5.0% per cm lateral. The scan barely separates
  positions along the creep direction, so the posterior does not move much along it. This is a shallow-likelihood effect, not a
  bench-leg-only effect.

**(ii) A small heading error makes the creep crooked: NOT SUPPORTED for seed 3.**
- True heading error at the creep start was 0.0015 deg. The lateral drift of 4.6 mm over 192 mm is about 0.0 mm if it came from the true
  heading error, and 0.5 mm from the estimated heading error (0.15 deg). The 2.7 deg example in the brief (10 mm over 0.21 m) did not
  happen here. The heading contributes almost nothing in this seed.
- The lateral change comes from the position estimate, which the controller steers on. The estimate sits about 1.7 mm off in the
  lateral direction at the start and about 4.8 mm at the end (estimate lateral 9.2 mm, truth 14.0 mm).

**(iii) The filter trusts odometry over the scan in slow short moves: SUPPORTED for seed 3, with the caveat in (i).**
- Over 5 updates the filter moved the particles 1.8 mm, while the scan's own pull toward its best position summed to 45 mm (ratio 0.034).
  The posterior score is 0.99 of the truth's, and the prior's is 0.98, so the scan does not prefer the posterior over the prior.
- Because the score is flat within about 1 cm along the creep direction, the small shift may be a flat likelihood as much as an odometry
  bias. The two cannot be separated with this seed. The r4/seed runs and a test with a sharper hit spread are needed.

## Other findings

- The stance for seed 3 faces yaw -159 deg, not the reference -90 deg. The bench-frame split must therefore use the bench normal (-y),
  not the stance heading; the r2 creep-frame and bench-frame numbers differ a lot for this seed (the approach offset is 196 mm along the
  bench and 64 mm toward it).
- 7% of usable beams hit loose furniture, which the map leaves out (the localization map excludes free-jointed bodies). The filter
  scores those beams as if they were mapped. This is a possible bias source, not tested here.

## Run status and problems

- Seed 3 r1 (CAP_GB=4) and seed 1 r1 were killed by SIGTERM (exit 143) during the stance search; seed 3 r2 was not killed (reported above).
  The journal shows sim.slice OOM kills on 05:53, 06:21, 06:22 and 06:51 UTC, so the SIGTERMs are probably OOM-related. Manager rule: pipeline
  episodes need CAP_GB=6. Seed 3 r3 was queued at CAP_GB=4 for 60 minutes and was requeued as r4 at CAP_GB=6 at 06:58 UTC.
- The first seed 2 run (r1) ran without logging CREEP_IN: the phase test compared the orchestrator's text with the bare string CREEP_IN.
  Fixed in 74a9cbe; the r2 run used the fix. The killed run's outputs are not used.
- Process stops: at 05:29 and 05:37 I used `pkill -f` on this script's command lines to stop my own runs. The manager has since ruled
  out pattern kills. The patterns matched only this script's commands, but other workers run the same script, so one of those may have
  matched their run. I did not check this. The r3 loop was stopped by its own tmux session (creep_drift); no r3 pipeline was admitted.
- The r2 summary and CSVs (seed3_r2_*) are kept but superseded: the frame and the creep-column names in r2 were wrong; the world
  positions and the frame-invariant scan numbers are correct.

## Not done

- Seeds 1, 2, 4, 5 (waiting on the same memory admission). The r4 seed 3 run is also waiting. This report will be updated if they finish.
- Bench-frame scan sharpness (r4 logs it in the bench frame).

## Fix candidates (options for David; none chosen)

1. Final stop-and-scan before the arms move: after CREEP_IN, a full scan at rest, with the filter's estimate checked against the
   bench-leg and bench-top hits. PROVISIONAL, not built.
2. Mapped features near the bench: add the bench legs and top to the localization map's weighted set, or add a fixed reference feature
   on the bench approach, so that a creep has a sharp likelihood along the creep direction. PROVISIONAL.
3. Odometry trust: lower the odometry noise weight in short slow moves, or raise the scan weight at the 5 cm update spacing (both change
   the believed model in LOCALIZER_SPECS). PROVISIONAL; needs the r4 seeds to show whether it is a flat likelihood or an odometry bias.
4. Loose-furniture beams: drop beams whose hit is not in the map (7% here). Simple and local. PROVISIONAL.

## Needs a decision

- Which fix candidate to test first, and whether a stop-and-scan before arms-out is allowed in the staging sequence.
- Whether seed 3's stance choice (yaw -159 deg) is the intended staging pose; the reference is -90 deg.
