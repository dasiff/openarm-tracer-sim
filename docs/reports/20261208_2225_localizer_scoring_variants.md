# Localizer scoring variants on real lidar scans (navigation stage 4, read-only)

Date: 2026-12-08, 22:25. Branch: navigation-localizer. Not pushed.
Script: experiments/localizer_variant_comparison_check.py (committed b149f1d before the run; the run is the same script).
Output: data/logs/localizer/variant_comparison_20261208_2215/variant_comparison.json (run log beside it; 265 s).
Real lidar scans (stage 1 lidar, noise on, one seed per odometry seed), robot placed kinematically, nothing stepped. Realistic odometry. Twenty seeds (the pull-in seeds; filter seed = odometry seed + 1). No src/ or config change; the variants are built in the script.

Two things differ from the earlier sweep, and they change the baseline:
- Scan cadence: a scan every 5 control ticks (0.1 s at the 0.02 s tick, 10 Hz, as asked). The earlier sweep used every 15 ticks (0.3 s).
- Scans are real (noise 2 cm), not noise-free synthetic ones.
So the current configuration gives a median of 4.85 cm on the A2 drive here, against 2.61 cm in the synthetic sweep. The comparison between variants is fair (same scans, same seeds); the comparison with the old sweep number is not.

## Conclusion

- The penalised pass-through field (variant 6, or 7 with 0.03 m and 120 beams) removes most of the lean. On the A2 drive the median error falls from 4.85 cm to 0.64 cm, the sideways (across) median from -46.9 mm to +1.2 mm, and 19 of 20 seeds end under 2 cm (20 of 20 for variant 7). Uncertainty stays honest: 100 % of updates have the true error inside twice the reported spread (target 95 %). The spread is generous: a median of 1.8 cm against a median error of 0.6 cm.
- Sharper scoring alone (variants 2 to 5) makes things worse. The error grows (median 6.5 to 8.5 cm on A2), the lean grows with it, and the honest share falls to 27 to 59 %. Narrowing the field without removing its one-sided zero interior makes the cloud confidently wrong.
- Remaining error: median 0.6 cm (A2) and 0.8 cm (long drive), at or under the 1 cm map-cell scale. Worst 2.0 to 2.6 cm. A small steady backward (along-track) lean remains, about -6 mm on A2 and -8 mm on the long drive (mean error vector about equal to the median error, so the error still points one way). It is not the 2.5 cm sideways lean of the current configuration.
- Cost: the penalised field costs nothing extra per update (about 3 ms average either way at 60 beams; the 120-beam variant roughly doubles the time). It resamples more often (12 to 13 times on A2, 68 to 77 on the long drive, against 6 and 33 now), so the cloud is kept thinner.
- Best-scoring particle: under the current field it is much closer to the truth than the weighted mean (1.43 cm against 4.85 cm on A2; across -13.8 mm against -46.9 mm). Under the penalised field the two agree (0.63 cm and 0.64 cm). Information only; the filter's output is unchanged.

Not a fix yet. David decides which variant goes into src/localizer.py and config (see the list at the end).

## Table A: A2 drive (20 seeds, error at each seed's last update)

Honest share and reported spread are over all updates. Time per update is over all updates (wall-clock, this VM; the worst values include OS jitter, the VM was busy).

| Variant | Median pos (cm) | Worst (cm) | Under 2 cm | Median heading (deg) | Median along (mm) | Median across (mm) | Mean error vector (mm) | Median error size (mm) | Honest share | Median reported spread (cm) | Median eff. particles, last update | Resamples (median) | Time/update avg (ms) | Time/update worst (ms) | Best particle median (cm) | Best particle across (mm) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 current: sd 0.04, 60 beams | 4.85 | 5.88 | 0 / 20 | 0.42 | +5.2 | -46.9 | 46.8 | 48.5 | 0.879 | 3.57 | 404 | 6 | 3.07 | 8.68 | 1.43 | -13.8 |
| 2 sharper: sd 0.03, 60 | 6.46 | 7.23 | 0 / 20 | 0.52 | +5.7 | -62.5 | 63.2 | 64.6 | 0.587 | 3.63 | 386 | 6 | 2.97 | 9.38 | 2.47 | -23.1 |
| 3 sharper: sd 0.02, 60 | 8.11 | 9.15 | 0 / 20 | 0.52 | +5.0 | -80.3 | 80.7 | 81.1 | 0.280 | 3.54 | 303 | 6 | 2.94 | 8.05 | 4.88 | -45.7 |
| 4 sharper: sd 0.03, 120 | 6.46 | 7.81 | 0 / 20 | 0.45 | +5.3 | -63.5 | 63.6 | 64.6 | 0.567 | 3.59 | 441 | 6 | 5.50 | 19.16 | 2.64 | -21.8 |
| 5 sharper: sd 0.02, 120 | 8.47 | 9.49 | 0 / 20 | 0.45 | +3.4 | -83.2 | 83.3 | 84.7 | 0.273 | 3.52 | 344 | 6 | 5.80 | 35.20 | 5.61 | -49.4 |
| 6 penalised pass-through: sd 0.04, 60 | 0.64 | 2.57 | 19 / 20 | 0.025 | -5.6 | +1.2 | 6.5 | 6.4 | 1.000 | 1.83 | 331 | 12 | 3.41 | 11.13 | 0.63 | +3.0 |
| 7 penalised pass-through: sd 0.03, 120 | 0.60 | 1.98 | 20 / 20 | 0.023 | -5.9 | +0.2 | 6.1 | 6.0 | 1.000 | 1.72 | 293 | 13 | 5.51 | 13.31 | 0.99 | +1.1 |

## Table B: long drive (20 seeds x metres 4 to 8 = 100 points)

Points: for each seed and each metre from 4 to 8, the update nearest that metre (the diagnosis's rule). Lean = the mean error vector over the 20 seeds at each metre, averaged over metres 4 to 8. Honest share and reported spread are over all updates of the drive. Effective particles and resamples are per run (median over the 20 runs).

| Variant | Median pos (cm) | Worst (cm) | Under 2 cm | Median heading (deg) | Median along (mm) | Median across (mm) | Lean, mean vector metres 4 to 8 (mm) | Median error size (mm) | Honest share | Median reported spread (cm) | Median eff. particles, last update | Resamples per run (median) | Time/update avg (ms) | Time/update worst (ms) | Best particle median (cm) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 current: sd 0.04, 60 | 2.62 | 6.65 | 32 / 100 | 0.21 | +2.3 | -1.3 | 28.7 | 26.2 | 0.929 | 2.74 | 448 | 33 | 3.27 | 16.16 | 1.38 |
| 2 sharper: sd 0.03, 60 | 3.76 | 8.05 | 6 / 100 | 0.26 | +4.6 | -1.2 | 39.8 | 37.6 | 0.800 | 3.00 | 441 | 32 | 3.19 | 12.83 | 1.76 |
| 3 sharper: sd 0.02, 60 | 6.37 | 11.53 | 0 / 100 | 0.33 | +8.1 | +1.5 | 63.0 | 63.7 | 0.415 | 3.25 | 388 | 31 | 3.18 | 17.11 | 3.51 |
| 4 sharper: sd 0.03, 120 | 3.61 | 8.49 | 5 / 100 | 0.26 | +3.8 | -1.0 | 40.1 | 36.1 | 0.784 | 3.00 | 335 | 32 | 5.86 | 19.89 | 1.53 |
| 5 sharper: sd 0.02, 120 | 6.08 | 10.94 | 0 / 100 | 0.34 | +11.8 | +2.3 | 62.6 | 60.8 | 0.405 | 3.25 | 318 | 30 | 5.97 | 30.00 | 3.20 |
| 6 penalised pass-through: sd 0.04, 60 | 0.81 | 2.42 | 97 / 100 | 0.029 | -7.8 | +1.0 | 8.0 | 8.1 | 1.000 | 1.57 | 388 | 68 | 2.95 | 12.78 | 0.95 |
| 7 penalised pass-through: sd 0.03, 120 | 0.77 | 2.23 | 97 / 100 | 0.021 | -7.4 | +0.9 | 8.2 | 7.7 | 1.000 | 1.47 | 312 | 77 | 5.35 | 38.22 | 0.94 |

Lean by metre (mm, mean error vector over seeds), metres 4 to 8: current 16.9, 38.2, 44.1, 26.9, 17.5; penalised variant 6: 9.0, 7.3, 7.8, 8.4, 7.3; penalised variant 7: 9.1, 7.7, 7.7, 8.4, 8.0.

## Checks on the reading

- The current field's lean is steady: the mean error vector (46.8 mm) is about the median error size (48.5 mm), and its direction is across the heading (to the robot's right). The penalised fields' mean vector is also about the median size (6.5 against 6.4 mm), so the remaining error is steady too; it is along-track and backward, not sideways.
- Honest share: the penalised fields are honest by a wide margin (100 %), but partly because the reported spread (about 1.5 to 1.8 cm) is about three times the median error. Target 95 % is met; the spread is conservative.
- Time per update: 2.9 to 3.4 ms average at 60 beams and 5.4 to 6.0 ms at 120 beams; worst values (up to 38 ms) are single updates on a loaded VM and are not a property of the variant.

## Not done / needs David

- Choice of variant: no variant is put into src/localizer.py or config. Variant 6 (0.04 m, 60 beams, the field with the depth inside obstacles) is the simplest of the two good ones; variant 7 (0.03 m, 120 beams) is only slightly tighter on the worst case and costs about 1.6 times the time. Your decision.
- Scan cadence and noise: the baseline here (4.85 cm on A2) is not the earlier sweep's 2.61 cm. Which cadence and noise setting is the reference for the pipeline is a design question.
- The remaining backward lean (about -6 mm on A2, -8 mm on the long drive) is not explained. It is not in the sideways bias and was not part of this task.
- The penalised field resamples about twice as often (68 to 77 times per long drive against 33). I have not checked whether that matters for the cloud's diversity.
- The reported spread of the penalised fields is large against the error (about 3 times); whether the spread should shrink is a separate decision.
- Not tested: a settled physics scene (loose furniture and task objects were in their scene-file positions, as in the earlier checks).
