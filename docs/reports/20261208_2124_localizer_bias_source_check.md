# Localizer bias source check (navigation stage 4, read-only)

Date: 2026-12-08, 21:24. Branch: navigation-localizer. Not pushed.
Script: experiments/localizer_bias_source_check.py. Numbers: data/logs/localizer/bias_source_check_20261208_2123_i/bias_source_check.json (run log beside it).
Kinematic placement and ray casts only; nothing is stepped. No config value and no src/ file changed. The filter's own field and scoring are used; the one counterfactual (a symmetric field) is inside the script only.

## Conclusion

The sideways bias is not the lidar, not the synthetic scans, and not the map's endpoint lookup. It is the estimator.

- A single noise-free scan from the true pose peaks exactly at the true pose at all three poses. So the score does not point away from the truth.
- The score is skewed around the truth. Along the first leg the filter's score is 5 % higher at +2 cm forward than at -2 cm, and 8 % higher at +3 cm. At the final pose it is 6 % higher at 2 cm to the right and 10 % at 3 cm to the right.
- The particle filter reports the weighted mean of a broad cloud, so the cloud moves toward the skewed side. In the perfect-start run the first-leg correction pushes the cloud about 2 cm forward. The 90° turn then carries that forward lead to the robot's right (across about -30 mm by the turn's end). The cloud recovers only part of the way in the second leg. Starting exactly on the true pose still gives 2.5 cm, so this mechanism does not need the start error.
- The 5 cm, 2° start offset adds its own error on top: at the first update the cloud is 3.2 cm to the right and 3.0 cm ahead, and the filter takes most of the run to remove it. Both runs end at about -24 mm across, for different reasons.
- The skew is largest at 2 to 3 cm. The counterfactual symmetric field (penalising a beam that runs past a surface as much as one that stops short) removes most of it at 1 to 2 cm, which points to the field's zero distance inside obstacles. It does not remove all of it at 3 cm, so that attribution is supported but not complete.

Confidence: high that the lidar origin, the synthetic-versus-real mismatch and the endpoint lookup are not the cause (the numbers are in the tables). Medium-high that the estimator's skewed weighting is the mechanism: the skew and its effect on the cloud mean are measured, and the field attribution is partial.

## 1. Lidar origin (check 1)

| Pose | Lidar module origin (x, y), m | Synthetic generator origin, m | Filter origin (particle at truth), m | Differences | Beam 0 world angle: module / synthetic / filter |
|---|---|---|---|---|---|
| A2 final pose | (2.16187, 4.32946) | same | same | 0.0 mm all | 139.40 deg / 139.40 / 139.40, counter-clockwise |
| Staging stance | (0.76686, 0.73800) | same | same | 0.0 mm all | -90.00 deg / -90.00 / -90.00, counter-clockwise |
| Room middle | (0.34200, -0.00314) | same | same | 0.0 mm all | 0.00 deg / 0.00 / 0.00, counter-clockwise |

- Lidar mount in the base frame: (0.34700, 0.00186, 0.06898) m. The lateral offset is 1.9 mm; all three sources use it the same way.
- Direction: every hit of the real scan lies inside its hit geom's box for the counter-clockwise convention (312 of 312 hits at each pose). The clockwise control falls to 1 %, 30 % and 26 %.

Ruled out.

## 2. Score peak, synthetic scans (check 2)

Grid: x and y from -5 cm to +5 cm in 2 mm steps; heading from -2 deg to +2 deg in 0.1 deg steps (51 x 51 x 41 candidates). The grid scoring was verified against the filter's own weights (largest difference 2e-19).

| Pose | Scan | Best x (mm) | Best y (mm) | Best heading (deg) | Along (mm) | Across (mm) | True-pose score / best | Candidates within 1 % of best |
|---|---|---|---|---|---|---|---|---|
| A2 final pose | synthetic | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 1.0000 | 1 |
| Staging stance | synthetic | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 1.0000 | 1 |
| Room middle | synthetic | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 1.0000 | 1 |

Ruled out as a source of the peak position. The score is sharp: at 1 cm off the true pose the score keeps 96 to 99 %, at 3 cm 77 to 91 %, and at 0.5 deg of heading 77 to 83 %.

## 3. Score peak, real lidar scans (check 3)

Noise-free scan from the stage 1 lidar with the robot placed kinematically. Two sets are shown: all usable beams, and only the beams that hit map geometry (the other objects are task objects and loose furniture, which the map leaves out).

| Pose | Scan | Best x (mm) | Best y (mm) | Best heading (deg) | Along (mm) | Across (mm) | True-pose score / best | Candidates within 1 % of best | Usable beams |
|---|---|---|---|---|---|---|---|---|---|
| A2 final pose | real, all | -10.0 | 0.0 | 0.0 | +7.6 | +6.5 | 0.9963 | 50 | 52 |
| A2 final pose | real, map geoms only | -10.0 | 0.0 | 0.0 | +7.6 | +6.5 | 0.9963 | 50 | 49 |
| Staging stance | real, all | 0.0 | -10.0 | 0.0 | +10.0 | 0.0 | 0.9835 | 57 | 52 |
| Staging stance | real, map geoms only | 0.0 | -10.0 | 0.0 | +10.0 | 0.0 | 0.9835 | 57 | 50 |
| Room middle | real, all | 0.0 | -10.0 | 0.0 | 0.0 | -10.0 | 1.0000 | 57 | 52 |
| Room middle | real, map geoms only | 0.0 | -10.0 | 0.0 | 0.0 | -10.0 | 1.0000 | 57 | 51 |

- The real-scan peak sits about 1 cm from the truth at each pose, in a different direction each time (along +7.6 and across +6.5 mm; along +10; across -10 mm). This is at the grid's 1 cm scale, not a consistent 2.5 cm to one side.
- Removing the non-map beams does not change the peak, so the 1 cm shift does not come from task objects or loose furniture.
- The surface is flat near the truth: 50 to 57 candidates lie within 1 % of the best score.

Real-versus-synthetic mismatch: about 1 cm, with no consistent direction. Not the 2.5 cm sideways bias.

## 4. Endpoint bias (check 4)

Distance-grid value at each usable beam's endpoint, with the robot at the true pose (cm).

| Pose | Scan | Beams | Mean | Spread (sd) | Max | Within 1 cm |
|---|---|---|---|---|---|---|
| A2 final pose | synthetic | 58 | 0.000 | 0.000 | 0.00 | 100 % |
| A2 final pose | real, map geoms only | 49 | 0.347 | 0.476 | 1.00 | 100 % |
| A2 final pose | real, all (3 beams off the map) | 52 | 5.10 | 19.4 | 91.0 | 94 % |
| Staging stance | synthetic | 60 | 0.000 | 0.000 | 0.00 | 100 % |
| Staging stance | real, map geoms only | 50 | 0.560 | 0.496 | 1.00 | 100 % |
| Staging stance | real, all (2 beams off the map) | 52 | 4.81 | 23.2 | 159 | 96 % |
| Room middle | synthetic | 60 | 0.000 | 0.000 | 0.00 | 100 % |
| Room middle | real, map geoms only | 51 | 0.392 | 0.488 | 1.00 | 100 % |
| Room middle | real, all (1 beam off the map) | 52 | 1.38 | 7.07 | 51.7 | 98 % |

- Synthetic endpoints read 0 by construction: the generator stops in an occupied cell, and occupied cells have distance 0.
- Real endpoints on map geometry sit 0.35 to 0.56 cm from an occupied cell centre (sd 0.5 cm, max 1 cm, i.e. one cell). That is the 1 cm cell quantisation, a small offset.
- The large spreads come from the 1 to 3 beams per scan that hit task objects or loose furniture, which the map does not contain. The filter's score is little affected, as the peak in section 3 shows.

Small effect. Not the 2.5 cm.

## 5. Estimator (check 5)

The A2 drive with synthetic scans, seed 1001 (the sweep's first seed, filter seed 1002). The sweep measures at the last update, which is 20 mm before the path's end, so the truth used is the true pose at that update.

- Reproduction: error 2.545 cm (along +7.8 mm, across -24.2 mm), the same as the sweep.
- Shape of the cloud at that update (500 particles, effective count 495): one across mode at -17.5 mm holding 59 % of the mass within 1.5 cm; one along mode at +12.5 mm holding 38 %. No second cluster in either direction.
- The weighted mean across is -24.2 mm; the median is -21.5 mm; the best particle is at -12.8 mm with heading error 0.003 deg. The weighted mean sits at the cloud's mass, not between two clusters.
- 90 % of the cloud's weight lies to the right of the truth.

Per-update history. The scan correction moves the cloud's mean very little (0.5 mm per update on average), so the cloud's position is set mostly before each correction.

Across (mm, robot frame, every 5th update):

| Tick | 13 | 76 | 150 | 225 | 300 | 375 | 450 | 525 | 600 | 675 |
|---|---|---|---|---|---|---|---|---|---|---|
| Start 5 cm, 2 deg off | -32 | -27 | -24 | -21 | -33 | -44 | -37 | -32 | -27 | -24 |
| Perfect start | +2 | -3 | -5 | -4 | -15 | -29 | -32 | -28 | -24 | -21 |

Along (mm, robot frame, every 5th update):

| Tick | 13 | 76 | 150 | 225 | 300 | 375 | 450 | 525 | 600 | 675 |
|---|---|---|---|---|---|---|---|---|---|---|
| Start 5 cm, 2 deg off | +30 | +39 | +39 | +37 | +28 | +2 | -11 | -10 | +14 | +8 |
| Perfect start | 0 | +13 | +19 | +22 | +26 | +12 | +3 | +1 | +23 | +13 |

Reading: the perfect-start cloud drifts forward (along) during the first leg, up to about +25 mm; the 90° turn carries that forward lead to the right (across goes to about -30 mm by tick 375); the second leg partly recovers it. The start-offset run has the same shape, with the start error (+30 mm along, -32 mm across at the first update) added.

Correction and prediction, world frame, per segment (mm). "Correction" is the scan step; "motion" is everything between one update's correction and the next update's prediction, which includes resampling (it is not separated):

| Segment | Start offset: correction | Start offset: motion | Perfect start: correction | Perfect start: motion |
|---|---|---|---|---|
| First leg (ticks 0-250) | (-1.1, +2.9) | (-2.7, +11.4) | (+16.1, +10.5) | (+6.7, +5.3) |
| Turn (250-430) | (-4.4, +2.8) | (-2.4, +0.4) | (+2.3, +7.0) | (-2.1, -0.3) |
| Second leg (430-681) | (-5.3, -14.4) | (-20.6, +18.0) | (+3.6, -14.5) | (-21.4, +16.0) |

The first-leg correction for the perfect start is the forward push: about +18 mm along the first leg's heading (49 deg).

Score asymmetry on a noise-free synthetic scan at the true pose (asymmetry = (score at +d - score at -d) / sum; positive means the score is higher ahead or to the left):

| Pose (tick) | Field | Along 1 / 2 / 3 cm | Across 1 / 2 / 3 cm |
|---|---|---|---|
| First leg, middle (125) | filter field | +0.013 / +0.050 / +0.080 | 0.000 / 0.000 / -0.025 |
| First leg, middle (125) | symmetric counterfactual | -0.000 / -0.001 / -0.045 | 0.000 / -0.003 / -0.036 |
| Turn start (250) | filter field | +0.014 / +0.057 / +0.090 | 0.000 / +0.002 / -0.022 |
| Turn start (250) | symmetric counterfactual | -0.001 / -0.003 / -0.038 | 0.000 / +0.003 / -0.017 |
| Turn middle (340) | filter field | +0.010 / +0.032 / +0.071 | -0.010 / -0.027 / -0.045 |
| Turn middle (340) | symmetric counterfactual | -0.029 / -0.035 / -0.033 | +0.013 / +0.018 / +0.020 |
| Second leg, middle (555) | filter field | +0.006 / +0.022 / +0.010 | -0.013 / -0.053 / -0.092 |
| Second leg, middle (555) | symmetric counterfactual | -0.000 / -0.000 / -0.020 | 0.000 / 0.000 / +0.009 |
| Final pose (680) | filter field | +0.006 / +0.025 / +0.013 | -0.014 / -0.057 / -0.100 |
| Final pose (680) | symmetric counterfactual | -0.000 / -0.000 / -0.046 | 0.000 / 0.000 / -0.004 |

Reading: the filter's field favours particles ahead along the path and to the right at the end. Making the field symmetric removes that skew at 1 and 2 cm at almost every pose, so the zero distance inside obstacles is the likely cause. At 3 cm the counterfactual still has a skew (up to 5 %, and at the turn middle the sign is reversed), so the field's zero interior explains most of the skew but not all of it.

## Not done / needs David

- No fix proposed or made. Two changes would address the mechanism and both touch the filter design: the likelihood field (penalise a beam that runs past a surface) and the estimate (the weighted mean of a skewed cloud). Both are your decisions. The best-particle estimate is not a fix either: it is at -12.8 mm here.
- The symmetric field is a counterfactual in this script. It is not validated as a filter option.
- The 3 cm residual skew in the counterfactual is not explained.
- The "motion" column lumps prediction and resampling. The second-leg motion term (about +26 mm along) is not separated and I have not explained it.
- Real scans use the scene-file positions of loose furniture and task objects (no settling, no physics). A settled scene could change the 1 cm real-scan shift.
- The staging pose is TASK_CFG's staging_xy and staging_yaw with the reference pedestal value, not a pose from the pipeline's stance selection.
