# Read-only investigation, Dec 22 2026 (branch postplace-fix 26a3a023). Nothing in src/, tests, config or the decisions log was changed.

## Part A. Candidate: depth only from pixels predicted to be on the outer side wall

### Plain-language result
- The candidate removes the steep-view bias. In the offline renders (true pose) it is within +0.2 to +1.4 mm of the true centre at every elevation 30-60 deg and for an empty, half-full and full beaker (worst single look 3.5 mm). The current formula goes from -3.5 mm (30 deg) to +49.8 mm (60 deg) when empty; the open-top 2 mm model is good when empty but off by -23 mm (half full) and -60 mm (full) at 60 deg, because the opaque contents become the nearest surface.
- On the 199 saved held looks it brings seed 3 from +41.6 mm to +17.1 mm, pooled from +13.8 to +5.6 mm, and gives 0 disagreeing looks (no false slips) in all three seeds (current formula: seed 3 has 19 disagreeing looks, 4 triggers).
- What is left (+17 mm seed 3, -12 mm seed 1) is the estimated pose's own error passed straight through. Wall depth cannot see height, and a vertical error v shows up as about v*sin(elevation) along the ray. With the pose wrong by 4 cm the candidate is worse than the current formula (render study: median -12 mm, worst 36 mm; saved looks: p95 47 mm, 22 % of looks have fewer than 50 pixels, so no estimate).
- Pixels: of about 650 central-box pixels, the predicted-outer pixels fall from 646 (30 deg) to 234 (60 deg). Median per saved held look: 308 (min 49), current formula 505.
- Needs from the catalogue: the candidate works with the existing solid cylinder (it only needs the outer wall), no open-top flag. It does use the study gate (3 sd, the existing slip_gate_sigma value) and the 50-pixel minimum (existing depth_min_clear_px).

### Detail tables
Full tables are in a1_tables.md (saved looks) and a2_tables.md (renders); copied below.

## A1. Candidate scored on the saved held looks (199 looks; errors in mm against the true centre; robot view: fingers and background are in the image, the candidate rejects them by prediction)
Along the ray: median signed / p95 abs / worst abs. Sideways: median / p95 / worst. 'no estimate' = fewer than depth_min_clear_px (50) pixels left; those looks give no held look (the slip rule ignores them).

### pooled
| variant | looks with an estimate / looks | along (median / p95 / worst) | sideways (median / p95 / worst) | pixels used per look (median, min) |
|---|---|---|---|---|
| current formula | 199 / 199 | +13.8 / 71.1 / 80.7 | 18.8 / 30.8 / 37.7 | 505, 176 |
| model offset, solid catalogue cylinder | 199 / 199 | +16.9 / 68.8 / 77.8 | 18.8 / 30.8 / 37.7 | 472, 173 |
| model offset, open-top 2 mm (not in catalogue) | 199 / 199 | +2.2 / 20.3 / 35.6 | 18.8 / 30.8 / 37.7 | 472, 173 |
| CANDIDATE: outer-wall pixels gated at 3 depth-sd, shape-predicted offset | 198 / 199 | +5.6 / 22.4 / 27.5 | 18.7 / 30.9 / 37.7 | 308, 49 |
| candidate pixels, current formula (median + half width) | 198 / 199 | +3.4 / 18.1 / 28.5 | 18.7 / 30.9 / 37.7 | 308, 49 |
| candidate, gate 2 depth-sd | 198 / 199 | +4.1 / 19.2 / 24.3 | 18.7 / 30.9 / 37.7 | 281, 42 |
| candidate, no depth gate | 199 / 199 | +8.0 / 21.8 / 29.6 | 18.8 / 30.8 / 37.7 | 338, 50 |

### seed 1
| variant | looks with an estimate / looks | along (median / p95 / worst) | sideways (median / p95 / worst) | pixels used per look (median, min) |
|---|---|---|---|---|
| current formula | 70 / 70 | +3.2 / 26.1 / 33.3 | 17.0 / 22.0 / 28.3 | 486, 230 |
| model offset, solid catalogue cylinder | 70 / 70 | -2.8 / 23.9 / 26.2 | 17.0 / 22.0 / 28.3 | 444, 215 |
| model offset, open-top 2 mm (not in catalogue) | 70 / 70 | -2.8 / 20.2 / 25.1 | 17.0 / 22.0 / 28.3 | 444, 215 |
| CANDIDATE: outer-wall pixels gated at 3 depth-sd, shape-predicted offset | 70 / 70 | -11.9 / 22.0 / 25.2 | 17.0 / 22.0 / 28.3 | 318, 194 |
| candidate pixels, current formula (median + half width) | 70 / 70 | -4.5 / 14.3 / 17.0 | 17.0 / 22.0 / 28.3 | 318, 194 |
| candidate, gate 2 depth-sd | 70 / 70 | -8.5 / 19.3 / 22.7 | 17.0 / 22.0 / 28.3 | 284, 164 |
| candidate, no depth gate | 70 / 70 | -2.8 / 20.2 / 25.1 | 17.0 / 22.0 / 28.3 | 382, 215 |

### seed 2
| variant | looks with an estimate / looks | along (median / p95 / worst) | sideways (median / p95 / worst) | pixels used per look (median, min) |
|---|---|---|---|---|
| current formula | 66 / 66 | +6.8 / 20.4 / 28.6 | 24.9 / 32.7 / 37.7 | 400, 176 |
| model offset, solid catalogue cylinder | 66 / 66 | +7.8 / 26.3 / 36.2 | 24.9 / 32.7 / 37.7 | 395, 173 |
| model offset, open-top 2 mm (not in catalogue) | 66 / 66 | +6.9 / 16.4 / 19.9 | 24.9 / 32.7 / 37.7 | 395, 173 |
| CANDIDATE: outer-wall pixels gated at 3 depth-sd, shape-predicted offset | 66 / 66 | +6.1 / 17.5 / 22.7 | 24.9 / 32.7 / 37.7 | 352, 173 |
| candidate pixels, current formula (median + half width) | 66 / 66 | +3.7 / 18.7 / 20.2 | 24.9 / 32.7 / 37.7 | 352, 173 |
| candidate, gate 2 depth-sd | 66 / 66 | +4.7 / 16.5 / 18.8 | 24.9 / 32.7 / 37.7 | 325, 168 |
| candidate, no depth gate | 66 / 66 | +6.7 / 17.9 / 23.5 | 24.9 / 32.7 / 37.7 | 364, 173 |

### seed 3
| variant | looks with an estimate / looks | along (median / p95 / worst) | sideways (median / p95 / worst) | pixels used per look (median, min) |
|---|---|---|---|---|
| current formula | 63 / 63 | +41.6 / 73.7 / 80.7 | 16.1 / 22.4 / 26.4 | 674, 391 |
| model offset, solid catalogue cylinder | 63 / 63 | +41.4 / 71.1 / 77.8 | 16.1 / 22.4 / 26.4 | 674, 391 |
| model offset, open-top 2 mm (not in catalogue) | 63 / 63 | -0.2 / 21.4 / 35.6 | 16.1 / 22.4 / 26.4 | 674, 391 |
| CANDIDATE: outer-wall pixels gated at 3 depth-sd, shape-predicted offset | 62 / 63 | +17.1 / 23.2 / 27.5 | 16.0 / 22.2 / 26.4 | 231, 49 |
| candidate pixels, current formula (median + half width) | 62 / 63 | +12.6 / 19.7 / 28.5 | 16.0 / 22.2 / 26.4 | 231, 49 |
| candidate, gate 2 depth-sd | 62 / 63 | +15.1 / 20.0 / 24.3 | 16.0 / 22.2 / 26.4 | 209, 42 |
| candidate, no depth gate | 63 / 63 | +17.3 / 26.0 / 29.6 | 16.1 / 22.4 / 26.4 | 245, 50 |

### What the candidate's selected pixels really hit (truth labels, share of selected pixels %)
| seed | outer | inner | rim | inside bottom | finger | hand | arm | background | unlabelled | selected px (total) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 89.4 | 1.8 | 8.7 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 22355 |
| 2 | 98.3 | 0.1 | 1.5 | 0.0 | 0.0 | 0.0 | 0.0 | 0.1 | 0.0 | 23676 |
| 3 | 98.3 | 0.1 | 1.6 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 14804 |

## C-type table for the candidate: false slips (3 sd of the look's sd 17.5 mm median; reset at each grasp)
Each cell: longest run / times 3 in a row / disagreeing looks / looks with an estimate (of held looks)
| variant | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| current formula | 0 / 0 / 0 / 70 of 70 | 0 / 0 / 0 / 66 of 66 | 3 / 4 / 19 / 63 of 63 |
| model offset, solid catalogue cylinder | 0 / 0 / 0 / 70 of 70 | 0 / 0 / 0 / 66 of 66 | 3 / 3 / 17 / 63 of 63 |
| model offset, open-top 2 mm (not in catalogue) | 0 / 0 / 0 / 70 of 70 | 0 / 0 / 0 / 66 of 66 | 0 / 0 / 0 / 63 of 63 |
| CANDIDATE: outer-wall pixels gated at 3 depth-sd, shape-predicted offset | 0 / 0 / 0 / 70 of 70 | 0 / 0 / 0 / 66 of 66 | 0 / 0 / 0 / 62 of 63 |
| candidate pixels, current formula (median + half width) | 0 / 0 / 0 / 70 of 70 | 0 / 0 / 0 / 66 of 66 | 0 / 0 / 0 / 62 of 63 |
| candidate, gate 2 depth-sd | 0 / 0 / 0 / 70 of 70 | 0 / 0 / 0 / 66 of 66 | 0 / 0 / 0 / 62 of 63 |
| candidate, no depth gate | 0 / 0 / 0 / 70 of 70 | 0 / 0 / 0 / 66 of 66 | 0 / 0 / 0 / 63 of 63 |

## A3 (saved looks). The estimated beaker pose off by 1, 2 and 4 cm (6 directions: along the ray, image-right, vertical, both signs; 199 looks x 6)
Pooled over looks and directions. along: median signed / p95 abs / worst abs (mm); sideways is unchanged by the pose (the ray is the detection's). 'pixels' = median pixels used.
| variant | offset | along (median / p95 / worst) | pixels (median) | looks without an estimate % |
|---|---|---|---|---|
| model offset, solid catalogue cylinder | 0 | +16.9 / 68.8 / 77.8 | 472 | 0.0 |
| | 1 cm | +16.3 / 68.4 / 79.1 | 470 | 0.0 |
| | 2 cm | +15.1 / 68.5 / 82.5 | 465 | 0.0 |
| | 4 cm | +10.4 / 71.0 / 100.0 | 426 | 3.9 |
| model offset, open-top 2 mm (not in catalogue) | 0 | +2.2 / 20.3 / 35.6 | 472 | 0.0 |
| | 1 cm | +4.1 / 23.5 / 45.7 | 470 | 0.0 |
| | 2 cm | +2.6 / 33.1 / 64.4 | 465 | 0.0 |
| | 4 cm | -5.0 / 51.4 / 85.0 | 426 | 3.9 |
| CANDIDATE: outer-wall pixels gated at 3 depth-sd, shape-predicted offset | 0 | +5.6 / 22.4 / 27.5 | 308 | 0.5 |
| | 1 cm | +3.4 / 26.4 / 39.4 | 299 | 1.6 |
| | 2 cm | -0.5 / 32.8 / 41.6 | 271 | 3.8 |
| | 4 cm | -5.0 / 47.3 / 68.3 | 140 | 22.0 |
| candidate pixels, current formula (median + half width) | 0 | +3.4 / 18.1 / 28.5 | 308 | 0.5 |
| | 1 cm | +2.5 / 19.3 / 37.3 | 299 | 1.6 |
| | 2 cm | +2.6 / 20.7 / 33.0 | 271 | 3.8 |
| | 4 cm | +7.3 / 34.6 / 68.2 | 140 | 22.0 |
| candidate, no depth gate | 0 | +8.0 / 21.8 / 29.6 | 338 | 0.0 |
| | 1 cm | +7.0 / 26.6 / 42.6 | 331 | 1.6 |
| | 2 cm | +5.9 / 33.2 / 69.5 | 316 | 3.5 |
| | 4 cm | +5.0 / 48.4 / 80.6 | 283 | 17.3 |
## A2. Offline renders, true pose as the estimate (error along the ray in mm vs the true centre: median signed / p95 abs / worst abs over 30 noise draws)
Detection box = exact silhouette; the box-centre ray's sideways miss is the same for all variants (median over elevations shown in the count table).

### beaker empty
| variant | 30 deg | 35 deg | 40 deg | 45 deg | 50 deg | 55 deg | 60 deg |
|---|---|---|---|---|---|---|---|
| current formula | -3.5 / 4.5 / 5.0 | -1.0 / 2.1 / 2.5 | +2.3 / 4.1 / 4.2 | +6.9 / 8.3 / 8.7 | +12.2 / 14.1 / 14.4 | +22.8 / 25.8 / 26.9 | +49.8 / 52.4 / 52.9 |
| open-top 2 mm model (not in catalogue) | +0.2 / 1.5 / 1.9 | +0.3 / 1.6 / 1.8 | +0.4 / 2.0 / 2.1 | +1.4 / 2.7 / 3.0 | +2.3 / 4.1 / 4.4 | +7.7 / 10.4 / 11.5 | -4.2 / 6.9 / 7.6 |
| solid catalogue model offset | +0.3 / 1.6 / 2.0 | +3.8 / 5.0 / 5.3 | +9.2 / 10.8 / 10.9 | +15.2 / 16.5 / 16.8 | +21.2 / 22.9 / 23.2 | +33.3 / 36.1 / 37.1 | +59.1 / 61.5 / 62.0 |
| CANDIDATE (outer-wall pixels, gate 3 sd, shape offset) | +0.5 / 1.8 / 2.1 | +0.2 / 1.2 / 1.8 | +0.8 / 1.8 / 1.9 | +1.0 / 2.4 / 3.1 | +0.9 / 2.5 / 2.7 | +1.4 / 3.1 / 3.3 | +1.3 / 2.7 / 3.3 |
| candidate pixels, current formula | -3.2 / 4.3 / 4.6 | -2.4 / 3.4 / 3.5 | -2.2 / 3.5 / 4.3 | -2.0 / 4.4 / 4.6 | -3.4 / 4.5 / 4.8 | -4.3 / 5.9 / 6.3 | -4.6 / 6.9 / 7.2 |
| candidate, no gate | +0.5 / 1.8 / 2.1 | +0.2 / 1.2 / 1.8 | +0.8 / 1.9 / 1.9 | +1.0 / 2.4 / 3.1 | +1.0 / 2.5 / 2.7 | +1.4 / 3.1 / 3.3 | +1.3 / 2.7 / 3.3 |

### beaker half full
| variant | 30 deg | 35 deg | 40 deg | 45 deg | 50 deg | 55 deg | 60 deg |
|---|---|---|---|---|---|---|---|
| current formula | -3.5 / 4.4 / 5.1 | -1.0 / 1.9 / 2.6 | +3.1 / 3.8 / 4.9 | +7.0 / 8.8 / 9.2 | +12.8 / 14.1 / 14.3 | +20.1 / 23.2 / 23.8 | +29.5 / 31.7 / 32.0 |
| open-top 2 mm model (not in catalogue) | +0.1 / 1.4 / 1.4 | +0.4 / 1.3 / 1.8 | +1.1 / 1.8 / 2.8 | +1.4 / 3.1 / 3.5 | +2.9 / 4.1 / 4.3 | +5.1 / 8.1 / 8.6 | -23.0 / 24.8 / 25.3 |
| solid catalogue model offset | +0.2 / 1.5 / 1.5 | +3.8 / 4.7 / 5.2 | +9.9 / 10.6 / 11.5 | +15.2 / 16.9 / 17.3 | +21.7 / 22.9 / 23.1 | +30.8 / 33.7 / 34.2 | +40.2 / 42.2 / 42.5 |
| CANDIDATE (outer-wall pixels, gate 3 sd, shape offset) | +0.5 / 1.7 / 1.7 | +0.3 / 1.5 / 1.6 | +0.8 / 1.6 / 2.2 | +0.6 / 1.7 / 2.5 | +1.0 / 2.8 / 3.4 | +1.2 / 2.6 / 2.8 | +0.9 / 2.6 / 2.7 |
| candidate pixels, current formula | -3.1 / 4.1 / 4.8 | -2.3 / 3.5 / 3.9 | -2.2 / 3.6 / 4.5 | -2.4 / 3.6 / 3.9 | -3.3 / 4.3 / 4.7 | -4.5 / 6.3 / 6.6 | -4.9 / 6.3 / 6.7 |
| candidate, no gate | +0.5 / 1.6 / 1.7 | +0.3 / 1.4 / 1.6 | +0.7 / 1.6 / 2.2 | +0.6 / 1.7 / 2.5 | +1.1 / 2.9 / 3.5 | +1.3 / 2.6 / 2.8 | +1.0 / 2.6 / 2.9 |

### beaker full
| variant | 30 deg | 35 deg | 40 deg | 45 deg | 50 deg | 55 deg | 60 deg |
|---|---|---|---|---|---|---|---|
| current formula | -3.3 / 4.4 / 4.5 | -3.6 / 4.5 / 4.8 | -4.5 / 5.9 / 6.4 | -5.5 / 7.0 / 7.7 | -7.3 / 8.4 / 8.8 | -9.1 / 9.9 / 10.4 | -9.8 / 10.8 / 11.0 |
| open-top 2 mm model (not in catalogue) | +0.3 / 1.3 / 1.6 | -2.0 / 2.9 / 3.2 | -6.0 / 7.2 / 7.7 | -10.2 / 11.6 / 12.3 | -15.8 / 16.9 / 17.2 | -22.0 / 22.8 / 23.2 | -59.7 / 60.5 / 60.8 |
| solid catalogue model offset | +0.4 / 1.3 / 1.7 | +1.4 / 2.5 / 3.2 | +2.8 / 3.7 / 3.8 | +3.6 / 4.4 / 4.5 | +3.0 / 4.0 / 4.3 | +3.6 / 4.8 / 5.2 | +3.6 / 4.3 / 5.2 |
| CANDIDATE (outer-wall pixels, gate 3 sd, shape offset) | +0.7 / 1.5 / 1.8 | +0.5 / 1.4 / 2.4 | +1.0 / 1.8 / 2.0 | +0.6 / 1.6 / 1.8 | +1.2 / 2.3 / 2.8 | +1.2 / 2.8 / 3.5 | +0.9 / 3.1 / 3.2 |
| candidate pixels, current formula | -2.9 / 3.9 / 4.0 | -2.0 / 3.0 / 3.9 | -1.9 / 3.2 / 3.8 | -2.4 / 3.5 / 4.4 | -3.1 / 4.7 / 5.6 | -4.5 / 5.7 / 6.4 | -4.9 / 6.0 / 7.3 |
| candidate, no gate | +0.6 / 1.5 / 1.8 | +0.4 / 1.4 / 2.4 | +1.0 / 1.9 / 2.0 | +0.5 / 1.6 / 1.8 | +1.2 / 2.3 / 3.0 | +1.2 / 2.9 / 3.7 | +1.1 / 3.1 / 3.2 |

## A3. Pixels left per elevation (central 50 % of the box; true pose as the estimate)
pred outer = pixels the catalogue shape predicts to be outer side wall; candidate = those that also match the predicted depth within 3 depth-sd (needs >= 50); true wall = pixels whose geom is a wall segment (any face); contents = pixels on the opaque contents.
| fill | elevation | central px | predicted outer | candidate used | true wall px | contents px | box w x h px |
|---|---|---|---|---|---|---|---|
| empty | 30 | 660 | 646 | 645 | 660 | 0 | 38 x 63 |
| empty | 35 | 640 | 570 | 570 | 640 | 0 | 40 x 64 |
| empty | 40 | 660 | 514 | 513 | 660 | 0 | 40 x 63 |
| empty | 45 | 660 | 454 | 454 | 660 | 0 | 40 x 63 |
| empty | 50 | 640 | 374 | 373 | 640 | 0 | 40 x 62 |
| empty | 55 | 600 | 294 | 293 | 600 | 0 | 40 x 60 |
| empty | 60 | 600 | 234 | 234 | 560 | 0 | 40 x 58 |
| half full | 30 | 660 | 646 | 645 | 660 | 0 | 38 x 63 |
| half full | 35 | 640 | 570 | 568 | 640 | 0 | 40 x 64 |
| half full | 40 | 660 | 514 | 512 | 660 | 0 | 40 x 63 |
| half full | 45 | 660 | 454 | 453 | 603 | 54 | 40 x 63 |
| half full | 50 | 640 | 374 | 374 | 505 | 131 | 40 x 62 |
| half full | 55 | 600 | 294 | 293 | 388 | 209 | 40 x 60 |
| half full | 60 | 600 | 234 | 233 | 311 | 285 | 40 x 58 |
| full | 30 | 660 | 646 | 646 | 658 | 0 | 38 x 63 |
| full | 35 | 640 | 570 | 567 | 588 | 49 | 40 x 64 |
| full | 40 | 660 | 514 | 513 | 531 | 125 | 40 x 63 |
| full | 45 | 660 | 454 | 450 | 475 | 182 | 40 x 63 |
| full | 50 | 640 | 374 | 372 | 396 | 240 | 40 x 62 |
| full | 55 | 600 | 294 | 293 | 317 | 280 | 40 x 60 |
| full | 60 | 600 | 234 | 233 | 257 | 339 | 40 x 58 |

## A3. Estimated pose off by 1, 2, 4 cm (6 directions x 30 draws; along-ray error mm: median signed / p95 abs / worst abs; pooled over the elevations 30-60 and the three fills)
| variant | 0 | 1 cm | 2 cm | 4 cm | candidate looks without an estimate at 4 cm % |
|---|---|---|---|---|---|
| current formula | -0.5 / 31.7 / 52.9 | -0.5 / 31.7 / 52.9 | -0.5 / 31.7 / 52.9 | -0.5 / 31.7 / 52.9 | 0.0 |
| open-top 2 mm model (not in catalogue) | +0.1 / 24.8 / 60.8 | -1.0 / 41.4 / 61.7 | -3.5 / 34.9 / 63.3 | -11.8 / 40.7 / 65.0 | 0.0 |
| solid catalogue model offset | +4.6 / 42.2 / 62.0 | +4.4 / 41.8 / 62.4 | +3.8 / 41.7 / 62.7 | +2.4 / 40.1 / 63.0 | 0.0 |
| CANDIDATE (outer-wall pixels, gate 3 sd, shape offset) | +0.8 / 2.5 / 3.5 | -0.4 / 8.8 / 13.0 | -2.8 / 16.8 / 23.1 | -12.0 / 30.9 / 36.1 | 4.9 |
| candidate pixels, current formula | -3.0 / 5.6 / 7.3 | -3.0 / 6.6 / 10.5 | -3.2 / 7.9 / 12.3 | -1.7 / 20.0 / 27.6 | 4.9 |
| candidate, no gate | +0.8 / 2.5 / 3.7 | -0.0 / 8.7 / 12.8 | -0.4 / 16.5 / 23.1 | -1.8 / 27.8 / 35.6 | 4.8 |

### largest |signed along error| at 4 cm over the 6 directions and 30 draws (mm), by elevation, full beaker
| elevation | current | candidate | open-top 2 mm model |
|---|---|---|---|
| 30 | 4.5 | 23.4 | 39.6 |
| 45 | 7.7 | 33.0 | 43.9 |
| 60 | 11.0 | 30.5 | 65.0 |

### Direction of the 4 cm pose error: median signed along-ray error of the candidate (mm), pooled over elevations and fills
| pose error direction (belief minus truth) | candidate | candidate pixels, current formula | open-top 2 mm model | solid model offset |
|---|---|---|---|---|
| along the ray, +4 cm (belief farther) | +11.3 | +8.8 | -1.8 | +4.0 |
| image-right, +4 cm | -13.3 | -1.4 | -11.7 | -7.6 |
| vertical, +4 cm (belief higher) | -25.9 | -5.3 | -17.0 | -15.3 |
| along the ray, -4 cm | -11.4 | -18.6 | +1.3 | +5.4 |
| image-right, -4 cm | -13.1 | -1.2 | -12.0 | -7.4 |
| vertical, -4 cm | +26.4 | +12.2 | -37.8 | +6.2 |
### A4. Reconciling the seed 3 example distances with the +41.6 mm
The medians quoted (M 0.4924, true front 0.4366, true centre 0.4805, width 96.0 mm) are medians over 63 looks taken at different camera distances (M 0.407-0.548, centre 0.420-0.565), so their differences are not the per-look differences. Per look the error is exactly

  total = M*n + radius - Rc = (M - Zc)*n + radius + (Zc*n - Rc)

Median per-look values: M - Zc = -7.4 mm (median depth is only 7 mm in front of the centre depth, about 40 mm behind the true front), n = 1.139, radius = width/2 = 48.0 mm, Zc*n - Rc = -1.1 mm. Check: -7.4*1.139 + 48.0 - 1.1 = +38.5, per-look medians do not add exactly (medians of sums), the median of the sums is +41.6. The code adds the whole half-width (48 mm) while the depth median already sits partway to the centre, so the error is about 48 - 7 = 41. Per-look worked examples (mm; quantiles of the error): +16.8 (M-Zc -21.1, radius 39.2), +23.2, +28.4, +41.6, +65.3, +72.6, +80.7 (M-Zc +15.9, radius 60.6). Error correlates 0.93 with the share of accepted pixels on inner wall, rim and inside bottom.
Extra finding: the box width the code converts is wider than the beaker. Using the true silhouette of the beaker labels, the width at the silhouette-edge depth would be 78.8 / 83.4 / 96.7 mm for seeds 1/2/3 (the beaker is 70 mm), and the code uses 76.7 / 78.7 / 96.0 mm. So the radius is overestimated by 4-13 mm in seed 1/2 and 13 mm in seed 3; part of this is the steep view (the rim and open top add silhouette width/height) and part the detector box offset/blur. I did not separate those further (not asked).

## Part B. Bare-position slip sighting read as sd 0 (robot_moves.py:103-107)

### Plain-language result
- Where: `_look_of` (robot_moves.py:103-107) turns each item of `slip_seen` into (position, sd). A `(pos, sigma)` tuple keeps its sd; anything else (a bare 3-vector, the pre-M1004 form) gets sd 0.0. It is used in one place, the camera slip rule in `_held_tick` (robot_moves.py:352): a look disagrees when `|look - (pad + offset)| > slip_gate_sigma (3.0) x sd`. With sd 0 the gate is 0 mm, so ANY bare look disagrees, even one 1 mm away.
- Who creates bare positions: only `experiments/perception_robot_moves_test.py` (check 4 passes `slip=[p + off + 1 cm]` and `slip=[far_sight]`). The real source (`source.py:250`) appends `(s.pos, float(s.sigma_m))`, so every real look carries its own sd. Nothing else in src/ or experiments/ builds a bare look (grep).
- Effect in seeds 1-3: none. Sighting logs of the held-depth runs: `camera_disagrees` notes 0 / 0 / 19 for seeds 1 / 2 / 3. The 19 in seed 3 are real-sd looks that disagreed because of the held-depth bias (Part A), not bare looks.
- Why the checks fail (raw log: logs/robot_moves_26a3a023.log, 5 FAIL):
  - Check 4, four assertions: the test sends one 1 cm look per tick for 40 ticks. Bare, so sd 0, every tick disagrees; the third in a row (`slip_looks_n` 3) triggers `drop:slip` at tick 3 (hand 0.0075 m along). After the drop the object is not held: the estimate stays at the drop point (0.3875, 0.1175, 0.9) and does not follow the hand, sd is the drop sd (pad height 0.95 / reach_sd_n 2 = 0.475, not 0.005), and the later "10 cm" look finds nothing held, so no event. The "after the slip" assertion fails for the same reason. (The "slip is a drop: look_needed and unsettled" assertion passes, because the early drop already made it so.)
  - Check 5 (1 assertion, "estimate at the hand's last position") is NOT caused by the bare look: the test expects the estimate at the bare pad; since M1002 (commit e4100059) a drop puts the object at pad + grasp offset (here z 1.1 versus the pad's 1.15: offset -0.05 m). It fails identically however the bare look is read.
- Test with a scratch monkeypatch (no repo edit; `b_patch_run.py`) that reads a bare look at a chosen sd:

| bare look read as | check 4 results | check 5 |
|---|---|---|
| 0.0 (today) | 4 FAIL, 1 pass | FAIL |
| slip_sd_m 0.005 (gate 15 mm) | the 1 cm / hold-sd / follow assertions pass; 3 FAIL remain: "10 cm away is a slip" (one far look is only logged now, a slip needs 3 looks in a row), "estimate at hand's last position", "slip is a drop" | FAIL |
| grasp_centred_sd_m 0.001 (gate 3 mm) | same as 0.0: a 1 cm look still disagrees, 5 FAIL | FAIL |

- Existing config values that could apply (listed, not chosen): slip_sd_m 0.005 (gate 15 mm; a 1 cm look passes); grasp_centred_sd_m 0.001 (gate 3 mm: 1 cm look disagrees); the depth locator's per-look sd (sigma_base_m 0.01 + sigma_per_m 0.005 x range, floor; median 17.5 mm in the held study, gate about 52 mm), which is what real looks carry. Even with a suitable sd the check-4 "10 cm away" assertion needs either 3 far looks or a changed expectation (it assumes the one-look rule slip_check_m, no longer read). This is a test-expectation matter for David.

## Part D. Beaker height after release: true against the estimate (grasp to release + 2 s)
Source: the per-tick perception log (1.2 s), the sighting log (looks every 0.2 s) and the grasp/release event rows of the three held-depth runs (same code, 26a3a023). Truth is used only to score. Raw samples: d_height.txt (155-164 samples per seed). dz = estimate z minus true z (positive = estimate too high); z is the base of the beaker.

### Plain-language result
- Seed 1: the beaker SLIDES DOWN in the grip. While held, the estimate (hand + fixed offset) rises with the hand and the true beaker rises 72.5 mm, but the estimate rises 94.2 mm, so the error grows steadily from +0.2 mm at the grasp to +21.9 mm at the last held tick (+4.2, +9.3, +16.6 at 25, 50, 75 % of the hold). Opening the fingers adds only +5.2 mm (true z drops 3.7 mm).
- Seed 2: a smaller slide (+0.2 to +8.0 mm, with a worst +21.9 mm while held), then it DROPS when the fingers open: at the release tick the true z falls 15.5 mm and the estimate (hand-based) does not, so dz goes +8.0 to +23.5 mm, and to +29.1 mm 0.2 s later.
- Seed 3: almost no slide (-4.9 to -0.9 mm, the estimate is 5 mm LOW at the grasp), then a drop of 15.4 mm at the release tick (dz -0.9 to +17.9 mm), settling at +13.6 mm.
- All three beakers end resting at the same true z (1.0279 m, the hotplate top). The estimate stays at the release value (hand + offset): 1.0542 / 1.0569 / 1.0415 m, i.e. +26.3 / +29.0 / +13.6 mm, and does not change in the 2 s after release (the first look after release does not move it, see Part E).
- So both effects exist and differ per seed: sliding in the grip dominates in seed 1 (21.7 of the final 26.3 mm), dropping at the opening dominates in seeds 2 and 3 (+15.5 of the final +29.0 mm, and +18.8 against a final +13.6 mm; in seed 3 the first look after release then pulls the estimate down 4.5 mm). A held estimate cannot see either: it assumes the grasp offset is fixed; the first depth/box look after release is the only thing that could correct it.

### Table (mm; z in m)
| seed | point | t - release (s) | z true | z est | dz | 3-D error | sd |
|---|---|---|---|---|---|---|---|
| 1 | grasp | -14.29 | 0.9598 | 0.9600 | +0.2 | 6.1 | 5.0 |
| 1 | held 50 % | -7.16 | 1.0463 | 1.0556 | +9.3 | 14.3 | 5.0 |
| 1 | last held tick | -0.11 | 1.0323 | 1.0542 | +21.9 | 22.9 | 5.0 |
| 1 | release tick | 0.00 | 1.0286 | 1.0557 | +27.1 | 28.3 | 11.2 |
| 1 | release + 2 s | 2.04 | 1.0279 | 1.0542 | +26.3 | 27.0 | 46.6 |
| 2 | grasp | -13.39 | 0.9598 | 0.9600 | +0.2 | 7.0 | 5.0 |
| 2 | held 50 % | -6.66 | 1.0561 | 1.0594 | +3.3 | 3.7 | 5.0 |
| 2 | last held tick | -0.01 | 1.0511 | 1.0591 | +8.0 | 15.0 | 5.0 |
| 2 | release tick | 0.00 | 1.0356 | 1.0592 | +23.5 | 25.1 | 13.4 |
| 2 | release + 0.2 s | 0.19 | 1.0278 | 1.0569 | +29.1 | 31.4 | 46.4 |
| 2 | release + 2 s | 1.99 | 1.0279 | 1.0569 | +29.0 | 31.4 | 46.4 |
| 3 | grasp | -5.64 | 1.0616 | 1.0567 | -4.9 | 10.9 | 5.0 |
| 3 | held 50 % | -2.90 | 1.0573 | 1.0548 | -2.5 | 9.9 | 5.0 |
| 3 | last held tick | -0.10 | 1.0435 | 1.0426 | -0.9 | 8.4 | 5.0 |
| 3 | release tick | 0.00 | 1.0281 | 1.0460 | +17.9 | 24.4 | 13.4 |
| 3 | release + 0.25 s | 0.25 | 1.0261 | 1.0415 | +15.4 | 21.5 | 10.9 |
| 3 | release + 2 s | 1.90 | 1.0279 | 1.0415 | +13.6 | 20.3 | 10.9 |

Split of the change in dz (mm):
| seed | sliding in the grip (grasp to last held tick) | at the opening (last held to release tick; true z change) | after the opening (to +2 s) |
|---|---|---|---|
| 1 | +21.7 | +5.2 (true z -3.7) | -0.8 |
| 2 | +7.8 | +15.5 (true z -15.5) | +5.5 |
| 3 | +4.0 | +18.8 (true z -15.4) | -4.3 |
Caveat: samples are the logged ticks (0.2 s looks, 1.2 s log, event rows), not every control tick; the held estimate is the pad + offset, so its error is the true beaker's motion relative to the pad. The grasp offset itself is 5-10 mm off at the grasp in x/y (3-D 6-11 mm at the first held sample).

## Part E. Fused sd of 41-46 mm after release (seeds 1, 2; seed 3 stays at 10.9 mm)
### Plain-language result
- The fused sd is `max(1/sqrt(precision), floor_m / sqrt(number of viewpoints))` (fusion.py:104-107). After the release the precision term is about 11-13 mm in all seeds (the release's own sd 11.2-13.4 mm plus a poor look). The 41-46 mm is entirely the FLOOR term: floor_m of the first look after release, divided by sqrt(1).
- Two things make it big, and the suspected one is only half the story:
  1. The first look after release in seeds 1 and 2 is on the box-centre path (assumes the hotplate plane) with its own sd 41.6 / 47.5 mm and floor_m 40.7 / 46.4 mm. In seed 3 it is the depth path (floor 8.4 mm, sd 18.8 mm), so its floor term (8.4 mm) is below the precision term and the fused sd is 10.9 mm. Same code, same fusion; the different path decides it.
  2. The viewpoint count is 1 (cleared at the grasp by M1003, and again at the release), so the floor is not divided by anything. During the hold the count is 0 (fused sd 5.0 mm is set by set_held). Offline test through the real fusion API (e_fusion_api.py): if the old viewpoints (7 in seed 1, 4 in seed 2, counted before the grasp) were still there, the sd would be 14.4 mm (seed 1, 8 viewpoints) and 20.8 mm (seed 2, 5 viewpoints) instead of 40.7 / 46.4; seed 3 is unchanged (0 viewpoints before the grasp). NOTE: the viewpoints are also cleared at the GRASP (M1003), so keeping them past the release alone would not change anything; the counterfactual has to keep them through the grasp too.
- A look that is worse than the prior RAISES the sd: the release sd is 11.2 / 13.4 mm, the first look (sd 41.6 / 47.5 mm) adds only 578 / 443 to a precision of about 7991 / 5581, so the position barely moves (precision term 10.8 / 12.9 mm), but the floor rule `max(...)` lifts the fused sd to the look's floor. The sd then stays at 46.6 / 46.4 mm for the rest of the episode window shown (later looks are from the same viewpoint, so they are only counted, not fused; their own sd rises to 50-65 mm).

### Numbers (first look added after release; all from the sighting log, mm)
| seed | release prior sd | first look path | its sd | its floor_m | precision before / after | 1/sqrt(prec) | viewpoints | floor term | fused sd |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 11.19 | box_centre_plate | 41.6 | 40.7 | 7991 / 8569 | 10.8 | 1 | 40.7 | 40.7 (46.6 after the 2nd look) |
| 2 | 13.39 | box_centre_plate | 47.5 | 46.4 | 5581 / 6025 | 12.9 | 1 | 46.4 | 46.4 |
| 3 | 13.39 | depth | 18.8 | 8.4 | 5581 / 8415 | 10.9 | 1 | 8.4 | 10.9 |

Offline test of the suspected cause (real fusion API, release prior and look values as logged):
| seed | viewpoints kept through grasp and release | viewpoints | fused sd (mm) |
|---|---|---|---|
| 1 | cleared (as built) | 1 | 40.7 |
| 1 | kept (7 before the grasp) | 8 | 14.4 |
| 2 | cleared (as built) | 1 | 46.4 |
| 2 | kept (4 before the grasp) | 5 | 20.8 |
| 3 | either | 1 | 10.9 |
Rules contributing, per sighting: the release (set_position: prior precision and sd), the first look after release (adds precision, sets floor_m = its floor, counts one viewpoint), `_sigma` (the max rule). The surface rule and the "world" rule only choose the plane for the box-centre path (hotplate/world in all rows). The later looks add nothing (same viewpoint, evidence_added False).

## Part F. Archaeology of the changed, deleted and failing checks
Old versions were extracted with `git archive` into scratch (old_13eb6428/, old_5a13f1ba/; .venv, deps and data linked; not worktrees) and run through run_capped.sh; raw logs in logs/ (old5a13_*.log, cur26a3_*.log). Nothing in the repo was touched.

### F1. The deleted checks in perception_postplace_test (sections 8 and 9a, deleted in 5dd18133)
Plain language: they tested a function `_settle_release` that was removed. By my count 9 `check(...)` lines were deleted (6 in section 8, 3 in 9a), not 8; the surrounding lines of 9 (9b, and the record) stayed. They were written by me in 1c2c94aa (M995, Dec 21) and passed at that commit. M995's release rule looked up the support under the released beaker, reading the hotplate's TRUE pose from the simulator; David withdrew that on Dec 21 evening (M996, M999; M995 now says "PARTLY WITHDRAWN"), `_settle_release` was removed in 700271c4 (the tests then crashed on the missing function), and 5dd18133 deleted the tests. The replacement behaviour (release = hand + grasp offset; "resting on" set by a look) is tested in the new perception_release_slip_test. So the deleted checks have no equivalent in the old form: their expected values describe a rule that no longer exists.

Raw run of the old test at 5a13f1ba (the last commit that had `_settle_release`): all 9 passed, with these actual values:
| check (deleted) | what it tested | expected | actual at 5a13f1ba |
|---|---|---|---|
| 8(a) released height is the plate top | release with the plate 7 cm above the bench under the beaker | z = plate top (1e-9) | 0.190000000 (ok) |
| 8(a) released xy unchanged | the release keeps xy | (0.30, 0.10) | [0.3 0.1] (ok) |
| 8(a) released sd unchanged | release keeps its sd | 0.005 | 0.005000 (ok) |
| 8(a) support is hotplate | resting-on record | hotplate | hotplate (ok) |
| 8(b) released height is the bench top | plate far away | z = bench top (1e-9) | 0.120000000 (ok) |
| 8(b) support is bench | resting-on record | bench | bench (ok) |
| 9(a) released beaker's support is hotplate | record after release | hotplate | hotplate (ok) |
| 9(a) the BEAKER entry was written | world-model export | entry present | present (ok) |
| 9(a) entry says supported_by hotplate | export content | hotplate | hotplate (ok) |
(The same test at 5a13f1ba had one FAIL, "2. estimate equal to the pad", which M995 made fail on purpose and 5dd18133 changed to hand + grasp offset.)

### F2. Check 2 of perception_robot_moves_test (three versions)
It tests the settle step: 3 resting sightings within 1 cm settle a pushed beaker; what the estimate is afterwards. The look is 5 cm from the hand-based estimate (sd 3 cm).
| version | commit and decision | expected | actual (code of the same commit) |
|---|---|---|---|
| 1 | 13eb6428 (Step 2d-1, M946) | estimate re-seeded from the resting looks = base + (0, 0.05, 0) | [0.36 0.15 0.9]: pass |
| 2 | 48fcf7e6 (M993, David Dec 21; only that assertion) | estimate stays at the hand-based base (the looks add nothing: same viewpoint rule) and is not the looks | [0.36 0.10 0.9]: pass (at 5a13f1ba) |
| 3 | 5dd18133 (M996/M1003, David Dec 21 evening; the test now calls fus.clear_viewpoints before the looks, and expects the inverse-variance mean of the hand-based position (sd 0.03) and the first look) | start (0.36, 0.10, 0.9); estimate = weighted mean | start [0.36 0.10 0.9], estimate [0.36 0.1486 0.9], weighted mean [0.36 0.1486 0.9]: pass |
What changed between 2 and 3: M1003 clears the object's viewpoints at a drop, so the first look after it counts as new evidence and moves the estimate; the 5 cm move of the true spot is pulled by 1/(1+(look sd/0.03)^2) = 0.0486/0.05 = 97 % of the way (the helper's look has sd 5 mm against the hand-based 30 mm: weight ratio 36:1). Note the test calls clear_viewpoints itself (the Sim helper does not drop the beaker through the real drop path in this section), so the check exercises fusion, not the drop code.

### F3. The five failing robot_moves assertions (checks 4 ×4 and 5 ×1) at 26a3a023
They passed at 5a13f1ba (only the two "7." checks failed there, by M995, then edited) and at 13eb6428 (all passed). Cause by commit:
| assertion | expected | actual at 26a3a023 | cause | commit / decision |
|---|---|---|---|---|
| 4. estimate = pad + offset every tick (1 cm looks) | no events, estimate follows the hand | estimate frozen at [0.3875 0.1175 0.9] | the test's bare 1 cm looks read as sd 0; gate 0 mm; 3 in a row = drop:slip at tick 3 | M1004 (e4100059, `_look_of` and the N-looks rule); the test's old rule was one look beyond slip_check_m (0.05 m, still in config, no longer read) |
| 4. held sd stays 5 mm after 10 cm of travel | 0.005 | 0.475 (pad height 0.95 / reach_sd_n 2) | the object was dropped at tick 3 | same |
| 4. a sighting 10 cm away is a slip: DROP | [drop:slip] | [] | already dropped (and one look would not be enough under M1004) | same |
| 4. after the slip the estimate is the hand's last position | pad_g+(0.10,0.02,0) | [0.3875 0.1175 0.9] | already dropped, not following | same |
| 5. estimate at the hand's last position (pressure drop) | p_last (the bare pad, z 1.15) | [0.3 0.1 1.1] = pad + grasp offset (offset z -0.05) | the drop now goes to pad + offset | M1002 (1) / M996 (e4100059) |
Part B shows the scratch monkeypatch: with bare looks read at slip_sd_m 0.005 only checks 4a, 4b pass; check 4 "10 cm away" and the check 5 expectation need David's decision (expectation vs code).

### F4. perception_visible_features: `n_fits == 16`
It is one clause of the 4-edge assertion ("the sd is within 25 % of the box-centre sigma AND 4 edges AND n_fits == 16"). n_fits counts the extra fits the shifted-box covariance (M988) makes: 16 = 8 for the per-look covariance + 8 for the steady-offset floor. M997 (87680e99, David Dec 21 evening task A8) put the straight-line covariance back as the live default and the shifted-box code behind PERCEPTION_CFG shifted_box_covariance (default False), so n_fits is 0. The test was not edited.
| run | dist 0.9 m | dist 1.4 m |
|---|---|---|
| 5a13f1ba (expected: ok) | sd 21.5 mm vs box-centre 21.5, extra fits 16: ok | 35.8 vs 35.9, 16: ok |
| 26a3a023 | 21.5 vs 21.5, extra fits 0: FAIL | 35.7 vs 35.9, extra fits 0: FAIL |
Every other clause (4 edges, sd within 25 % of the box-centre sigma) still holds at both distances; the only unmet clause is the count. The check name and the test header still describe the old covariance.

## Part H. Detector sideways error (median 18.8 mm on the 199 held looks)
Sideways error here = distance of the true beaker centre (base + 50 mm) from the ray through the centre of a box, as in the held-depth study. Script h_split.py (reads the saved records and sighting logs; truth only scores). Each stage adds one thing; "S0" is the best a perfect detector and camera could do with this box-centre-ray definition.

### Plain-language result
- The 18.8 mm splits into three parts that do not add up linearly (they point in different directions): the geometry of the box-centre ray (about 6 mm, even with a perfect box and the true camera), the believed-versus-true camera pose (about 5 mm in seeds 1-2 and 14 mm in seed 3), and the detector stand-in's steady box offset (about 11-17 mm in seeds 1-2, 5 mm in seed 3). The per-look wobble adds about 5-6 mm.
- The steady offset is a random draw per object (sd offset_px 3 px times the box scale k of about 1.5), kept until the camera turns 10 deg or moves 0.3 m. Seed 1's draw put the noisy box 4.0 px left and 5.0 px down of the render box; seed 2's 6.8 px left and 7.0 px down (larger than usual); seed 3's 2.7 px left and 1.2 px down. That is the stand-in working as designed, not a bug; but one draw per seed makes the seeds differ.
- The anti-aliased segmentation render does NOT shift the stand-in's box: against a no-anti-aliasing ray silhouette the box edges agree within 1 px (median 0.00 on all four edges; the box is about 1 px narrower and shorter, a 0.9 mm median change in the sideways error; the centre shift is 0.00 px).

### H1. Sideways error by stage (mm; median |error| per stage, and median size of the CHANGE added by each step)
| stage | pooled median | seed 1 | seed 2 | seed 3 | p95 pooled | median change from previous stage (vector, mm) |
|---|---|---|---|---|---|---|
| S0 true camera, true silhouette | 6.4 | 5.6 | 8.4 | 5.8 | 10.4 | - |
| S1 true camera, segmentation-render box | 6.6 | 4.7 | 9.1 | 6.7 | 11.0 | 0.9 |
| S2 believed camera, segmentation-render box | 14.0 | 9.3 | 14.1 | 16.0 | 17.6 | 4.8 |
| S3 believed camera, + steady offset | 16.5 | 16.4 | 24.5 | 14.2 | 28.0 | 11.6 |
| S4 believed camera, full noisy box | 18.8 | 17.0 | 24.9 | 16.1 | 30.8 | 5.5 |

Change added by each step, per seed (median of the vector change, mm): 
| step | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| S0 -> S1 (segmentation-render box) | 1.0 | 0.9 | 0.8 |
| S1 -> S2 (segmentation-render box) | 4.6 | 4.8 | 14.1 |
| S2 -> S3 (+ steady offset) | 11.5 | 17.2 | 4.6 |
| S3 -> S4 (full noisy box) | 5.9 | 5.3 | 5.3 |

### H2. The noisy box against the segmentation-render box (px, per axis)
| quantity | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| steady offset drawn (u, k-scaled), median |.| | +4.23 | +6.93 | +2.98 |
| steady offset (v) median |.| | +4.90 | +7.05 | +1.25 |
| noisy centre - render centre, u: median signed | -4.03 | -6.79 | -2.74 |
| noisy centre - render centre, v: median signed | +5.03 | +7.03 | +1.18 |
| (noisy - render) minus the steady part, |.| median (wobble + edge noise) | +3.31 | +3.27 | +3.30 |
| box scale k | +1.52 | +1.72 | +1.47 |

### H3. Does the anti-aliased segmentation render shift the box edges? (render box minus the true-silhouette box from ray labels, px; positive = render box edge is further right/down)
| edge | pooled median | p5 | p95 | seed 1 | seed 2 | seed 3 |
|---|---|---|---|---|---|---|
| left (u0) | +0.00 | +0.0 | +1.0 | +0.00 | +0.00 | +0.00 |
| top (v0) | +0.00 | +0.0 | +1.0 | +0.00 | +0.00 | +0.00 |
| right (u1) | +0.00 | -1.0 | +0.0 | +0.00 | -1.00 | +0.00 |
| bottom (v1) | +0.00 | -2.0 | +1.0 | +0.00 | +0.00 | +0.00 |
| centre shift (u, v) px | (+0.00, +0.00) | | | | | |
| centre shift in mm at the beaker (1 px = 1.93 mm), |.| median | 1.00 | | | | | |
| box width / height change px (median) | -1.00 / -1.00 | | | | | |
Notes: S1 -> S2 is the camera term: the believed camera differs from the true one (position/orientation error from the localization), moving the ray by 4.6 / 4.8 / 14.1 mm in seeds 1/2/3 (seed 3 has the largest camera error, 15.9 mm sideways with a perfect box). S2 -> S3 is the steady offset (11.5 / 17.2 / 4.6 mm). The stage medians for pooled are 6.4 -> 6.6 -> 14.0 -> 16.5 -> 18.8 mm. Earlier numbers (geometry 5.6/8.4/5.8, +camera 9.8/13.3/15.9, total 17.0/24.9/16.1) are the seed medians of S0, S2-with-silhouette and S4 and agree with this table (S0 and S4 identical; the camera stage here uses the render box rather than the silhouette box). Not tested: the cause of the believed-camera error (localization/neck angle noise), the 1.0 mm effect of the 1 px narrower render box on the depth step. The stand-in cannot say how a real detector's box would sit on the glass.

## Part I. The 8 failures of the full suite on main (bfbeb68b; main is now 7bdc9d02, same code except two comment lines in src/robot_specs.py)
Source of the evidence: another Claude session ("mainfail", tmux, notes ~/scratch/main_failures/report_interim_notes.md, raw logs ~/scratch/main_failures/logs/, worktree ~/scratch/main_failures/wt; its own final report.md is written when its chain ends) had already started this same diagnosis. To avoid a second heavy simulation I did NOT rerun those tests; I read its raw logs, spot-checked them against the repo and the decisions log, and give my own reading. The two jobs it still has queued (mpvi_pipeline_test and nav_pipeline_follow_localizer_test at the parent of b775c2c2) were not finished when I wrote this.

### Plain-language findings
| test | cause | introduced by | code or expectation looks wrong? |
|---|---|---|---|
| vlm_checker_test (42/48), orchestrator_retry_test (10/13), mpvi_pipeline_test (13/14), nav_pipeline_follow_localizer_test (13/14) | one cause: since M860 the orchestrator runs a success check at the end of EVERY pick and place and records it, so the verdict list has extra entries (`'end of pick'`, `'end of place'`; the `False` in `('gripper_closed', False, True)` is the "decides" flag of a log-only gripper event, not a failed verdict). The tests still expect the pre-M860 list (exactly one deciding verdict) | b775c2c2 (Dec 15 16:09, M860, David's decision). Both small tests pass at its parent fd907b4e and at 5e63fae3 and fail at b775c2c2 with the same failing set as at bfbeb68b | the EXPECTATIONS are out of date for 4 of the 6 vlm and 1 of the 3 orchestrator_retry failing checks (list length/shape). The other failures in vlm_checker_test (2 of 6) and orchestrator_retry_test (2 of 3) are a real conflict between two decisions: M436 (Dec 7: a failed check with no routine means "not done yet", the module keeps running) and M860 (a failed end-of-step check is handed to the scripted routine, re-attempt then give up; done() waits for a pending re-attempt). One of the two rows has to give way: needs David |
| mpvi_pipeline_test and the localizer test: confirmed on a full run (13/14; the run itself reaches SUCCESS in about 13-21 min wall) | same single FAIL (verdict list) | same | expectation |
| nav_pipeline_follow_test (timeout) | not a hang: with a 3600 s limit it ends with outcome SUCCESS (plan finished at 143 s simulated time; wall time 20:59, peak 4.3 GB) and then fails the same verdict-list check. In the suite the runner's 900 s limit killed it (the median for this test in test_medians.csv is 299.9 s per seed) so it showed as exit 124; on Dec 11 it was PLAN_FAILED at 44 s in DRIVE (red before, audit F3, not on known_failing.txt) | the verdict list: M860; the timeout: the wall time of the test, not a commit | expectation (verdict list) plus a runner time limit that is too short for this test |
| four_doors_guard_test | two separate things. (1) First bad commit 9455aaec (Dec 15 23:01, M863: a stand-in call `robot_base_pose` in src/mpvi_modules.py:212 not in KNOWN_STANDIN). That one is no longer in the failure text at bfbeb68b. (2) Since the logging-only commits to src/control_loop.py (fd59733b, b6d3b097) and src/elbow_clearance_log.py and mink_arm.py the guard finds 6 unlisted reads of simulator state each in control_loop.py and elbow_clearance_log.py, and two stale LABELS lines (control_loop.py:388 'mj_name2id(...)' and :439 'data.qvel' have no such read) | 9455aaec (M863, stand-in list), then line shifts and 2 reads added by later commits | an unlisted-read list that was not updated: the guard's lists (KNOWN lists) are stale; whether the new reads are acceptable is a no-peeking-rule decision (David). `git bisect`-style runs over 26 commits are in logs/four_doors_guard_test_<sha>.log |
| full_check_test (30/32) | both failing checks say "0 stances; 0.0 cm" and the log line reads "12 points; 0 reach maps": the reach maps (git-ignored data/reach_map/*.npz) are not on the disk any more; the Dec 15 pass had 24 reach maps. The result is identical at 5e63fae3 (the last green commit), fdc45d0a, 738ed2b6 and bfbeb68b | not a commit: the data went missing (no .npz anywhere on disk; the housekeeping deletions of Dec 22 are the likely moment but I did not check the deletion list) | neither: environment/data. The test needs its data regenerated or restored |
| held_mass_ramp_test | crashes at import (line 160): FileNotFoundError data/closed_loop/on_20261029_1453/recording/meta.json (git-ignored data, missing in the worktree) | not a commit: the recording folder is gone | neither: missing data |

### The suspect commit 738ed2b6 (M869, "World-model objects: one lookup table in config")
Cleared. full_check_test gives the same 30/32 at 738ed2b6, at its parent fdc45d0a, at 5e63fae3 and at bfbeb68b (all "0 reach maps"). four_doors_guard_test already failed at fdc45d0a (parent) with the same two failures; at 738ed2b6 the failure list differs only in that mink_arm.py's 8 unlisted reads are gone (it hides literal body names from the scan) while the control_loop.py and elbow_clearance_log.py reads remain. So 738ed2b6 changes which lines the guard flags but is not the cause of any of the 8.
(Note M869 is also the id of an unrelated stance-corridor decision row in docs/mpvi_decisions.md: the commit message cites M869 for the WORLD_OBJECTS table.)

### Not done in Part I
Did not rerun the failing tests myself (the sibling session's runs were on the 8 GB budget; my simulations queued behind it). The sibling's two remaining runs (parents of b775c2c2) will confirm that the two long pipeline tests pass before M860; the small tests already do. I did not check whether the reach maps and the closed-loop recording were removed by the Dec 22 housekeeping.

## Part C. `_resurface` re-locating (M998 / A9)
Method: an instrumented rerun of seeds 1-3 (wrapper cg_run.py wraps `_resurface`, `_choose_support`, `_judge_look`, `_held_tick`; no repo change; same code 26a3a023; raw events cg/events_s*.jsonl). The reruns reproduce the earlier seeds (same release times and the same 4 slip drops in seed 3).

### Plain-language result
- The code does NOT re-locate on every claimed sighting. It re-locates only when some older tagged evidence of the object has a different surface NAME from the new sighting (source.py:299-317), at most once per object per tick, and never for the depth path (no tag) or a held object. Calls with a claimed sighting: 267 / 244 / 260 (seeds 1 / 2 / 3); re-locations: 2 / 0 / 0.
- The two re-locations (seed 1, 83.75 s and 83.95 s) are not "surface did not change" in the sense of the code (the names differed), but the beaker's real surface did not change: it stood on the hotplate throughout. The surface CHOICE flipped hotplate (depth rule) -> bench (world rule, the world model's supported_by said bench) -> hotplate (world rule). Each flip re-located the one older sighting by 107 mm and recomputed the object: estimate moved 4.94 mm and then 4.96 mm back, sd 40.7 -> 49.6 -> 46.6 mm. The net effect is a 2.3 mm shift in xy, +0.4 mm in z, and an sd that ended 5.9 mm larger than before the flips (this is part of Part E's 46.6 mm).
- "Only re-locate on a change" replay (first-order, from the logged before/after values): if the rule were "re-locate only when the new sighting's surface differs from the object's previous claimed surface", both seed-1 calls would still re-locate (both are such changes), so the estimate and sd would be identical. If the rule were "only when the object's true surface changes", neither would; the estimate and sd would then stay at 1.0538 m / 40.7 mm instead of 1.0542 m / 46.6 mm (difference 0.4 mm in z, 2.3 mm in xy, 5.9 mm in sd). There are no re-locations at calls where the surface name was unchanged (0 of 0). I did not re-simulate later evolution beyond this first-order effect.

| seed | calls with a claimed sighting | tagged | depth path (never re-located) | re-locations | same surface as the object's previous claimed sighting | differs | re-locations where nothing moved | |
|---|---|---|---|---|---|---|---|---|
| 1 | 267 | 267 | 0 | 2 | 0 | 2 | 0 | |
| 2 | 244 | 244 | 0 | 0 | 0 | 0 | 0 | |
| 3 | 260 | 248 | 12 | 0 | 0 | 0 | 0 | |
| re-location detail, seed 1 | t 83.75 s: hotplate -> bench, estimate moved 4.94 mm, sd 40.7 -> 49.6 mm | t 83.95 s: bench -> hotplate, estimate moved 4.96 mm, sd 49.6 -> 46.6 mm | | | | | | |
Surface choices made in the runs (rule counts), seed 1: bench/world 167, hotplate/world 88, hotplate/depth 10, bench/estimate 2, bench/old 1, forced 2; seed 2: bench/world 130, hotplate/world 102, hotplate/depth 10; seed 3: bench/world 179, hotplate/world 65, hotplate/depth 2. The world rule chooses whatever the world model's supported_by says at that moment (it changed between bench and hotplate over the run); the depth rule is rarely usable (10 / 10 / 2 calls).

## Part G. The three flags (counts from the same reruns)
### What each does, and what happened
1. Hotplate dropped from the known heights (source.py `_choose_support`, M1002): while ANY beaker object of the kind is `unsettled` (set by a push or a drop, cleared when it is seen resting), rules 2-4 choose only between bench and floor. It also applies to a second beaker object (the test is "any object of this label"), e.g. a tentative duplicate that was itself pushed/dropped; plain tentative objects are not unsettled. Depth rule 1 still sees the hotplate. Happened in seeds 1-3: 0 times (0 of 268 / 245 / 249 calls had an unsettled beaker). No push and no unsettling drop occurred in these runs. Caveat: the 4 slip drops of seed 3 happened while the beaker was held and re-grasped; at those ticks no surface choice was made (held looks are depth-only, no `_choose_support` call).
2. "Resting on" set on any STILL verdict (source.py `_judge_look`): when a look's verdict is STILL and the object's support is None, support = the surface of the latest sighting (`_surface_now`). That sighting may be a different object's or a stale one (`_diag_surface` is whatever the last `_sighting` call chose, not necessarily this object's). Happened: 9 / 9 / 2 looks judged in seeds 1 / 2 / 3, support set by a look 0 times in every seed (the support was never None at those looks).
3. Interpretation of "look" and "3 sd" in the slip rule (robot_moves._held_tick, M1004): a LOOK is one control tick whose frames produced at least one depth-located sighting of the held kind (several frames in one tick are pooled into one look; the disagreement is "any item", not "all"). "3 sd" is slip_gate_sigma (3.0) times that item's OWN sd (the depth locator's, median 17.5 mm, gate about 52 mm); the hand-predicted position's own 5 mm sd is not combined in (unlike the fusion's association gate, which uses hypot of both sds); the distance is the 3-D norm of the sighting's base point minus pad + grasp offset. Ticks without a look change nothing (they neither add to nor reset the run); an agreeing look resets the run; a grasp resets it. Counts (held ticks, from the rerun): seeds 1 / 2: 70 and 66 ticks with a look, no disagreement; seed 3: 63 looks, 19 disagreeing, the run went to 3 four times, and the run really triggered `drop:slip` 4 times (at 86.55, 87.55, 89.35 and 92.75 s sim, each followed by a new grasp 0.11 s later (the grasp events are in the sighting log); the last grasp, 92.86 s, held to the release at 98.50 s). Ticks with more than one item: 0 in all seeds. These 4 real drops in seed 3 are the false slips of Part A (the held-depth bias at the steep view); with the candidate of Part A there would be 0 disagreeing looks.

| seed | unsettled beaker at a surface choice | hotplate dropped from known heights | looks judged | support set by a STILL look | held ticks with a look | disagreeing looks | longest run | drop:slip events |
|---|---|---|---|---|---|---|---|---|
| 1 | 0 / 268 | 0 | 9 | 0 | 70 | 0 | 0 | 0 |
| 2 | 0 / 245 | 0 | 9 | 0 | 66 | 0 | 0 | 0 |
| 3 | 0 / 249 | 0 | 2 | 0 | 63 | 19 | 3 | 4 |

## Addendum to Part E
Re-checked with the rerun: in seed 1 the fused sd after the first look was 40.7 mm (floor 40.7), and rose to 49.6 and then 46.6 mm because of the two surface re-locations of Part C (the re-location rebuilds the object from its prior and the re-located sightings; the exact mechanism of the floor change was not traced). In seed 2 it stays at the first look's floor (46.4 mm).
