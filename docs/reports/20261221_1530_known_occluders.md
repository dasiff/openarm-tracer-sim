## Known occluders

Commit ae0178e7 on overnight-2-vfp-fix (built on 5ec32d06); decision row M989, PROVISIONAL. Not merged, not pushed.

### What was built
Sources of known occluders (src/perception/source.py `_known_shapes`; nothing read from the simulator's object state):
(a) the robot's own arm and hand links, from its joint readings and the world model's base pose (SensedKinematics / robot_occluders: boxes, spheres, a mesh as its bounding box);
(b) the 23 fixtures of the lab map (data/safety_filter/lab_map.json);
(c) the world model's objects at their estimated places with catalogue shapes: the hotplate and the loose furniture (outline plus height range); the beaker itself left out;
(d) a hook `extra_known_shapes` (None in a run; used only by the image check for its stand-in arm).
**micro_base is NOT on the lab map** (fixtures: bench top, legs, gas manifold and knobs, sink, faucet, walls, back counter, hood, cabinet, safety post, eyewash). It is added nothing there. But the microscope is a free-jointed body, so it enters the world model as loose furniture, and path (c) predicts it (box centre (0.6, 0.19, 1.18), half 0.12 x 0.10 x 0.20 in the probe of image 52). The first text of M989 said it was not predicted; that was wrong and is corrected in the row. In the harness the furniture entries come from the sim's ground-truth source (a stand-in for what the robot's map/localiser would give).
Rules: only parts closer to the camera than the beaker axis count; a shape whose top is at or below the beaker's base is the support, not an occluder; an edge of the expected outline (hull of the two projected rim circles at the start estimate) is hidden if any known occluder overlaps it within the edge band (visible_feature_tol_px), whatever the overlap; edges with no known occluder keep the cut tolerance. When an occluder overlaps the outline the sd is widened by occlusion_coef 0.577 x half the larger covered strip (M901 rule), whether or not an edge was dropped. Switch: PERCEPTION_CFG known_occluders (True).

### Step 4: 5b (6000 looks, new detector noise)
Version column: 5ec32d06 = before, ae0178e7 = new commit. Note: in 5b the stub world has only the hotplate entry, so the microscope (ids 663, 3039) is NOT predicted there and stays at 0 % in both versions; the 5c run has the full world.

| version | group | looks | median err xy (mm) | p95 err xy (mm) | 2-D % (2.45 sd, full covariance) | 3-D % (2.80 sd, larger axis) | median signed along-LOS error (mm) | along z sd | across z sd |
|---|---|---|---|---|---|---|---|---|---|
| 5ec32d06 | cut | 820 | 18.16 | 56.49 | 92.3 | 97.8 | -9.02 | 1.09 | 1.02 |
| new commit ae0178e7 | cut | 820 | 18.16 | 56.49 | 92.3 | 97.8 | -9.02 | 1.09 | 1.02 |
| 5ec32d06 | not cut | 5140 | 18.81 | 63.17 | 92.3 | 96.0 | -7.15 | 1.22 | 1.02 |
| new commit ae0178e7 | not cut | 5140 | 18.69 | 63.17 | 92.4 | 96.0 | -7.13 | 1.22 | 1.01 |
| 5ec32d06 | bottom hidden (663,3039) | 40 | 156.15 | 188.50 | 0.0 | 0.0 | 156.14 | 0.73 | 1.03 |
| new commit ae0178e7 | bottom hidden (663,3039) | 40 | 156.15 | 188.50 | 0.0 | 0.0 | 156.14 | 0.73 | 1.03 |
| 5ec32d06 | all | 6000 | 18.82 | 65.30 | 91.6 | 95.6 | -7.18 | 1.36 | 1.02 |
| new commit ae0178e7 | all | 6000 | 18.71 | 65.30 | 91.8 | 95.6 | -7.15 | 1.36 | 1.01 |
| 5ec32d06 | known occluder predicted | 150 | 20.47 | 53.14 | 91.3 | 98.0 | -10.30 | 0.88 | 1.01 |
| new commit ae0178e7 | known occluder predicted | 150 | 17.04 | 52.31 | 96.7 | 98.7 | -9.53 | 0.73 | 0.70 |
| 5ec32d06 | no known occluder predicted | 5850 | 18.74 | 65.58 | 91.7 | 95.5 | -7.12 | 1.37 | 1.02 |
| new commit ae0178e7 | no known occluder predicted | 5850 | 18.74 | 65.58 | 91.7 | 95.5 | -7.12 | 1.37 | 1.02 |
| 5ec32d06 | the 15 hotplate-ray positions (extra) | 300 | 90.88 | 145.01 | 47.0 | 48.3 | -89.89 | 2.84 | 1.00 |
| new commit ae0178e7 | the 15 hotplate-ray positions (extra) | 300 | 90.88 | 145.01 | 48.3 | 48.3 | -89.89 | 2.86 | 0.91 |
| 5ec32d06 | ids 663, 3039 (microscope; id 52 is not among the 300 positions) | 40 | 156.15 | 188.50 | 0.0 | 0.0 | 156.14 | 0.73 | 1.03 |
| new commit ae0178e7 | ids 663, 3039 (microscope; id 52 is not among the 300 positions) | 40 | 156.15 | 188.50 | 0.0 | 0.0 | 156.14 | 0.73 | 1.03 |
| 5ec32d06 | not cut, hotplate-ray positions left out | 4840 | 18.23 | 53.43 | 95.1 | 98.9 | -6.97 | 0.87 | 1.02 |
| new commit ae0178e7 | not cut, hotplate-ray positions left out | 4840 | 18.18 | 53.39 | 95.1 | 98.9 | -6.98 | 0.87 | 1.02 |

| version | edge set | looks | median err xy (mm) | p95 err xy (mm) | 2-D % (2.45 sd, full covariance) | 3-D % (2.80 sd, larger axis) | median signed along-LOS error (mm) | along z sd | across z sd |
|---|---|---|---|---|---|---|---|---|---|
| 5ec32d06 | all four | 5221 | 17.94 | 51.08 | 96.4 | 99.6 | -6.98 | 0.89 | 0.99 |
| 5ec32d06 | left+right+bottom | 681 | 29.03 | 145.01 | 65.3 | 73.4 | -8.94 | 2.97 | 1.17 |
| 5ec32d06 | left+top+bottom | 4 | 75.12 | 144.90 | 50.0 | 50.0 | -70.03 | 3.23 | 0.62 |
| 5ec32d06 | top+right+bottom | 17 | 14.08 | 25.09 | 100.0 | 100.0 | 0.82 | 0.47 | 0.73 |
| 5ec32d06 | left+top+right | 60 | 77.51 | 109.35 | 0.0 | 26.7 | -76.13 | 0.34 | 0.73 |
| 5ec32d06 | no fit (centre kept) | 17 | 131.16 | 141.75 | 0.0 | 0.0 | -130.96 | 0.29 | 0.22 |
| new commit ae0178e7 | all four | 5076 | 17.88 | 51.05 | 96.5 | 99.6 | -6.91 | 0.89 | 0.99 |
| new commit ae0178e7 | left+right+bottom | 681 | 29.03 | 145.01 | 65.3 | 73.4 | -8.94 | 2.97 | 1.17 |
| new commit ae0178e7 | left+top+bottom | 9 | 45.93 | 140.62 | 66.7 | 77.8 | -45.91 | 2.38 | 0.94 |
| new commit ae0178e7 | top+right+bottom | 22 | 15.47 | 39.65 | 100.0 | 100.0 | -2.83 | 0.63 | 0.67 |
| new commit ae0178e7 | left+top+right | 106 | 63.35 | 104.86 | 43.4 | 59.4 | -62.44 | 1.52 | 0.89 |
| new commit ae0178e7 | no fit (centre kept) | 106 | 18.39 | 132.79 | 84.0 | 84.0 | -12.40 | 1.45 | 0.29 |

looks with a known occluder predicted (5b): 150 of 6000, at 34 positions; of them hotplate-ray positions: 93 looks; predicted edge strings (top 5): {1001: 59, 1: 49, 11: 30, 1000: 5, 10: 5}
5ec32d06: uncut looks fitted from fewer than 4 edges: 251 of 5140 (4.9 %); no fit: 17
new commit ae0178e7: uncut looks fitted from fewer than 4 edges: 307 of 5140 (6.0 %); no fit: 106
new vs 5ec32d06: more than 10 mm worse 4 looks, more than 10 mm better 3 looks
PASS LINE (>= 95 % 2-D):
- 5ec32d06: pass: edge set all four, edge set top+right+bottom; fail: cut (92.3), not cut (92.3), all (91.6), known occluder predicted (91.3), no known occluder predicted (91.7), edge set left+right+bottom (65.3), edge set left+top+bottom (50.0), edge set left+top+right (0.0)
- new commit ae0178e7: pass: known occluder predicted, edge set all four, edge set top+right+bottom; fail: cut (92.3), not cut (92.4), all (91.8), no known occluder predicted (91.7), edge set left+right+bottom (65.3), edge set left+top+bottom (66.7), edge set left+top+right (43.4)

### Step 4: 5c (3357 looks, image check, new detector noise)
In 5c the harness's stand-in arm (a free box) is given to the source with its exact pose, so the arm-only/both numbers are an upper bound for what the arm prediction from joint readings will give (that path is tested but not scored here).

| version | group | looks | median err xy (mm) | p95 err xy (mm) | 2-D % (2.45 sd, full covariance) | 3-D % (2.80 sd, larger axis) | median signed along-LOS error (mm) | along z sd | across z sd |
|---|---|---|---|---|---|---|---|---|---|
| 5ec32d06 | arm only | 1344 | 26.62 | 72.83 | 75.9 | 95.9 | 0.52 | 1.23 | 1.89 |
| new commit ae0178e7 | arm only | 1344 | 25.55 | 68.53 | 96.7 | 99.6 | 3.08 | 0.52 | 0.71 |
| 5ec32d06 | image edge only | 311 | 21.67 | 109.80 | 88.7 | 92.0 | 6.42 | 1.92 | 1.08 |
| new commit ae0178e7 | image edge only | 311 | 22.21 | 86.33 | 97.1 | 100.0 | -0.58 | 0.83 | 0.98 |
| 5ec32d06 | both (arm and image edge) | 115 | 35.14 | 146.07 | 86.1 | 92.2 | -9.78 | 2.42 | 1.01 |
| new commit ae0178e7 | both (arm and image edge) | 115 | 50.85 | 130.30 | 98.3 | 100.0 | -38.94 | 0.46 | 0.48 |
| 5ec32d06 | neither | 1587 | 21.26 | 66.00 | 93.3 | 96.5 | -0.46 | 1.29 | 1.00 |
| new commit ae0178e7 | neither | 1587 | 21.35 | 66.00 | 94.1 | 97.1 | -0.12 | 1.15 | 0.98 |
| 5ec32d06 | all | 3357 | 23.66 | 79.21 | 85.7 | 95.7 | 0.39 | 1.41 | 1.45 |
| new commit ae0178e7 | all | 3357 | 23.86 | 77.40 | 95.6 | 98.5 | 0.68 | 0.90 | 0.87 |
| 5ec32d06 | known occluder predicted | 1515 | 26.75 | 118.73 | 77.8 | 93.6 | 0.90 | 1.67 | 1.74 |
| new commit ae0178e7 | known occluder predicted | 1515 | 26.34 | 99.32 | 99.7 | 99.7 | 1.23 | 0.47 | 0.29 |
| 5ec32d06 | no known occluder predicted | 1842 | 21.44 | 61.53 | 92.2 | 97.4 | 0.03 | 1.14 | 1.14 |
| new commit ae0178e7 | no known occluder predicted | 1842 | 21.44 | 61.53 | 92.2 | 97.4 | 0.03 | 1.14 | 1.14 |
| 5ec32d06 | ids 52, 663, 3039 (microscope), both views | 3 | 138.64 | 168.80 | 0.0 | 0.0 | 138.62 | 1.98 | 1.26 |
| new commit ae0178e7 | ids 52, 663, 3039 (microscope), both views | 3 | 69.17 | 95.04 | 100.0 | 100.0 | 68.90 | 0.37 | 0.05 |
| 5ec32d06 | hotplate-ray looks (extra) | 148 | 59.00 | 155.48 | 41.9 | 52.7 | -18.13 | 2.58 | 1.44 |
| new commit ae0178e7 | hotplate-ray looks (extra) | 148 | 57.81 | 155.48 | 72.3 | 73.0 | -15.37 | 2.22 | 0.69 |
| 5ec32d06 | all, ids 52/663/3039 left out (extra) | 3354 | 23.65 | 78.90 | 85.7 | 95.8 | 0.35 | 1.40 | 1.45 |
| new commit ae0178e7 | all, ids 52/663/3039 left out (extra) | 3354 | 23.86 | 77.08 | 95.6 | 98.5 | 0.61 | 0.90 | 0.87 |

| version | edge set | looks | median err xy (mm) | p95 err xy (mm) | 2-D % (2.45 sd, full covariance) | 3-D % (2.80 sd, larger axis) | median signed along-LOS error (mm) | along z sd | across z sd |
|---|---|---|---|---|---|---|---|---|---|
| 5ec32d06 | all four | 2139 | 20.74 | 55.17 | 94.9 | 98.7 | -0.40 | 1.10 | 1.05 |
| 5ec32d06 | left+right+bottom | 332 | 26.91 | 151.53 | 76.8 | 80.7 | 14.23 | 2.79 | 1.08 |
| 5ec32d06 | left+top+bottom | 159 | 33.77 | 82.89 | 61.6 | 96.9 | 4.23 | 1.27 | 1.81 |
| 5ec32d06 | top+right+bottom | 576 | 30.11 | 64.30 | 66.3 | 98.3 | -0.14 | 0.91 | 1.97 |
| 5ec32d06 | left+top+right | 5 | 48.65 | 72.96 | 100.0 | 100.0 | 48.64 | 0.67 | 0.73 |
| 5ec32d06 | no fit (centre kept) | 146 | 52.69 | 166.93 | 73.3 | 74.0 | -24.04 | 1.79 | 0.39 |
| new commit ae0178e7 | all four | 1568 | 20.59 | 52.67 | 95.5 | 99.7 | -0.97 | 0.88 | 1.07 |
| new commit ae0178e7 | left+right+bottom | 256 | 24.78 | 117.39 | 82.0 | 86.3 | 7.21 | 1.99 | 1.10 |
| new commit ae0178e7 | left+top+bottom | 57 | 20.25 | 58.31 | 94.7 | 100.0 | -3.12 | 0.83 | 0.91 |
| new commit ae0178e7 | top+right+bottom | 65 | 27.09 | 62.50 | 69.2 | 96.9 | 0.28 | 0.82 | 2.06 |
| new commit ae0178e7 | left+top+right | 12 | 25.19 | 77.69 | 91.7 | 91.7 | -14.77 | 1.32 | 1.02 |
| new commit ae0178e7 | no fit (centre kept) | 1399 | 27.18 | 106.95 | 99.4 | 99.4 | 1.57 | 0.51 | 0.18 |

5ec32d06: 'neither' looks fitted from fewer than 4 edges: 81 of 1587 (5.1 %); all looks with no fit: 146
new commit ae0178e7: 'neither' looks fitted from fewer than 4 edges: 103 of 1587 (6.5 %); all looks with no fit: 1399
new vs 5ec32d06: more than 10 mm worse 156 looks, more than 10 mm better 291 looks; worse by group {'arm only': 95, 'both (arm and image edge)': 32, 'image edge only': 25, 'neither': 4}; better by group {'arm only': 235, 'both (arm and image edge)': 17, 'image edge only': 30, 'neither': 9}
PASS LINE (>= 95 % 2-D; 'no fit' and 'bottom hidden' not graded; the ids 52/663/3039 row is shown, not graded):
- 5ec32d06: pass: edge set left+top+right; fail: arm only (75.9), image edge only (88.7), both (arm and image edge) (86.1), neither (93.3), all (85.7), known occluder predicted (77.8), no known occluder predicted (92.2), hotplate-ray looks (extra) (41.9), all, ids 52/663/3039 left out (extra) (85.7), edge set all four (94.9), edge set left+right+bottom (76.8), edge set left+top+bottom (61.6), edge set top+right+bottom (66.3)
- new commit ae0178e7: pass: arm only, image edge only, both (arm and image edge), all, known occluder predicted, all, ids 52/663/3039 left out (extra), edge set all four; fail: neither (94.1), no known occluder predicted (92.2), hotplate-ray looks (extra) (72.3), edge set left+right+bottom (82.0), edge set left+top+bottom (94.7), edge set top+right+bottom (69.2), edge set left+top+right (91.7)

| truth threshold (render: pixels of the expected outline covered by something closer than the beaker's axis) | looks | render occluded | predicted | predicted but not in the render (false alarm) | in the render but not predicted (miss) | false-alarm rate (of predicted) | miss rate (of render-occluded) |
|---|---|---|---|---|---|---|---|
| at least 1 px | 3357 | 1658 | 1515 | 69 | 212 | 4.6 % | 12.8 % |
| at least 10 px | 3357 | 1623 | 1515 | 89 | 197 | 5.9 % | 12.1 % |
| at least 2 % of the outline | 3357 | 1588 | 1515 | 106 | 179 | 7.0 % | 11.3 % |
occluded images (the harness's stand-in arm, given to the source exactly): looks 1459, render-occluded 1446, predicted 1316, false alarms 6, misses 136
not occluded images (no arm box): looks 1898, render-occluded 212, predicted 199, false alarms 63, misses 76
what the missed occlusion is (geom: pixels, summed over the missed looks, top 8): [('image_check_occluder_geom', 41689), ('openarm_left_right_finger_visual_1', 7957), ('task_hotplate_top_plate', 1714), ('openarm_left_hand_visual_1', 1043), ('task_hotplate_base', 809), ('openarm_left_left_finger_visual_1', 443), ('openarm_left_right_finger_visual_0', 287), ('openarm_left_hand_visual_0', 277)]
false alarms: 69 looks; their predicted edges: [('0100', 14), ('1001', 11), ('1100', 9), ('0111', 9), ('0001', 8)]; mean covered_frac 0.132
per edge (render band of 1.84 px at the edge): left: predicted 864, render 817, false alarm 126, miss 79; top: predicted 1040, render 938, false alarm 315, miss 213; right: predicted 798, render 892, false alarm 58, miss 152; bottom: predicted 1023, render 1325, false alarm 64, miss 366
ids 52, 663, 3039 in the render check: 000052A: predicted True, render px 237, geoms [('micro_base', 237)]; 000663A: predicted True, render px 458, geoms [('micro_base', 458)]; 003039A: predicted True, render px 471, geoms [('micro_base', 471)]

Reading of 5c: ids 52/663/3039 (3 looks, the microscope) go from 0 % to 100 % 2-D (median error 138.6 to 69.2 mm; still large, the sd widening covers it). The 15 hotplate-ray positions improve (41.9 to 72.3 % in 5c, 47.0 to 48.3 % in 5b) and still fail 95 %. 'no fit (centre kept)' rose from 146 to 1399 looks in 5c: with an edge hidden by a predicted occluder fewer than 3 edges remain and the centre-kept path with the widened sd is used (99.4 % 2-D). More than 10 mm worse in 156 looks (95 of them arm only), better in 291.

### Predicted occlusion against the segmentation render (offline, 5c)
Truth: pixels of the expected outline covered by a non-beaker, non-bench-top geom nearer than the beaker axis.
| truth threshold | looks | render occluded | predicted | false alarms (predicted, not in render) | misses | false-alarm rate (of predicted) | miss rate (of render-occluded) |
|---|---|---|---|---|---|---|---|
| >= 1 px | 3357 | 1658 | 1515 | 69 | 212 | 4.6 % | 12.8 % |
| >= 10 px | 3357 | 1623 | 1515 | 89 | 197 | 5.9 % | 12.1 % |
| >= 2 % of outline | 3357 | 1588 | 1515 | 106 | 179 | 7.0 % | 11.3 % |

Occluded images (arm given exactly): 1459 looks, 1446 render-occluded, 1316 predicted, 6 false alarms, 136 misses. Unoccluded images: 1898 looks, 212 render-occluded, 199 predicted, 63 false alarms, 76 misses. Misses by geom (pixels): stand-in arm 41689, left-hand fingers 7957+443+287, hotplate top plate 1714, left hand 1043+277, hotplate base 809. Misses are mostly partial-edge cases: median missed look has 9.6 % of the outline covered (17 % in occluded images; 59 look have >20 % covered). Per edge (predicted / render / false alarm / miss): left 864/817/126/79, top 1040/938/315/213, right 798/892/58/152, bottom 1023/1325/64/366. Bottom misses are the largest group (hotplate-ray and arm-from-below cases). Probable causes (not tested): the outline is taken at the start estimate, boxes are sampled on faces (6x6), mesh links are bounding boxes.

### Step 5: linear (sandwich) covariance against shifted boxes (offline, no code change; timing5.py, timing5.csv)
5894 looks of the 5b set that were fitted (818 with 3 edges, 5076 with 4). Mean time per look: linear 0.621 ms, shifted boxes 20.33 ms (ratio 32.8; median 0.45 vs 14.2 ms). By edges used: 3 edges 1.15 vs 35.9 ms; 4 edges 0.54 vs 17.8 ms. Largest difference in the larger-axis sd (shifted minus linear): 6.79 mm (30 % relative; id 988 seed 3, 4 edges, 27.7 mm linear vs 34.5 mm shifted, mostly along the line of sight); p99 4.2 mm, median 0.05 mm. Largest difference along 6.79 mm, across 2.13 mm.

### Step 6: bench scenario, perception off
`cc_bench_scenarios.sh manual` (headless), three trees: main (46fae142 export), the 07116e36 export, and this branch (ae0178e7). The three CSVs (23890 bytes) are byte-identical (`cmp`): branch = main, old = main. Files: bench_manual_{main,old,branch}.csv and .environment.txt in this folder.

### Tests (all exit 0)
perception_known_occluders (new), perception_visible_features, perception_disagreement_log, perception_unsettled_depth, perception_no_peek, perception_detector, perception_image_check, perception_look_routine. Not run: the full suite; perception_kinds fails on a fault that was there before ('WorldObject' has no 'empty_count').

### PROVISIONAL / not done
PROVISIONAL: all of M989 (sources, edge rule, widening, outline at start estimate only, sampled faces, sphere as circle). Not done: arm prediction from sensed joints is not scored in 5c (exact stand-in used); no re-prediction at the fitted position; no sim run of the full task; 5b stub world lacks the microscope; furniture from the ground-truth source in the harness. Seen but not changed: 5b run time rose to 10 min with the predictor; the no-fit count in 5c rose to 1399.
