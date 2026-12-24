# Part 9 measurement: surface ambiguity (a) and the seed 1 sideways offset (b)

Written for: David (via the manager). Measurement only. No change in src/, experiments/, docs/ or config. No simulation was run: every number comes from the saved sighting logs of the 2026-12-23 touchdown runs (~/scratch/touchdown_diag/run_s1..3/sighting_log.jsonl). The decided direction (near an ambiguous edge the robot stays unsure, one Gaussian covering both candidates) is not built here.

## Plain summary

1. **Ambiguity is real but rare in what we have.** Depth was used to choose the support surface only after the beaker was released (the depth image is only rendered while an object is unsettled). That gives 13 depth-scored sightings over the three seeds. In 4 of them (31%) the depth fits both the hotplate top and the bench top within 3 standard deviations. The 13 come from one release per seed, so they are not independent. Before the release no depth was scored, so the rate before release is not measured.
2. **The two candidate positions are far apart.** Where both fit, the hotplate-top and bench-top base points are 69 to 86 mm apart horizontally (median 77 mm), with the plate top 68 mm higher. Both still fit because the 3 sd gate (the depth's and the ray's uncertainty combined, about 2 to 3 cm per sd in these runs) is wide enough to reach both.
3. **Repeat looks from the same viewpoint do not move the estimate.** In 698 repeat looks where the surface did not change, the fused estimate moved by 0.00 mm every time. The fusion counts no new evidence from a viewpoint it has already used, and the surface re-location (_resurface) only runs when the surface changes. The raw per-look sighting of each repeat look does differ by a median of 11 to 13 mm, but the fusion does not use it.
4. **The seed 1 sideways offset comes from the stand-in detector's designed noise, not from the segmentation edges.** Per look, seed 1's estimate sits a median 11.4 mm to the camera's right of the truth. The medians of the parts are about 7 mm from the detector's designed box noise (mostly the per-viewpoint steady offset), about 5 mm from the camera's believed-pose error, and about 3 mm from the locator's own model bias. They do not add up exactly to the total median, because each is a separate median. The anti-aliased segmentation edges contribute 0.2 mm (median). The largest segmentation-driven errors are rows where an arm finger hides part of the beaker, not anti-aliasing.
5. **Important for the decision:** the size of that offset is set by PROVISIONAL config values (offset_px 3, wobble_px 2, row M475). It is a consequence of those numbers, not a measured property of a real detector.
6. **Open:** the depth-ambiguity sample is small (13). A bigger one needs depth on every look, which changes the surface choice, so it is David's call (see Needs a decision).

## Method and the decision rules used

- **Logs and reconstruction.** Each logged sighting has the camera pose the robot believed, the detector box, sigma_px, the true beaker base, the true camera pose and the true silhouette (occlusion_truth.outline, from the camera model at the true pose). I rebuilt the candidate hits with the repo's own `locate()` (src/perception/locator.py), using the box centre, sigma_px, the beaker's catalogue height (0.10 m) and radius (0.035 m), box_bias_coef 0.25, bench top 0.960 m and hotplate top 1.028 m (task_heights), and the hotplate footprint test from source.py. Check: for every box-centre sighting the rebuilt hit reproduces the logged estimate exactly (max 0.00 mm; n = 121, 60, 145 for seeds 1, 2, 3).
- **"Fits" (a).** A candidate fits when its depth score, as logged in `surface_scores`, is at or below `gate_sigma` = 3 (PERCEPTION_CFG). The score is the distance from the depth centre to the candidate centre divided by the combined sd (depth sd and ray sd), so 3 means 3 sd. "Ambiguous" = both the hotplate and the bench candidate fit.
- **Sideways (b).** "Sideways" is the camera's right axis with its vertical component removed (true camera), in mm. "Along" is the horizontal optical direction. The per-look error is `est - true base`. It splits exactly into four terms for box-centre sightings (checked: gap 0.00 mm in every row):
  - D_pose: locate(box centre, believed camera) minus locate(box centre, true camera).
  - D_designed: locate(noisy box centre) minus locate(clean segmentation box centre), at the same true camera. This is the detector's added box shift (steady offset, wobble, blur, per-edge noise).
  - D_seg: locate(clean segmentation box centre) minus locate(true silhouette centre). This is the anti-aliasing plus occlusion term.
  - D_model: locate(true silhouette centre) minus the true base. This is the locator's own bias (the ray through the silhouette centre is not the base).
  - D_steady: the steady offset part only, k x steady_offset_ref_px, for comparison with D_designed.
- **Repeat-look classes (a3).** The fusion's own flag `evidence_added` (a new viewpoint was fused) is the test for "same viewpoint". The surface test follows `_resurface`: a repeat look is re-located only when an earlier evidence entry has a different surface. The surfaces of the evidence entries were rebuilt from the log (tagged evidence rows only; depth-path rows have no tag and are never re-located). `_resurface` itself writes nothing to the log, so these events are reconstructed.

## Numbers

### (a)(1) How often depth is ambiguous between bench and hotplate

| seed | detections in log | sightings with both candidates depth-scored | ambiguous (both fit, ≤ 3 sd) |
|---|---|---|---|
| 1 | 331 | 9 | 2 |
| 2 | 294 | 2 | 0 |
| 3 | 313 | 2 | 2 |
| **all** | 938 | **13** | **4 (31%)** |

Scores (sd units; hotplate / bench): seed 1 hotplate 0.10 to 0.84, bench 2.37 to 4.29 (bench fits in 2 of 9); seed 2 hotplate 0.11 to 0.26, bench 3.53 and 4.10 (no fit); seed 3 hotplate 0.14 to 0.20, bench 1.72 and 1.85 (both fit). The 4 depth-path sightings in seed 3 (path "depth") never reach the surface choice, so they are not counted.

### (a)(2) How far apart the two candidate positions are (horizontal, mm)

| set | n | min | median | max |
|---|---|---|---|---|
| ambiguous sightings (both fit) | 4 | 68.8 | 77.3 | 85.7 |
| all sightings where both candidates are valid (no depth needed) | 305 | 58.9 | 82.4 | 101.8 |

The vertical step between the two candidates is 68 mm (plate top 1.028 m, bench top 0.960 m). The per-look sigma of these sightings is 21 to 25 mm (sigma_px 4.7 to 5.5 px).

### (a)(3) Do repeat looks from the same viewpoint shift the estimate?

Repeat looks = claimed sightings of an object that already had a claimed sighting, with no new viewpoint fused.

| class (fusion flag + surface test) | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| A: repeat, no new viewpoint, same surface | n=248, fused change 0.00 mm (max 0.00) | n=216, 0.00 mm (max 0.00) | n=234, 0.00 mm (max 0.00) |
| B: repeat, no new viewpoint, surface changed | n=1, 5.1 mm | n=0 | n=1, 0.0 mm |
| C: new viewpoint, same surface | n=8, median 7.2 mm (max 196.9, after the release) | n=3, median 5.7 mm (max 20.3) | n=9, median 5.8 mm (max 21.2) |
| D: new viewpoint, surface changed | n=0 | n=1, 191.6 mm | n=0 |
| E: depth-path sighting (no surface tag) | n=0 | n=0 | n=4 (one 216.6 mm, the first depth look after release) |

- Class A: the raw own estimates of the two repeat looks differ by a median of 11.7, 13.0 and 10.6 mm (max 82, 69 and 89 mm). The fusion ignores these, so they do not shift the fused estimate.
- The one class-D event (seed 2, 191.6 mm) is the first hotplate sighting after release re-locating all bench evidence onto the plate. The class-B event in seed 1 moved 5.1 mm with the same re-location rule. The logs do not record the rebuild, so why the two differ (probably the prior's weight) is not established.

Answer: no. When the chosen surface does not change, the fused estimate does not move on a repeat look from a used viewpoint (0.00 mm in 698 cases). The estimate moves only when a new viewpoint is fused (C, a few mm to tens of mm) or when the surface changes (D, B).

### (b) The seed 1 sideways offset

Per look, estimate minus truth, camera-right (sideways) component, mm (visible-feature and box-centre sightings: n = 256, 218, 245):

| seed | E_total median | mean | sd | min | max | D_designed median | D_pose median | D_model median | D_seg median |
|---|---|---|---|---|---|---|---|---|---|
| 1 | -11.4 | -9.4 | 10.9 | -27.6 | +39.8 | -7.1 | -4.7 | -2.7 | -0.2 |
| 2 | -15.2 | -13.7 | 8.4 | -34.2 | +15.8 | -9.7 | -5.7 | -2.7 | -0.3 |
| 3 | -2.9 | -2.3 | 12.8 | -30.6 | +47.1 | -4.2 | +4.7 | -3.8 | -0.05 |

- Variance: the designed term has sd 9.0, 8.3 and 9.6 mm, against 10.9, 8.4 and 12.8 mm for the total. The predicted designed sd (sigma_px x zc / f, median per look) is 10.5, 10.7 and 9.8 mm. The observed/predicted ratio is 0.85, 0.76 and 0.95.
- Per viewpoint (the detector draws one steady offset per viewpoint): seed 1 has 8 draws, of which one covers 212 of 256 looks (mean -12.4 mm, within-draw sd 5.6 mm). Draw-by-draw, E_total tracks the designed steady offset: seed 1 draw 6 -12.4 vs -7.3 mm; seed 3 draw 7 -25.2 vs -19.9; seed 3 draw 8 -5.3 vs -4.9. Correlation of E_total with D_steady over all looks: 0.77, 0.67, 0.76 (seeds 1, 2, 3).
- Correlation of E_total with D_designed: 0.93, 0.96, 0.88. With D_seg: 0.27, 0.24, 0.51 (seed 3's is from arm-occluded rows).
- Planning estimate (fused, last before-release look): seed 1 -3.2 mm sideways, +6.2 mm along, 7.0 mm horizontal error; seed 2 -0.4 sideways, -4.2 along; seed 3 -4.5 sideways, -2.1 along. The fused estimate is smaller than the per-look median because repeat looks from one viewpoint are counted once, and the per-look medians are weighted by how often each viewpoint was seen. The 18.9 mm DOWN start and the 8.74 mm place offset are plan-level quantities; this measurement does not reproduce them.

Segmentation (anti-aliasing) check (a): sightings with no occluder in the view and the box inside the image (n = 109, 91, 60). Clean segmentation box edges minus the pixel-centre-quantised true silhouette: median 0 px on every edge, mean between -0.8 and +0.5 px, range -1 to +1 px. The centre shift from this is between -0.13 and +0.03 px (under 0.3 mm). Every row with a large segmentation error has an arm, hand or finger in front of the beaker (occ_px 225 to 1,600 px): seed 3 for a run of about 40 looks from t = 52.8 s to 73.8 s (errors up to 19 mm sideways), seed 1 at t = 57.4 to 57.8 s and 87.2 to 87.6 s (up to 6.7 mm), seed 2 at t = 61.4 s (5.4 mm). These are occlusion, not anti-aliasing.

## Which explanation the numbers support

- **Designed detector bias (option 1): supported.** The per-viewpoint steady offset (3 reference px sd, times the box scale k, median about 1.45, so about 4.3 px per axis) gives an expected sideways spread of about 9 to 10 mm per viewpoint at the observed ranges (0.52 to 0.58 m, about 2.1 mm per pixel). That matches the observed spread (predicted 10.5, 10.7, 9.8 mm; observed 9.0, 8.3, 9.6 mm). The per-viewpoint means follow the draws.
- **Segmentation edge shift (option 2): not supported.** It explains 0.2 mm of the median and less than 1% of the variance in seeds 1 and 2 (variance 1.5 and 0.5 mm^2 against 119 and 71 mm^2 total). In seed 3 it explains 26 mm^2 of 164 mm^2, all of it from occluded rows.
- **Other contributors not in the two options:** the believed camera pose (about -5 mm systematic in seeds 1 and 2, +5 mm in seed 3) and the locator model bias (about -3 mm).
- **Confidence:** high that the anti-aliased edges are not the cause (direct measurement, median 0 px). Moderate-to-high that the designed steady offset is the main cause of the viewpoint-to-viewpoint offset: the decomposition is exact by construction, but there are only 8, 5 and 11 steady draws per seed, so the per-viewpoint comparison rests on few draws. The offset is also PROVISIONAL (see Needs a decision).
- **What would settle it:** a scratch run (not a config change) with the steady offset set to zero. The median sideways error of seed 1 should fall from -11 mm to about the pose plus model part (about -8 mm). A second check is an oracle-box run (the detector returns the true silhouette). Neither has been run. Both need one simulation each.

## Could not do / limits

- Ambiguity rate before the release: no depth was scored before release in these runs, so it is not measured.
- Depth-scored sample: 13 sightings from one release per seed (not independent). A confidence interval on the 31% is wide; I have not computed one.
- Logs come from postplace-fix 25f0b662; HEAD is 27208d60. Between them, src/perception only has constant renames (BEAKER_ID, HOTPLATE_ID, BENCH_ID; values unchanged) and the slip rule in robot_moves.py (a bare position now raises). I checked the diff: no PERCEPTION_CFG or DEPTH_LOCATOR_CFG number changed. I did not re-run on HEAD.
- The _resurface events were reconstructed from the log (the log does not record them).
- Bench-frame x and y components were not tabulated; the sideways and along components were.

## Needs a decision

1. **More depth-scored sightings.** Depth on every look would give a bigger sample for (a)(1), but it changes which surface is chosen (depth is rule 1 of `_choose_support`), so the run would not be the report's run. David's call.
2. **The steady offset size.** offset_px 3 and wobble_px 2 are PROVISIONAL (row M475). The sideways bias is their consequence. Whether to keep them is David's call.
3. **The settling runs** in "What would settle it" (zero steady offset; oracle box). Each is one simulation. Not run.
4. **Decided direction (not built):** the measured 31% ambiguity and 69 to 86 mm separation are the inputs to that decision; no action taken here.

## Noticed, not changed

- The estimate jump on the first hotplate sighting after release is 5.1 mm (seed 1, a repeat look) against 191.6 mm (seed 2, a new viewpoint). The logs do not record the rebuild, so the reason is not established.
- The sighting log does not record `_resurface` events (stats["resurfaced"] is not logged). The reconstruction above is the only record.
- Per-look summaries weight repeated looks from one viewpoint (212 of 256 looks in seed 1). The plan uses the fused estimate, so the per-look median (-11 mm) overstates the planning error (-3 mm).
- Arm-occluded rows give the largest segmentation errors (up to 19 mm), and in seed 3 they cover about 40 consecutive looks (t = 52.8 to 73.8 s). The known-occluder path (visible_features) is what should handle these; I did not check how well it does.

## Scripts and outputs (not in the repo)

- ~/scratch/p9/analyze_p9.py (parts a, a3, a3b, b), ~/scratch/p9/part_b2.py (AA check, per-path statistics), ~/scratch/p9/part_b3.py (per-draw statistics, occlusion rows), ~/scratch/p9/final2.py (fused error, steady offsets).
- Full output: ~/scratch/p9/out_all.txt.

## Technical block

- Repo: /home/vboxuser/projects/openarm-tracer-sim, branch main, HEAD 27208d60 at the start of the job. Nothing in the repo was changed except this report.
- Saved logs: ~/scratch/touchdown_diag/run_s1/sighting_log.jsonl (334 rows: 331 detections), run_s2 (296 rows: 294 detections), run_s3 (343 rows: 313 detections). Made on postplace-fix 25f0b662 (see Limits).
- Config values used: gate_sigma 3; box_bias_coef 0.25; offset_px 3; wobble_px 2; redraw_angle_deg 10; redraw_move_m 0.3; beaker height 0.10 m and radius 0.035 m; bench top 0.960 m; hotplate top 1.028 m; hotplate centre (0.80, 0.66) m.
- Sample sizes: depth-scored sightings 13 (4 ambiguous); candidate-separation rows 305; claimed sightings with a detection 258 / 221 / 249; repeat-look classes A/B/C/D/E as in the table; (b) rows 256 / 218 / 245.
- Validation: rebuilt box-centre estimates reproduce logged estimates exactly (0.00 mm); the (b) decomposition is exact for box-centre rows (gap 0.00 mm).
- Tests run: none (no code changed). Simulations run: none.
- Not built: the decided direction (one Gaussian covering both candidates) is not built, as instructed.
