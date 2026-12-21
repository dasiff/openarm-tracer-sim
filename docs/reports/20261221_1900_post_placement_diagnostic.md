# Post-placement error diagnostic (Dec 21, branch diag-post-place)

Written for: David (and the manager session), to decide what to fix. Plain-language summary first, then the tables, then what could not be determined.

## Summary in plain language

**What I did.** I added logging only: for every time the robot's camera sees the beaker ("a sighting") the run now writes one line with the time, the phase (before the pick, while held, after release), the camera pose the robot believes and the true one, the estimate and its uncertainty, which box edges were used, which edges the robot's own "known occluder" prediction called hidden, the true beaker position, which draw of the stand-in detector's steady offset was in use, and the fused estimate and uncertainty after the update. It also writes the true occlusion of the beaker's outline from a separate render (offline scoring only; no robot code reads it), and one line for every grasp, release, drop, push or settle event. With the flag off nothing changes: the perception-off manual bench output is byte-identical to main, and a seed-2 run with and without the flag has identical episode, perception, kinds and pick-gap logs. I then ran checkpoint-2 seeds 1, 2 and 3 one at a time (seed 1 and 3 SUCCESS, seed 2 FAILED at the pick; the same failure happens with the flag off, so it is not caused by the logging).

**What I found.**
1. **The "known occluder" prediction is broken in these runs.** In 643 of the 686 sightings that had a prediction (93.7 %), it said all four edges of the beaker were hidden and 100 % of its outline covered. I rebuilt the robot's link shapes offline for one sighting and reproduced the logged numbers exactly (cut 16.4458 px, covered 1.0): the shape responsible is `eagle_cam_body_box`, the box around the camera's own housing. The camera sits inside that box, so its projection covers the whole image. The render shows no such occlusion (no arm in front: 0 of 323 looks occluded by at least 10 pixels). Effects: the visible-feature fit is almost never used (20 of 834 sightings), the sd is inflated (median about 60 mm against a median error of about 20 mm), and the coverage figure (98 %) looks good only because the sd is about three times too large.
2. **The release rule of Dec 20 is built, but it did not run in any of these runs.** While held, the position is hand + grasp offset (`robot_moves.py:244`). On release it is the hand pose (`:222-223`), and the place look (`:224`) is asked for. But in seed 1 and seed 3 the gripper's squeeze fell below the hold threshold before the fingers had opened by 5 mm, so the robot logged a **drop** (`drop:pressure`, seed 1 at 83.52 s; `drop:slip`, seed 3, about 50 times in a row from 85.95 s to 97.95 s) and never a release. A drop sets the position to the hand with an sd of half the hand height (555 mm in seed 1), marks the beaker unsettled, and locates it by depth.
3. **The post-placement error comes from the depth re-seed after the drop, not from the release position.** Right after the drop the hand-based position was good (seed 1: 5.0 mm; seed 3: 16 mm horizontally). Then three consecutive depth sightings that agree within 10 mm "settle" the beaker, and `reseed` throws the hand-based position away and rebuilds the estimate from those three sightings only (`fusion.py:214-221`). The depth sightings were biased because the robot's own hand and arm were still in front of the beaker (seed 1: the hand covered 650-670 of the outline's pixels; seed 3: the arm covered about 18 %), and the depth path has no occlusion handling. The three sightings come from one viewpoint but `reseed` counts them as three independent ones, so the sd shrank to 8.9 mm (seed 1) while the error was 69.6 mm = 7.8 sd. Seed 3: error 22.9 mm, 18.9 mm sd (1.2 sd), height 11 mm too low.
4. **Camera pose uncertainty is not in any sighting's sd.** The camera belief was off by about 5 to 16 mm and moved each sighting by about the same (median 4.9, 6.0 and 16.0 mm in seeds 1, 2, 3; seed 3 has a steady 16 mm). Nothing in `src/perception` reads the localizer's covariance.

**What it means.** The end-of-run beaker errors (70 mm in seed 1, 23 mm in seed 3) are not detector noise. In seed 1 almost all of the error is the depth re-seed on a view where the hand was still in the way (camera pose part 4.9 mm, the rest about 69 mm). In seed 3 the camera pose part is 16.0 mm and the rest 18.7 mm. Fixing the camera-housing box in the occluder prediction, giving depth sightings an occlusion check or a wider sd, making `reseed` respect the same-viewpoint rule, and keeping the hand-based position as a prior after a drop are all design choices; I changed none of them.

## What ran

Branch `diag-post-place` from `overnight-2-vfp-fix` 493da24a, worktree `/home/vboxuser/projects/ot-diag-pp`. Logging commits b8e56c73 and 0486f944 (the second fixes the truth render, see below). Runs (CAP_GB 6, one at a time, serial in tmux): `data/runs/diagpp2_s1_20261221_173301` (SUCCESS, 104.69 s), `diagpp2_s2_20261221_173301` (FAILED, pick failed after 2 tries, 75.55 s, no grasp, so no placement), `diagpp2_s3_20261221_173301` (SUCCESS, 114.63 s), control `diagpp2ctl_s2_20261221_182447` (no flag, same failure). A first set of runs (`diagpp_s1`, `diagpp_s2`) had a polluted truth render (stray geom ids on the beaker's silhouette from an anti-aliased render: every look counted as occluded at 1 px); seed 3 of that set was stopped. The first and second seed-1 runs have byte-identical episode and perception logs. Truth render in the final runs: a separate render without anti-aliasing, with the clean depth.

## Part A: predicted hidden edges against the segmentation render

Definitions (as in the image check, docs/reports/20261221_1530_known_occluders.md): the render truth counts pixels of the expected outline (taken at the TRUE beaker position and the TRUE camera) covered by a non-beaker, non-bench-top geom nearer than the beaker's axis; a look is "render occluded" at three thresholds (at least 1 pixel, at least 10 pixels, at least 2 % of the outline). "Predicted" = any edge predicted hidden. False alarm = predicted and not in the render; miss = in the render and not predicted. "Arm in front" = the render shows a robot (openarm_*) geom inside the outline. This split is taken from the render, so a false alarm can only be in the "no arm in front" group by construction at 1 px.

### A1. As the robot made it (logged), all three seeds pooled; per seed in tables.md
**all seeds**: sightings 834, scored (prediction and render both present) 686, no prediction (depth-located or held) 18, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 686 | 423 | 669 | 246 | 0 | 36.8 % | 0.0 % |
| >= 1 px | arm in front | 363 | 363 | 363 | 0 | 0 | 0.0 % | 0.0 % |
| >= 1 px | no arm in front | 323 | 60 | 306 | 246 | 0 | 80.4 % | 0.0 % |
| >= 10 px | all | 686 | 315 | 669 | 354 | 0 | 52.9 % | 0.0 % |
| >= 10 px | arm in front | 363 | 315 | 363 | 48 | 0 | 13.2 % | 0.0 % |
| >= 10 px | no arm in front | 323 | 0 | 306 | 306 | 0 | 100.0 % | n/a |
| >= 2 % of outline | all | 686 | 287 | 669 | 382 | 0 | 57.1 % | 0.0 % |
| >= 2 % of outline | arm in front | 363 | 287 | 363 | 76 | 0 | 20.9 % | 0.0 % |
| >= 2 % of outline | no arm in front | 323 | 0 | 306 | 306 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 658 | 111 | 547 | 0 |
| top | 662 | 56 | 606 | 0 |
| right | 661 | 229 | 433 | 1 |
| bottom | 650 | 226 | 424 | 0 |



Predicted-hidden edges are almost never wrong in the "miss" direction (1 edge in 686 looks), because the camera-housing box hides everything; the false alarms are 80 to 100 % of the predictions in looks with no arm in front.

### A2. Offline, with the camera's own housing box taken out (supplementary, approximate)
Recomputed from the episode log's base pose, pedestal and arm joints at the capture time (head fixed at pan 0, tilt 50 deg), the lab map and the hotplate boxes; no loose furniture; nearest episode row in time. Treat as indicative only.
**all seeds**: sightings 834, scored (prediction and render both present) 686, no prediction (depth-located or held) 18, no render truth 0

| render truth | split | looks | render occluded | predicted | false alarms (predicted, not in render) | misses (in render, not predicted) | false-alarm rate (of predicted) | miss rate (of render occluded) |
|---|---|---|---|---|---|---|---|---|
| >= 1 px | all | 686 | 423 | 409 | 47 | 61 | 11.5 % | 14.4 % |
| >= 1 px | arm in front | 363 | 363 | 337 | 0 | 26 | 0.0 % | 7.2 % |
| >= 1 px | no arm in front | 323 | 60 | 72 | 47 | 35 | 65.3 % | 58.3 % |
| >= 10 px | all | 686 | 315 | 409 | 118 | 24 | 28.9 % | 7.6 % |
| >= 10 px | arm in front | 363 | 315 | 337 | 46 | 24 | 13.6 % | 7.6 % |
| >= 10 px | no arm in front | 323 | 0 | 72 | 72 | 0 | 100.0 % | n/a |
| >= 2 % of outline | all | 686 | 287 | 409 | 141 | 19 | 34.5 % | 6.6 % |
| >= 2 % of outline | arm in front | 363 | 287 | 337 | 69 | 19 | 20.5 % | 6.6 % |
| >= 2 % of outline | no arm in front | 323 | 0 | 72 | 72 | 0 | 100.0 % | n/a |

Per edge (render band 1.84 px at the edge, >= 1 px):

| edge | predicted | render | false alarm | miss |
|---|---|---|---|---|
| left | 180 | 111 | 96 | 27 |
| top | 127 | 56 | 90 | 19 |
| right | 228 | 229 | 74 | 75 |
| bottom | 394 | 226 | 200 | 32 |



### A3. Coverage of the sightings (2-D, 2.45 sd)
| set | group | sightings | within 2.45 sd (2-D, full covariance where the fit gave one) | median xy error (mm) |
|---|---|---|---|---|
| seed 1 | all | 345 | 97.7 % | 19.0 |
| seed 1 | before_pick | 169 | 98.8 % | 18.4 |
| seed 1 | after_release | 106 | 94.3 % | 19.2 |
| seed 1 | held (depth) | 70 | 100.0 % | 20.2 |
| seed 1 | fit path | 8 | 75.0 % | 62.6 |
| seed 1 | centre path | 256 | 100.0 % | 18.2 |
| seed 1 | arm in front | 213 | 97.2 % | 19.0 |
| seed 1 | no arm in front | 132 | 98.5 % | 18.5 |
| seed 2 | all | 163 | 100.0 % | 23.4 |
| seed 2 | before_pick | 163 | 100.0 % | 23.4 |
| seed 2 | fit path | 1 | 100.0 % | 16.3 |
| seed 2 | centre path | 162 | 100.0 % | 23.4 |
| seed 2 | arm in front | 66 | 100.0 % | 24.0 |
| seed 2 | no arm in front | 97 | 100.0 % | 22.8 |
| seed 3 | all | 326 | 97.2 % | 20.4 |
| seed 3 | before_pick | 182 | 100.0 % | 18.5 |
| seed 3 | after_release | 84 | 100.0 % | 16.5 |
| seed 3 | held (depth) | 60 | 85.0 % | 37.4 |
| seed 3 | fit path | 11 | 100.0 % | 30.8 |
| seed 3 | centre path | 248 | 100.0 % | 17.1 |
| seed 3 | arm in front | 232 | 96.1 % | 22.9 |
| seed 3 | no arm in front | 94 | 100.0 % | 16.8 |
| all seeds | all | 834 | 98.0 % | 20.7 |
| all seeds | before_pick | 514 | 99.6 % | 20.6 |
| all seeds | after_release | 190 | 96.8 % | 18.2 |
| all seeds | held (depth) | 130 | 93.1 % | 25.2 |
| all seeds | fit path | 20 | 90.0 % | 31.4 |
| all seeds | centre path | 666 | 100.0 % | 19.6 |
| all seeds | arm in front | 511 | 97.1 % | 21.4 |
| all seeds | no arm in front | 323 | 99.4 % | 19.7 |

Predicted all four edges hidden with 100 % of the outline covered: 643 of 686 sightings that had a prediction (93.7 %).



Median xy error of a sighting: 20.7 mm over all 834. Coverage 98 % overall, 100 % on the centre path (where the sd is inflated by the bug), 90 % on the 20 fit-path sightings.

## Part B: post-placement error

### B-a. Is the Dec 20 release rule built; what sets the beaker position at release; what changes it afterwards
- Held: the grasp stores the offset (estimate minus pad) at `src/perception/robot_moves.py:167` and the estimate is pad + offset while held (`robot_moves.py:244`, via `fusion.set_held`, `src/perception/fusion.py:196-202`).
- Release (fingers open more than `release_open_m` 5 mm past the grasp travel, `robot_moves.py:221`): position = the hand's pad point (`:222` `fusion.release`, `fusion.py:257`), sd = `slip_sd_m` 5 mm (`:223` `set_position`, `fusion.py:204`), look reason "release" (`:224`), not unsettled. This is the Dec 20 rule. Note the offset is not added back: the position is the pad point.
- The place success-check look: `source.py:359` (`_judge_look`) with `look_result.py:47-85` (`apply_look`): a clear look with the object present returns STILL and changes nothing; only a MOVED verdict (`look_result.py:76-77`) moves it.
- In these runs the release branch never ran. The drop checks (`robot_moves.py:229` pressure < `hold_squeeze_N` 2 N, `:231` fingers closed past the grasp width, `:235` a depth sighting more than `slip_check_m` 5 cm from the hand-predicted place) are tested after the release test, and the squeeze falls first when the gripper begins to open. Events (from the new event rows): seed 1: grasp 69.22 s, `drop:pressure` 83.52 s (the place DOWN landed at 83.21 s), settled 85.55 s. Seed 3: grasp 85.64 s, then `drop:slip` / grasp alternating every 0.1 s about 50 times to 97.95 s, settled 99.15 s (the real OPEN was at 97.76 s). Seed 2 never grasped.
- A drop (`robot_moves.py:237-243`): position = the pad point, sd = max(5 mm, pad height / `reach_sd_n` 2) (555 mm in seed 1, 507-560 mm in seed 3), unsettled (so sightings are located by depth, `source.py:517-523` via `_depth_sighting` `:498-513`), look reason "drop:..".
- What changes the position afterwards: (1) the resting run: `settle_count` 3 consecutive claimed sightings within `settle_radius_m` 1 cm call `fusion.reseed` (`robot_moves.py:198-209`; `fusion.py:214-221`), which restarts the evidence from those three sightings only, so the hand-based position is dropped; (2) a MOVED look (`look_result.py:76-77`); (3) a push (`robot_moves.py:176-190`); (4) ordinary new-viewpoint evidence (`fusion.py:166`).

### B-b. Does each sighting's sd include the camera-pose uncertainty; where does the localizer's uncertainty go
No. The sd is the pixel sd of the detection through the ray geometry: `src/perception/source.py:538-541` (`locate(... det.sigma_px ...)`), the fit's covariance of the box edges plus the box-centre bias and the occlusion strip (`source.py:545-564`, `visible_features.py:283-380`), or the depth locator's sd (`source.py:513`). The camera pose is used as given: the believed base pose plus sensed joints (`camera_frames.py:140-151` `_believed_camera`). `BasePose.cov` exists (`src/world_model.py:52`, filled when the localizer gives it) but I found no reader of it in `src/perception/` (a grep for cov, localiz, pose_sd found none); where else the localizer's covariance is used I did not check. Measured effect (logged believed against true camera, sightings re-located offline with the true camera): median shift of a sighting 4.9 mm (seed 1), 6.0 mm (seed 2), 16.0 mm (seed 3; p95 16.0, a steady bias), as a share of the sd: median 0.10, 0.10, 0.29.

### B-c. Repeated looks: a floor for the steady offset; does anything stop same-viewpoint looks from shrinking the sd
- Floor: `fusion.py:100-103` `_sigma` = max(1/sqrt(precision), floor_m / sqrt(number of viewpoints used)); floor_m is the steady-offset part of the newest evidence (`fusion.py:112`). It falls with the square root of the viewpoint count (it treats every viewpoint's offset draw as independent; the detector redraws it past 10 deg or 0.3 m, the same thresholds).
- Same viewpoint: `fusion.py:86-95` and `:166`: a sighting from a used viewpoint is claimed and counted but adds no evidence. Measured: evidence was added by 6 of 274 claimed sightings (seed 1), 3 of 162 (seed 2), 9 of 265 (seed 3).
- Exception: `fusion.reseed` (`fusion.py:214-221`) adds every item through `_add_evidence` with no same-viewpoint test. Seed 1: three depth sightings from one viewpoint, each sd about 15.5 mm, became precision 12625 (sd 8.9 mm) and 3 viewpoints (the floor also divided by sqrt 3), while the error was 69.6 mm. The depth sd and floor come from the depth locator (`source.py:508-513`).
- `set_position` (`fusion.py:204-212`) restarts the precision at the given sd but keeps the old viewpoint list.

### B-d. Per seed: fused error and sd over time, with the pick, release and end marked
(Fused error = fused estimate against the true beaker position; "RELEASE / DROP" is the first tick after the held flag fell.)
### Seed 1
| sim time (s) | marker | fused error xy (mm) | fused error z (mm) | fused sd (mm) | held |
|---|---|---|---|---|---|
| 36.0 |  | 80.3 | +0.2 | 144.4 | False |
| 36.0 | first confirmed | 80.3 | +0.2 | 144.4 | False |
| 40.0 |  | 40.8 | +0.2 | 47.2 | False |
| 50.0 |  | 26.6 | +0.2 | 23.2 | False |
| 60.0 |  | 26.6 | +0.2 | 23.2 | False |
| 69.2 | just before pick (grasp) | 27.8 | +0.2 | 23.2 | False |
| 69.4 | PICK | 27.8 | +0.2 | 5.0 | True |
| 70.0 |  | 27.8 | +0.2 | 5.0 | True |
| 80.0 |  | 29.1 | +16.9 | 5.0 | True |
| 83.4 | last held tick | 28.2 | +21.9 | 5.0 | True |
| 83.6 | RELEASE / DROP | 5.0 | +83.7 | 555.2 | False |
| 84.6 | release + 1 s | 5.0 | +82.6 | 555.2 | False |
| 86.6 | release + 3 s | 69.6 | +34.5 | 8.9 | False |
| 90.0 |  | 69.6 | +34.5 | 8.9 | False |
| 100.0 |  | 69.6 | +34.5 | 8.9 | False |
| 104.6 | END | 69.6 | +34.5 | 8.9 | False |

End error split: {"note": "reseed from the 3 sightings at [85.0, 85.2, 85.4]", "n_items": 3, "end_err_xy_mm": 69.58295649788475, "end_err_3d_mm": 77.6717429668102, "end_sd_mm": 8.89981001489078, "reproduce_mm": 0.0, "split": {"camera pose": [4.859110029921747, 0.48604885613161924, 0.0012572813568034746], "steady offset (not determinable for depth sightings) + rest": [69.26584549722396, 69.09690764175312, 34.51123061093675]}, "steady_offset_draws": [6]}

Events (robot-move events, first 12): 69.22 ['grasp'] sd 5.0 mm; 83.52 ['drop:pressure'] sd 555.2 mm; 85.55 ['settled'] sd 8.9 mm


### Seed 2
| sim time (s) | marker | fused error xy (mm) | fused error z (mm) | fused sd (mm) | held |
|---|---|---|---|---|---|
| 43.4 |  | 97.6 | +0.2 | 110.2 | False |
| 43.4 | first confirmed | 97.6 | +0.2 | 110.2 | False |
| 50.0 |  | 25.5 | +0.2 | 46.2 | False |
| 60.0 |  | 25.5 | +0.2 | 46.2 | False |
| 70.0 |  | 25.5 | +0.2 | 46.2 | False |
| 75.4 | END | 25.5 | +0.2 | 46.2 | False |

End error split: {"note": "no reset: evidence only", "n_items": 4, "end_err_xy_mm": 25.535487277780568, "end_err_3d_mm": 25.536160460898245, "end_sd_mm": 46.18805182025009, "reproduce_mm": 1.570092458683775e-13, "split": {"camera pose": [6.092834992216215, -1.452287357143596, -1.1102230246251565e-13], "steady offset": [12.082186633385247, 12.078160869158264, 0.0], "rest": [15.928481430382252, 14.9096137657659, 0.18541998557242145]}, "steady_offset_draws": [0, 1, 2, 3]}

Events (robot-move events, first 12): 


### Seed 3
| sim time (s) | marker | fused error xy (mm) | fused error z (mm) | fused sd (mm) | held |
|---|---|---|---|---|---|
| 49.8 |  | 14.3 | +0.2 | 151.1 | False |
| 49.8 | first confirmed | 14.3 | +0.2 | 151.1 | False |
| 50.0 |  | 14.3 | +0.2 | 151.1 | False |
| 60.0 |  | 6.8 | +0.2 | 17.1 | False |
| 70.0 |  | 6.8 | +0.2 | 17.1 | False |
| 80.0 |  | 6.8 | +0.2 | 17.1 | False |
| 85.6 | just before pick (grasp) | 7.6 | +0.1 | 17.1 | False |
| 85.8 | PICK | 7.7 | +0.1 | 5.0 | True |
| 85.8 | last held tick | 7.7 | +0.1 | 5.0 | True |
| 86.0 | RELEASE / DROP | 16.0 | +55.2 | 507.5 | False |
| 87.0 | release + 1 s | 15.6 | +55.0 | 507.5 | False |
| 89.0 | release + 3 s | 15.1 | +54.7 | 523.7 | False |
| 90.0 |  | 14.6 | +55.9 | 537.6 | False |
| 100.0 |  | 22.8 | -11.8 | 10.4 | False |
| 110.0 |  | 22.8 | -11.8 | 10.4 | False |
| 114.6 | END | 22.9 | -11.0 | 19.0 | False |

End error split: {"note": "reseed from the 3 sightings at [98.6, 98.8, 99.0]", "n_items": 4, "end_err_xy_mm": 22.871728770275617, "end_err_3d_mm": 25.372946598264715, "end_sd_mm": 18.954282104580162, "reproduce_mm": 0.0, "split": {"camera pose": [15.988437384880529, 9.404668642767442, 0.0013324822312199558], "steady offset (not determinable for depth sightings) + rest": [18.669334380419475, 13.467060127508173, -10.986342365583157]}, "steady_offset_draws": [8, 9]}

Events (robot-move events, first 12): 85.64 ['grasp'] sd 5.0 mm; 85.95 ['drop:slip'] sd 507.5 mm; 86.06 ['grasp'] sd 5.0 mm; 86.15 ['drop:slip'] sd 507.5 mm; 86.26 ['grasp'] sd 5.0 mm; 86.35 ['drop:slip'] sd 507.5 mm; 86.46 ['grasp'] sd 5.0 mm; 86.55 ['drop:slip'] sd 507.5 mm; 86.66 ['grasp'] sd 5.0 mm; 86.75 ['drop:slip'] sd 507.5 mm; 87.05 ['grasp'] sd 5.0 mm; 87.15 ['drop:slip'] sd 507.7 mm

Reading. Seed 1: before the pick the fused error was 26.6 to 27.8 mm (sd 23.2 mm, 1.2 sd), and it stays about 28 mm while held (the held position is hand + the offset taken at the grasp, so it carries the pre-pick error). At the drop the hand-based position is 5.0 mm off in x-y (83.7 mm too high in z, the pad's height). After the reseed: 69.6 mm, sd 8.9 mm. Seed 3: 7.7 mm at the pick, 16.0 mm at the drop, 22.9 mm at the end.

### B-e. End error split (camera pose, steady offset, rest)
Method: the final fused estimate is a precision-weighted mean of the sightings that made it (reconstructed from the log; the weights reproduce the logged precision and the estimate to 1e-6 relative). Each sighting is re-located offline with the true camera pose (camera-pose part), and for box-based sightings again with the logged steady offset taken out of the box (steady-offset part); the rest is the remainder against the true beaker position. Depth-located sightings are re-expressed with the true camera by moving the point rigidly in camera coordinates; the steady offset cannot be removed from a depth sighting offline.

| seed | end error xy (mm) | end sd (mm) | camera pose part (mm) | steady offset part (mm) | rest (mm) | z error (mm) | evidence |
|---|---|---|---|---|---|---|---|
| 1 | 69.6 | 8.9 | 4.9 | not determinable (depth) | 69.3 (offset part included) | +34.5 | reseed from 3 depth sightings at 85.0, 85.2, 85.4 s |
| 2 (never picked; pre-pick end) | 25.5 | 46.2 | 6.1 | 12.1 | 15.9 | +0.2 | 4 evidence sightings, draws 0 to 3, centre path |
| 3 | 22.9 | 19.0 | 16.0 | not determinable (depth) | 18.7 (offset part included) | -11.0 | reseed from 3 depth sightings at 98.6, 98.8, 99.0 s plus one later evidence sighting |

(The three parts of seed 2 are vector parts; they do not add as plain numbers.)

### B-f. Seed 2's pre-pick error
Seed 2 ends its run (75.55 s) at the pick that failed; no beaker was ever held. The fused estimate: 97.6 mm off when first confirmed (sd 110 mm, 43.4 s), 25.5 mm at 50 s with sd 46 mm, unchanged to the end (all looks from the same viewpoints, so no further evidence: 4 viewpoints, draws 0 to 3). Split: camera pose 6.1 mm, steady offset 12.1 mm, rest 15.9 mm. All 162 of 163 sightings took the box-centre path (the camera-box bug made every edge hidden); the sd of 46 mm is therefore about 1.8 times the error (0.55 sd). In the Dec 20 checkpoint-2 run the same seed ended 26.8 mm = 2.84 sd off with sd 9.4 mm (the fit path); here the error is the same size, but the sd is not too small. Why the seed-2 pick fails (STALL: BACK, 115 mm from its waypoint) was not analysed.

### B-g. Seed 3's low height
Seed 3's final z error is -11.0 mm (the estimate is 11 mm below the true height; true z 1.028 m on the hotplate). The z is set by the three depth sightings the reseed used (98.6, 98.8 and 99.0 s): each was 9.5 to 13.5 mm too low, with the left arm covering 324 to 351 of 1767 pixels (about 18 %) of the beaker's outline, and the depth path has no occlusion handling (the prediction only applies to the box paths). The box-based sightings after the reseed put z on the plate top (error 0.1 mm), but they do not change the fused z (they add no evidence from a used viewpoint). So the low height is consistent with the depth locator reading a nearer surface in front of the beaker, but I did not test that cause directly.

## Could not determine
- Why the squeeze falls before the fingers open at the release (hand opening order or the load transfer at landing): the events show the order, not the cause.
- Why seed 3's `drop:slip` repeats about 50 times while the beaker is held (the depth sightings in the held phase had a median error of 37 mm and only 85 % within 2.45 sd; a depth sighting more than 5 cm from the hand-predicted place triggers it; which occluder or noise causes it was not analysed).
- The steady-offset part of the end error for seeds 1 and 3 (the final estimate is made of depth sightings, from which the offset cannot be removed offline).
- Exact A2 numbers: the offline recomputation used the episode log's base pose (truth), a fixed head pose and no loose furniture.
- Where else the localizer's covariance is used outside `src/perception`.
- Why seed 2's pick stalls.
- The Opus review pass was not run (this task says none).

## Needs a decision
1. The known-occluder prediction counts `eagle_cam_body_box` (the camera housing around the camera) as an occluder; with it, 93.7 % of sightings are predicted fully hidden. Remove the box (or any shape that contains the camera) from the occluder set? (A change in `scratch_state.robot_occluders` or `source._known_shapes`; M989.)
2. After a drop, should `reseed` (a) keep the hand-based position as a prior, and (b) respect the same-viewpoint rule? Should depth sightings used for the settle check get an occlusion check (the hand was in front in seed 1 and the arm in seed 3)?
3. The release rule never ran: should the release be recognised when the squeeze falls during an opening hand (the drop test runs after the release test and fires first)? And the grasp/drop:slip alternation in seed 3.
4. Camera-pose uncertainty (5 to 16 mm) is in no sd: add the localizer's covariance, or accept?
5. The beaker's estimated z after a reseed comes from depth sightings, not from the support plane; for a beaker standing on a known surface should z be the surface?
6. Noticed in passing (main segmentation render, `src/perception/camera_frames.py` `_segmentation`): it is anti-aliased, so stray geom ids sit on the beaker's silhouette; whether the detector's pixel counts or boxes are affected was not analysed. Not changed.

Tables per seed (all of the A1 and A2 tables per seed, the coverage table and the timelines): ~/scratch/post_place_diag/tables.md. Scripts: ~/scratch/post_place_diag/analysis.py, relocate.py, recompute_pred.py, identify_occ.py, make_tables.py.
