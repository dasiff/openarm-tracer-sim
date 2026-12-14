# Item 3g: lost-state moves checked by the neck camera, and camera confirmation before confidence

Date: 2026-12-14 (UTC stamp 20261214_2103). Branch `p3g-lost-moves` from main, worktree `/home/vboxuser/projects/ot-p3g`. Not pushed, not merged. Decision rows NAV-70 to NAV-76 (PROVISIONAL throughout). Decided by David on 2026-12-14.

## What was built

- **Depth check (not the bench-legs rule).** `src/depth_check.py`, class `DepthChecker`. It renders the expected depth of the robot's own camera from the 23 fixtures of `FixtureMap.exact`, and reads the measured depth from the neck camera. While lost, the robot's creep, the 0.5 m retry drive and turns are allowed only when the lidar circle and the depth band (0.25 m up to the camera height, pans -90, 0, 90 deg, PROVISIONAL `DEPTH_CHECK_SPECS` in `src/robot_specs.py`) show the way clear. The retry corridor is checked at pan 0. Limits are recorded in NAV-76: about 40 deg behind the robot, anything above the camera (the neck cannot tilt up) and the near field below the camera's view are not seen and count as clear. The lidar still blocks bench-leg strips.
- **Camera confirmation before confidence.** `DepthChecker.confirm`. The aim is the candidate pan (-60, -30, 0, 30, 60 deg) with the most depth jumps in the map view (NAV-72). A sample is compared when the expected depth is a hit and the measured depth is finite, not the robot's own body, and not nearer than the map by more than 0.10 m (objects in front). A sample agrees within 0.05 m. Confirmation needs a share of at least 0.90 of the compared samples, and at least 300 samples. A refusal keeps the robot lost (`confirm_rejects`).
- **Rule calibration (NAV-73).** 12 poses drawn with seed 4242 from the start mask, none of the 30 study starts. Run `data/logs/p3g/calib2_20261214_1817/camera_confirm_calibration.json`. Truth share min 0.9859, median 0.9953, max 1.0 (12 of 12 pass at 0.90). Detection at 0.90 (poses caught out of 12): along +/-10 cm 12/12, across +/-10 cm 12/12, along +15 cm 12/12, across +15 cm 10/12, heading +3 deg 12/12, across +30 cm 11/12. Median shares: along +10 0.19, along -10 0.31, across +10 0.44, across -10 0.60, heading 0.48.
- **Study stand-in (NAV-74).** `experiments/depth_camera_standin.py` renders the depth with MuJoCo at the commanded neck angles and takes the own-body mask from the segmentation render. This stands in for the robot's depth frame. The neck moves are instant in the study, so the time to confidence is optimistic by the neck time (HEAD_CFG 60 deg/s).

## 30 lost starts (self-orientation only, with the camera)

Run: `experiments/self_orientation_check.py --skip-kidnap --skip-timing --skip-blocked`, same starts and seeds as the forward-creep study. Logs `data/logs/p3g/study_20261214_1830/` (v1) and `data/logs/p3g/study_20261214_v2/` (v2, identical summary; v2 added the error to truth in the camera log). CAP 3.5 GB.

| group | runs | confident | handed over | false confidence | median time to confidence | median time to handover |
|---|---|---|---|---|---|---|
| realistic | 20 | 19 | 19 | 0 | 11.3 s | 23.7 s |
| none | 5 | 5 | 5 | 0 | 7.6 s | 24.0 s |
| harsh | 5 | 4 | 4 | 0 | 19.3 s | 23.4 s |
| all | 30 | 28 | 28 | 0 | 11.35 s | 23.8 s |

- Worst error at confidence 3.07 cm (median 0.57 cm); worst error at handover 1.56 cm, worst heading 1.6 deg.
- Target was about 28 of 30 with no false confidence: met (28 of 30, 0 false). The study's own pass line is 0.95 (29 of 30), which 28 of 30 does not meet. Say this plainly: the pass line was not met.
- The two unsuccessful starts: start 14 "could not find position" after 3 tries (realistic group, no camera refusal; same failure as earlier builds). Start 25 "retry drive blocked: upper body in the corridor (item 3g)" (harsh group). In the forward-creep build start 25 was a 15.5 cm false confidence; now the camera refused it at 31.8 s (share 0.78, truth error 9.8 cm), and the corridor check then blocked the retry. Which bench-top or other band point blocks that corridor was not diagnosed (the inspection script was queued and then stopped, see below).
- Earlier builds, for comparison (forward-creep report): creep on, retry off 23 of 30 with 0 false; both on 28 of 30 with 1 false (start 25). This build: 28 of 30 with 0 false.
- The no-camera control (`--no-camera`) was started and killed before it finished. It is not reported.

### Camera refusals and their truth errors (v2)

13 refusals across 8 starts (camera_summary: 238 renders, 17 upper-body refusals). Truth error is position and heading at the refusal time:

- 10 of 13 refusals were at a truth error under 1 cm (0.16 to 0.88 cm, heading 0.16 to 0.73 deg). These are false rejections: the robot stayed lost longer than it had to. They did not cause a false confidence. Start 1 refused 4 times and still gave a correct confident result.
- 1.72 cm (start 29), 3.18 cm (start 10) and 9.82 cm (start 25) were refused.
- All 13 refusals happened while the robot was turning (`turn`, one `face`). The calibration poses were stationary. The first suspect is a timing mismatch between the rendered view and the believed pose while the base rotates. This is NOT diagnosed; it is the first open item.

## Tests (self-orientation changes only; rerun on the current tree)

- `experiments/self_orientation_test.py`: 22 of 22 checks pass, exit 0 (`data/logs/p3g/tests_so_20261214_v2.log`, run after the last code commit).
- `experiments/nav_n7_forward_gate_test.py`: 17 of 17 pass, exit 0. The fixture gained `so.depth = None` (no camera in the bypass fixture; no check changed).
- `experiments/localizer_test.py`: 10 of 10 checks pass, exit 0, 158 s, peak RSS 2.27 GB (`data/logs/p3g/t_localizer_20261214_v2.log`). It waited for memory for about 1.5 h behind another worker's 6 GB job.
- `experiments/nav_follow_localizer_test.py --only on`: 4 of 4 checks pass, exit 0. Peak RSS 3.41 GB, which is close to the 3.5 GB cap; a larger cap may be needed in a shared queue (`data/logs/p3g/t_nav_follow_loc_20261214_v2.log`).
- `experiments/four_doors_guard_test.py`: exit 0. It had failed after the docstring and camera-log commits added 10 lines above the self-orientation reads. The 21 `src/self_orientation.py` line keys were re-pinned by +9; no check changed.

## Not done and open items

- NAV-75 (for David): the camera is not wired into the live pipeline. `src/localizer_runtime.py` builds the procedure without a camera, so the live runs keep the build's rules. Wiring needs a decision on the neck during the procedure.
- NAV-76 (for David): count the unseen space as blocked (stricter) or accept the limit. Accepted for now.
- `allow_checked_moves_while_lost` defaults to True in the build (with a camera). Confirm.
- Cause of the refusals at near-true poses while turning (13 refusals, 10 under 1 cm). Not diagnosed.
- Start 25 corridor block (which band point). The diagnostic `inspect25.py` was queued and killed (my own process, exit 137) to let the required tests run. Not diagnosed.
- Neck time is not modelled; the stand-in is MuJoCo, not the robot's depth frame (NAV-74).
- The no-camera control run was not completed.
- Pipeline runs do not supply a camera yet (NAV-75): the live behaviour is the build's, not 3g's.

## Commits

On `p3g-lost-moves` (local only): WIP c3e47dd (depth check, confirm, upper checks), 033c4da (occlusion-tolerant rule), f162087 (guard labels), d8582d9 (docstring), cb21357 (rows NAV-70 to NAV-76), c066e26 (study error at confidence), 50584d7 (N7 fixture), 8ac070e (camera log), 72ee690 (design plan bullet), plus the progress and report commits at the end of this task. The four-doors line re-pin and the README paragraph are in the final commit.

Data (git-ignored): `data/logs/p3g/` (calibration, study v1 and v2, test logs, driver logs). Scripts: `experiments/camera_confirm_calibration.py`, `experiments/depth_camera_standin.py`, `experiments/self_orientation_check.py` (`--no-camera`).
