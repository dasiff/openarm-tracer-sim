# Item 1f: camera pose logged per detection frame (logging only)

Dec 14 run, worker in branch p1f-camera-log (worktree ot-p1f, from main). Decision: David, Dec 14 (DECIDED). Decision row M670.

## What changed

perception_log.csv (written only with `--perception`) gets 13 columns at the END of each row; the 15 earlier columns keep their places and names.

| column | what | truth? |
|---|---|---|
| camera_capture_t_s | sim time of the latest detection frame (s) | - |
| camera_x_m, camera_y_m, camera_z_m | camera position, world frame (m), as the robot believes it | believed |
| camera_fwd_x, camera_fwd_y, camera_fwd_z | forward direction (camera -z axis), world frame, unit vector | believed |
| oracle_camera_x_m ... oracle_camera_fwd_z | the same six values for the TRUE camera pose of that frame | ORACLE (chart only) |

Blank before the first detection frame, and blank in every row when no perception source is registered.

Rows are still written at the log's rate (rate_hz); the camera columns hold the latest detection frame and camera_capture_t_s says which frame,
so a row can show a frame one tick older than itself. Rows were not changed to one-per-frame, to keep the existing row set.

Files:
- src/oracle.py: camera_pose(model, data, camera) (ORACLE: cam_xpos and cam_xmat).
- src/perception/camera_frames.py: CameraFrame gets oracle_cam_pos and oracle_cam_R (default None). capture() renders from one scratch copy
  (head.posed_data) that is also used for the oracle pose. The render itself is the same call as before.
- src/perception/source.py: PerceptionSource.last_capture holds the latest frame's camera (_capture_record).
- src/perception/log.py: COLUMNS = BEAKER_COLUMNS + CAMERA_COLUMNS; _camera_cells() per row.
- experiments/perception_camera_log_test.py (new, pure): header, blank before first frame, believed and oracle values, unit forward vectors,
  capture time not after the row, detection rate, blank with no source. Added to experiments/run_tests.sh.
- docs: design plan 18.10 (column table; header lists M670), README perception section, docs/mpvi_decisions.md row M670, docs/progress.md.

## Checks run

| check | result |
|---|---|
| experiments/perception_*_test.py (six old tests, before and after the change) | all exit 0 |
| experiments/perception_camera_log_test.py | PASS (28 columns; 5 of 6 rows filled in the stub run; forward norm 1 to 1e-9) |
| Scene check of CameraFrames.capture with the real task model (believed vs oracle pose at the start pose) | queued, not run to a result (see Scene check) |

## Scene check

NOT RUN TO A RESULT. The check script (scratch, not committed: it loads the task scene with load_task, takes the true base pose from qpos, and
prints the believed pose, the oracle pose, their difference and the forward-vector norms) was queued through run_capped.sh with CAP_GB=4 at 15:16 UTC
(log data/logs/p1f_camera_check_20261214_1516.log). It was still waiting for MemAvailable at 15:40 UTC because other workers held the VM's memory budget.
It is left queued; the log will say OK or a traceback when it runs. Until then the oracle path (camera_pose on the posed scratch copy) is verified
only by reading the code and by the pure test, which uses stub poses.

## Not done

- No --perception episode was run (a full pipeline episode needs the 6 GB slot and is not needed for a logging-only change; the manager's byte check
  covers the no-flag output). The byte-identity claim for runs without --perception is the manager's to make with byte_check.sh; not claimed here.
- Not pushed: logging only; David reviews the branch.

## Needs a decision

- Whether the log should write one row per detection frame (instead of one per log tick, with the latest frame's pose). Options: (a) keep as built, with
  camera_capture_t_s to align; (b) one row per frame, which changes the row count of perception_log.csv for --perception runs.
