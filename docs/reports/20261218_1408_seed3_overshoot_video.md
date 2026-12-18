# Seed 3 run with the 1 mm push overshoot: recording, replay check and video

Written for: David (you asked for a video of the seed 3 run, like the earlier one).

## Result

- Run: `experiments/pipeline_pick_place_run.py --seed 3 --perception` with `push_overshoot_m` = 0.001 (M865, PROVISIONAL).
- Outcome: **SUCCESS**, place offset 7.27 mm (same as the earlier overshoot run; the run without overshoot was TIMEOUT).
- Run log: `data/logs/sweep_stall_diag_20261217/s3_recorded_20261218_124739.log` (exit 0). The EGL teardown traceback at the end is the known harmless one.
- Output folder: `data/pick_end_20261215/s3_overshoot_rec_20261218_124739`.

## Recording and replay check

- Recording: `data/recordings/s3_overshoot_20261218_124739`. `meta.json` says `complete: true`, 16541 ticks (110.3 s sim), `stopped_by: success`.
- Replay verify (`experiments/replay_run.py ... --video none`): **VERIFIED**, 16541 ticks, every checked state within the localizer tolerance (NAV-30). Log: `data/logs/sweep_stall_diag_20261217/s3_replay_verify_*.log`.

## Video

- `data/videos/seed3_overshoot.mp4`: 1920x1080, 30 fps, 3308 frames, 110 s of sim time (76 MB). Viewer layout: status panel, follow camera and three camera tiles (eagle, left wrist, right wrist).
- Render: `experiments/replay_run.py ... --video viewer --name seed3_overshoot --out data/videos`, CAP_GB=4, admitted at once, exit 0, 63 min wall time. Report: `data/videos/seed3_overshoot_report.json`. Log: `data/logs/sweep_stall_diag_20261217/s3_video_viewer_20261218_130333.log`.
- Still at the end of the placement (`PLAN DONE`, tick 16241): `data/videos/seed3_overshoot_planDONE_from_video.png`. The beaker is on the hotplate.

## Problem found: no handoff still

The viewer mode writes a `_handoff.png` only when it finds a handoff label. It looks for `handoff_label` in the recording meta, and the default is `"DONE"` (`src/episode_runner.py:292`). The MPVI pipeline ends with the label `"PLAN DONE"`, so the replay found no handoff: `handoff_tick` is null and no `seed3_overshoot_handoff.png` was written. The still above was taken from the MP4 instead. The video itself is complete.

Fix options (not done; this touches `src/`, so it needs your call):
1. Set `handoff_label` to `"PLAN DONE"` in the MPVI task recipe, so new recordings get the still. Older recordings would still need the still taken from the video.
2. Leave it. The MP4 is complete and the still can always be taken from the video.

## Not done

- Seeds 1 and 2 with the 1 mm overshoot (killed earlier; compare with M864: seed 1 1.65 mm, seed 2 5.75 mm).
- Baseline check (`experiments/baselines/`, `data/cc_baseline/`).
- Golden fixtures of `safety_filter_sequential_push_test` (need your decision).
- The 3 remaining HOLD ticks at 81.320 s in the overshoot run.
