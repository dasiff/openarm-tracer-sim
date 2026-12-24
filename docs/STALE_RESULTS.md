# Saved results marked STALE (hotplate became a free-jointed object, David, Dec 24 2026)

Since the hotplate build (commits 0ff70690 to 2372f3a2 on main) the hotplate is a free body (joint `task_hotplate_free`, mass 2.0 kg PROVISIONAL, held by friction only). The scene has one more
free joint, so `nq` went from 105 to 112 and `nv` from 93 to 99, and the beaker's qpos address went from 98 to 105. David's decision: these results are MARKED STALE here. Nothing was
regenerated, moved or deleted. A stale result stays on disk exactly as it was; do not compare a new run with it as if it were the same scene until it is regenerated (David decides which are regenerated, and who runs them).

The list is section C of `docs/reports/20261224_1632_hotplate_freejoint_impact.md`, with the paths found on disk. Decisions-log row: M1038.

| Saved result | Where | Why it is stale |
|---|---|---|
| Manual bench reference, Dec 10 (88c1281) | `experiments/baselines/manual_reference_20261210_88c1281.csv` (+ README, environment files) | One more body and extra bench contacts: the last decimals would likely change (not tested). |
| Manual bench reference, Dec 24 (828ed3b) | `experiments/baselines/manual_reference_20261224_828ed3b.csv` | Same. |
| Manual headless-cameras baseline | `data/cc_baseline/manual_headless_cams.csv` | Same. |
| Recordings and their replays | `data/recordings/*` (replay through `src/replay.py`) | `nq` (105 to 112) and the model hash changed: an old recording no longer fits the model. |
| Stance, reach, localization and home-clearance maps | under `data/` (`data/reach_map`, `data/localization_map`, `data/bench_region_cache` and the stance reports `data/stance_select*_report*.json`, `data/bench_stance_last.json`) | Built with the hotplate as static furniture at the configured place. |
| Layout runs | outputs of `experiments/layouts30_*.py`, `experiments/beaker_hotplate_layout_search.py`, `experiments/place_tracking_main.py` (for example `~/runs/layouts30*`) | They moved the hotplate by `body_pos`; now they write `qpos` (changed in Step 2), so old outputs came from the fixed hotplate. |
| Dec 15 pick-end run and the other baselines in `docs/progress.md` | `data/pick_end_20261215/*`, the baselines named in `docs/progress.md` | Made with the fixed hotplate. |

The file `claude/dec20-decisions.md`, where David asked for the same marks, does not exist in this repository or on this machine; the marks are here and in the decisions log (M1038).

## Added 2026-12-24 (David): saved runs made with the camera stand-in before commit 0a4eb521 (anti-aliasing off, row M1041)

Reason for every entry below: until commit 0a4eb521 the stand-in's segmentation render was drawn with edge smoothing on. Its boxes differ from today's by up to 1 px on an edge (25 px in one observed case, a hotplate top edge in one of eight extra head views) and its pixel counts by up to about 100 (every box gained pixels; beaker 447 to 467, hotplate 2274 to 2347 in the forty-frame check). The detector's miss chance, box scale and the located positions depend on them, so a saved sighting or detection from before 0a4eb521 will not repeat. Nothing was deleted, moved or regenerated; decisions-log row M1042; measurements in `docs/reports/*_standin_antialiasing_off.md`.

### Pick-end runs: `data/pick_end_20261215/` (32 folders; each holds `perception_log.csv` and `perception_kinds_log.csv`, last written on the date shown; all older than 0a4eb521)

| Folder | Stand-in files in it | Written |
|---|---|---|
| `data/pick_end_20261215/s1` | perception_log.csv, perception_kinds_log.csv | 2026-12-15 |
| `data/pick_end_20261215/s1_overshoot1mm` | perception_log.csv, perception_kinds_log.csv | 2026-12-18 |
| `data/pick_end_20261215/s1_overshoot1mm_20261220_012105` | perception_log.csv, perception_kinds_log.csv | 2026-12-20 |
| `data/pick_end_20261215/s1_truthbase` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s1_wrist` | perception_log.csv, perception_kinds_log.csv | 2026-12-17 |
| `data/pick_end_20261215/s1b` | perception_log.csv, perception_kinds_log.csv | 2026-12-15 |
| `data/pick_end_20261215/s1c` | perception_log.csv, perception_kinds_log.csv | 2026-12-15 |
| `data/pick_end_20261215/s2` | perception_log.csv, perception_kinds_log.csv | 2026-12-15 |
| `data/pick_end_20261215/s2_overshoot1mm_20261220_012105` | perception_log.csv, perception_kinds_log.csv | 2026-12-20 |
| `data/pick_end_20261215/s2_truthbase` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s2_wrist` | perception_log.csv, perception_kinds_log.csv | 2026-12-17 |
| `data/pick_end_20261215/s3` | perception_log.csv, perception_kinds_log.csv | 2026-12-15 |
| `data/pick_end_20261215/s3_bridge` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_capture` | perception_log.csv, perception_kinds_log.csv | 2026-12-17 |
| `data/pick_end_20261215/s3_chain` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_ctrl` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_debug` | perception_log.csv, perception_kinds_log.csv | 2026-12-15 |
| `data/pick_end_20261215/s3_ff` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_frames` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_ikerr` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_ikpad` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_overshoot1mm` | perception_log.csv, perception_kinds_log.csv | 2026-12-18 |
| `data/pick_end_20261215/s3_overshoot_rec_20261218_124739` | perception_log.csv, perception_kinds_log.csv | 2026-12-18 |
| `data/pick_end_20261215/s3_qcmd` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_repick` | perception_log.csv, perception_kinds_log.csv | 2026-12-15 |
| `data/pick_end_20261215/s3_replay` | perception_log.csv, perception_kinds_log.csv | 2026-12-17 |
| `data/pick_end_20261215/s3_sagio` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_sagtrim` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_sweeplog` | perception_log.csv, perception_kinds_log.csv | 2026-12-17 |
| `data/pick_end_20261215/s3_trace` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_truthbase` | perception_log.csv, perception_kinds_log.csv | 2026-12-16 |
| `data/pick_end_20261215/s3_wrist` | perception_log.csv, perception_kinds_log.csv | 2026-12-17 |

### Other saved stand-in output

| Path | What | Written |
|---|---|---|
| `data/perception_bias_diagnosis/` (`draws.csv`, `sensitivity.csv`, `summary.json`, `views.csv`) and `data/logs/perception_bias_diagnosis_20261213_0320.log`, `data/logs/perception_bias_diagnosis_20261213_0320b.log` | boxes and detections of the stand-in on real renders (`experiments/perception_bias_diagnosis.py`) | 2026-12-13 |

### Layout runs: checked, nothing to mark

The layout runs (`~/runs/layouts30`, `layouts30_camhead`, `layouts30_diag`, `layouts30_neck`, `layouts30_p3h`, `layouts30_shabbat`, `layouts30_neck_*`, `data/e2e_*`, `data/demo_record`, `data/camera_head`, `data/cc_baseline`) hold no stand-in output: no file named perception, sighting or detection, no perception column in any `episode_log.csv` (checked on all 42 episode logs of the six `layouts30*` folders), and `experiments/layouts30_episode.py` does not switch the perception setting on (the default is the simulator-truth source). They are therefore NOT marked by this addition. If David wants them marked anyway (for example because a later run turned the setting on), say so; it would be a one-line change.

Not marked either: the test logs under `data/logs/` (they print checks, not saved detections), and the manual bench references (the bench scenario does not run the stand-in).
