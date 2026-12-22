# Housekeeping Part 4: old data (2026-12-22, 12:02)

Written for: David, as the record of what was saved, what is ready to delete, and what was kept.

## Summary

- **Saved, not yet deleted:** the non-git files from the three scratch folders. Nothing has been deleted.
- **Not deleted, because the deny rule blocks recursive deletion:** the three scratch folders and the robot-danger-lab `.venv`. Your Claude settings deny `rm -rf` (and `rm -rf:*`), and I did not get around that with another command. The commands are at the end, for you to run.
- **Reported, nothing deleted:** the eight `oc_*` folders. Their sizes and references are below.
- **Keep, unchanged:** `bias_diag`, `data/logs/stance_failures`, and the robot-danger-lab wheel and license.

## Scratch folders

| Folder | Size | Saved to `~/saved_from_worktrees/scratch/` | Not saved (goes with the folder) |
|---|---|---|---|
| `~/scratch/4d5f` | 1.2 GB | 800 files, 30.5 MB: summaries, notes, scripts, small results | 34 raw tick CSVs and similar, 239 MB, that exist nowhere else (for example `diag/abl/run/liftoff_ticks.csv`, `gf_pad/on/ticks.csv`); 6 large files identical to git |
| `~/scratch/p2b` | 323 MB | 74 files, 3.2 MB | 3 large files, all identical to git; nothing unique |
| `~/scratch/p5a_pre` | 323 MB | 66 files, 3.2 MB | 3 large files, all identical to git; 102 symlinks left alone (no content) |

How the saved set was chosen: a file was saved if its type is a report or summary (md, txt, json, csv, png, svg, pdf, html, log, py, sh, yaml) and it is under 3 MB. Any file identical to a tracked file on main was skipped, because git already has it. Files under `deps/`, `.venv` or `__pycache__` were skipped. The earlier saves (11 files from `4d5f`, 8 scripts from `p2b`) are included.

`bias_diag` was not touched.

## `oc_*` folders (in `~/projects`; not git repositories; all dated 2026-11-09)

Each is a copy of the repository (CLAUDE.md, LICENSE, README and the rest) made for the overnight measurements of 2026-11-09. None is a git checkout, so the copies carry no history of their own. Nothing in the repo code uses them. Only reports and the handoff name them.

| Folder | Size | Named in |
|---|---|---|
| `oc_base` | 415 MB | handoff_20261109; failed_runs_study_20261109; overnight_measurements_20261109; pedestal_and_home_trace_20261109 |
| `oc_a2` | 414 MB | handoff_20261109; failed_runs_study_20261109; stance_search_in_use_20261110; pedestal_and_home_trace_20261109; overnight_measurements_20261109; housekeeping_survey_20261221 (the Task A survey) |
| `oc_a3` | 414 MB | handoff_20261109; stance_search_in_use_20261110; failed_runs_study_20261109; overnight_measurements_20261109; pedestal_and_home_trace_20261109; middle_vs_tolerant_20261109 |
| `oc_breseed` | 393 MB | handoff_20261109; overnight_measurements_20261109 |
| `oc_d1` | 393 MB | pedestal_and_home_trace_20261109; overnight_measurements_20261109; handoff_20261109 |
| `oc_d2` | 393 MB | overnight_measurements_20261109; pedestal_and_home_trace_20261109; handoff_20261109 |
| `oc_elbow` | 111 MB | under_bench_monitored_run_20261109; under_bench_boundary_20261109; under_bench_ik_sweep_20261109 |
| `oc_scripts` | 332 KB | handoff_20261109; stance_search_in_use_20261110; under_bench_monitored_run_20261109; row17_replay_diff_20261109; failed_runs_study_20261109; overnight_measurements_20261109; under_bench_boundary_20261109; under_bench_ik_sweep_20261109; elbow_bench_clearance_20261109; pedestal_and_home_trace_20261109; housekeeping_survey_20261221 |

Also named in `docs/progress.md` line 1214 (the 2026-11-09 overnight-measurement result) and in the handoff, which says the copies are outside the repo. The reports say what each copy measured; I have not read them to say what each variant changed, so the table gives names and references only.

Total: about 2.5 GB across the eight folders. Deleting them is not a code change, but the reports that cite them would then point at missing folders. Those reports should say so if the folders go.

## robot-danger-lab `.venv`

Location: `~/licenses/robot-danger-lab/.venv` (84 MB). The same folder holds `geo_kin-0.1.0-cp310-abi3-manylinux_2_35_x86_64.whl`, `geo_kin_license.toml`, `INSTALL.md`, `BUILD.json`, `SHA256SUMS` and `verify_install.py`. Only `.venv` goes. The wheel and license stay.

## Free disk

24 GB free now (34 GB used). Deleting the scratch folders and the `.venv` frees about 1.8 GB (1.2 GB + 323 MB + 323 MB + 84 MB, from the sizes above).

## Commands for David (not run by Claude; the deny rule blocks recursive delete)

```
rm -r ~/scratch/4d5f ~/scratch/p2b ~/scratch/p5a_pre
rm -r ~/licenses/robot-danger-lab/.venv
```

Note: `~/scratch/4d5f` is listed under `additionalDirectories` in `~/.claude/settings.json`. Deleting it leaves that entry pointing at nothing. Edit the settings if you want it removed too.

## Not done

- Deletion of the scratch folders and the `.venv` (deny rule; commands above).
- `oc_*` folders: kept, as the brief says; decision below.

## Decisions needed

1. Delete the 34 large unique files in `4d5f` with the folder (239 MB of raw tick CSVs). They are data, not reports, so they are not saved.
2. The `oc_*` folders (2.5 GB): keep or delete. If deleted, the reports above cite folders that no longer exist.

## Update 12:04: deletions done

David ran the deletions in a terminal (the deny rule blocks Claude from recursive delete). Verified afterwards: gone are ~/scratch/4d5f, ~/scratch/p2b, ~/scratch/p5a_pre, ~/licenses/robot-danger-lab/.venv, and the eight oc_* folders in ~/projects. Kept: the robot-danger-lab wheel, license, INSTALL.md, BUILD.json, SHA256SUMS and verify_install.py; ~/scratch/bias_diag; ~/saved_from_worktrees/scratch (39 MB). Free disk: 28 GB free, 30 GB used (was 24 GB before the deletions).

The reports above that cite the oc_* folders now point at folders that no longer exist. Their text is left as it was.
