# Housekeeping Parts 2 and 3: removals (2026-12-22, 11:51)

Written for: David, as the record of what was removed and what was kept.

## Summary

- **Part 1 (backup to GitHub):** 29 branches are on origin and match local (checked with `git ls-remote`). `cheating-audit-build` was not pushed. Its push was denied by the permission hook, and it was not retried. It still has 11 commits that origin lacks.
- **Part 2 (removals):** 11 branches deleted, all contained in origin's `overnight-2-vfp-fix` (`audit-final` is in main). 10 worktrees removed. `~/synonym_test` removed (it was empty). Kernel purge not done: the sudo check was denied, so the commands are listed below for David.
- **Part 3 (unfinished branches):** p3h experiment files and the cheating-audit report are on main (`0c97a2d8`, `abe6784a`). `navigation-localizer` branch and worktree removed. 12 worktree folders removed; their branches are kept. `cheating-audit-build` is kept (see above).
- **Saved before removal:** `~/saved_from_worktrees/` (237 MB). Every untracked report-type file under 3 MB from the 12 Part 3 worktrees, plus the two untracked PNGs and the untracked forearm-clearance and start-state reports. Raw run data over 3 MB (`.npz`, tick CSVs, one mp4) was not saved; it went with its worktree.
- **Protected, untouched:** `postplace-fix`, `diag-post-place`, `overnight-2-vfp-fix`, `synonym-test` and their worktrees (`ot-diag-pp`, `ot-diag-pp-h`, `ot-pp-fix`, `ot-pp-fix-h`, `ot-vfp-fix`).
- **Main intact after removals:** `deps/AgileX_Tracer` still has 654 entries and `assets/private` still has 4, both before and after each removal.

## Branches

| Branch | Action | Reason |
|---|---|---|
| overnight-2, overnight-2-step2, overnight-2-step3, overnight-2-fix2c | deleted | contained in origin `overnight-2-vfp-fix` |
| step1-a-ghost-calibration, step1-b-known-kinds, step1-d-depth-locator, step1-e-gaplog-stancesource | deleted | contained in origin `overnight-2-vfp-fix` |
| overnight-locator-fix, design-stance-area-survey | deleted | contained in origin `overnight-2-vfp-fix` |
| audit-final | deleted | contained in main and origin |
| navigation-localizer | deleted | plan report fully in main; progress line saved (see below) |
| cheating-audit-build | **kept** | 11 commits not on origin (push denied); not in main |
| 12 Part 3 branches (p-demo-video, p3e-distance-measure, p3e-build, p3b-pickmiss, p3h-logging, p4a2-braking, p-filter-shapes, p2c2-kinds-world, p3g2-study, p3g3-neck-drive, p3g4-lost-sweep, p5b-reach-quickscore) | kept | brief: keep branches, remove folders |

## Worktrees removed

Part 2: `ot-night-1`, `ot-night-1a`, `ot-night-1b`, `ot-night-1d`, `ot-night-1e`, `ot-night-2`, `ot-night-2b`, `ot-night-2c`, `ot-night-3`, `openarm-tracer-sim-design-stance-area`.

Part 3: `ot-demo`, `ot-p3e`, `ot-p3e2`, `ot-p3b`, `ot-p3h`, `ot-p4a2`, `ot-pfs`, `ot-p2c2`, `ot-p3g2a`, `ot-p3g3`, `ot-p3g4`, `ot-p5b`; and `openarm-tracer-sim-navigation`.

Removal used `git worktree remove --force`. Plain removal refused where a worktree had untracked files, and `--force` was needed for the untracked `assets` symlinks and the submodule copies. Before forcing, each worktree's untracked report-type files were saved (see Summary). The `assets` and `deps` entries were symlinks or submodule copies; main's copies were checked after each removal and were unchanged. Three worktrees (`ot-night-1a`, `ot-night-2c`, `ot-night-3`) had git errors from the submodule symlink; the 2c and 3 submodule copies were compared with main first (654 entries each, same types and sizes).

## navigation-localizer: what was in the branch and not in main

Commits (kept only in git's object store until garbage collection):

- `792937cc` plan report (already in main in full: all 102 lines are in main's copy)
- `d1626881` progress line (saved: `~/saved_from_worktrees/navigation-localizer/progress_lines_not_on_main.diff`)
- `4d6478f4` WIP progress marker "stopped for the night" (not literally empty; progress-note only)

Saved list: `~/saved_from_worktrees/navigation-localizer/branch_commits_not_on_main.txt`.

## cheating-audit-build

Its earlier summary was wrong: only its report was copied to main. The branch still has 11 commits that origin lacks (tip `d4a65297`; origin has `81340764`). A content scan of those 11 commits was clean (no key-like strings, license or wheel names, no blob over 300 KB). The push was denied, so the branch is kept. Once it is pushed, the local branch can be deleted.

## Kernels (Part 2): not done

The sudo check was denied, so no kernel changes were made. Installed kernels: `7.0.0-30-generic` through `7.0.0-48-generic` (running `7.0.0-44-generic`). Keep 44 and 48. Commands for David (check the package names with `dpkg -l | grep 7.0.0-30` first; do not reboot):

```
sudo apt purge linux-headers-7.0.0-30-generic linux-headers-7.0.0-34-generic linux-headers-7.0.0-38-generic linux-headers-7.0.0-42-generic linux-headers-7.0.0-43-generic
sudo rm -r /lib/modules/7.0.0-30-generic /lib/modules/7.0.0-34-generic /lib/modules/7.0.0-38-generic /lib/modules/7.0.0-42-generic /lib/modules/7.0.0-43-generic
```

## Free disk

19 GB free before the removals, 24 GB after (34 GB used). The 5 GB gain includes the worktree data removed.

## Not done

- Kernel purge (sudo denied).
- Push of `cheating-audit-build` (denied); deleting its local branch depends on that.
- Part 4 (scratch folders `4d5f`, `p5a_pre`, `p2b`; `oc_*` folders; robot-danger-lab `.venv`): not requested in this turn, not touched.
- M435 duplicate rows in `docs/mpvi_decisions.md`: the two lines differ, so neither was removed.
