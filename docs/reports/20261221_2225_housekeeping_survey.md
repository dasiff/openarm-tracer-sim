# Housekeeping survey, 2026-12-21 (read-only)

Nothing was changed except this file. Main is clean and equal to origin/main (f57d5762). Protected and not touched: postplace-fix, diag-post-place, overnight-2-vfp-fix, worktrees ot-diag-pp*, ot-vfp-fix (ot-pp-fix* are postplace-fix's and also untouched).
Free disk now: 19 GB of 61 GB (68% used).

Key fact: "in vfp" below = the commit is an ancestor of overnight-2-vfp-fix (493da24a). "patch-equivalent in main" was checked with `git cherry`: for every branch below it is 0, so none was cherry-picked or squashed into main.

Names: the names you gave for the ot-* items are worktree folders. Real branch names are in the table.

## 1. Branches

| Item (folder) | Real branch (tip) | Dir size | Commits not in main | In vfp? | Refers to it | Recommendation |
|---|---|---|---|---|---|---|
| navigation | navigation-localizer (792937cc) | 702M | 3 (Dec 11; nav no-peeking plan report, WIP stop) | no | docs/mpvi_decisions.md names the path; origin/navigation-localizer exists; memory says the new manual reference comes from this branch at merge | NEEDS DAVID: is the navigation-localizer merge still planned? Keep until the manual reference regen is done. |
| ot-demo | p-demo-video (6cb2c87e) | 911M | 7, all WIP (Dec 15, demo render, ghost fix) | no | nothing found | NEEDS DAVID: is the demo video finished or abandoned? (largest worktree; a clean tree) |
| ot-p3e | p3e-distance-measure (638b5a6c) | 325M | 6 (Dec 14; bench_distance_measure.py and report) | no | ~/runs/dec14_queue/logs/prio_ot-p3e.log only | KEEP until the result is saved (see below), then NEEDS DAVID |
| ot-p3e2 | p3e-build (5599783a) | 323M | 2 (planned 19.4 mm / alarm 17.1 mm PROVISIONAL) | no | none | NEEDS DAVID: are the PROVISIONAL creep-in distances accepted? |
| ot-p3b | p3b-pickmiss (1c27b138) | 514M | 15 (read-only pick-miss analysis) | no | prio log only | NEEDS DAVID: is the analysis superseded by the later pick work? |
| ot-p3h | p3h-logging (31be2ae3) | 573M | 2 (layout episode wrapper, log summary) | no | none (a branch "p3h-report" was merged to main as 9bc39b07) | NEEDS DAVID: is the wrapper still wanted? Its report already reached main. |
| ot-p4a2 | p4a2-braking (9662ed0c) | 550M | 6 (braking split test: accel 1.08/jerk 2.0 stalls; 0.5/46.4 succeeds) | no | prio log only | NEEDS DAVID: were the braking constants decided? Commit 75a502ca says seed 1 FAILS with 1.08/46.4. |
| ot-pfs | p-filter-shapes (b6078b4c) | 334M | 5 (M800/M801 filter arm shapes; 14 of 17 filter tests pass, 3 fail) | no | prio log only | NEEDS DAVID: are rows M800/M801 wanted on main? 3 filter tests fail on the branch. |
| ot-p2c2 | p2c2-kinds-world (c1dce859) | 324M | 13 (detector kinds in the world; sim tests pending) | no | prio log only | NEEDS DAVID: finish and merge, or drop? |
| ot-p3g2a | p3g2-study (e2bc86e0) | 324M | 20 (3g follow-up report, NAV-76) | no | prio log only | NEEDS DAVID: is the 3g study closed? |
| ot-p3g3 | p3g3-neck-drive (18e352b7) | 340M | 15 (neck path inside the table, NAV-111, route test 21/21) | no | prio log only | NEEDS DAVID: merge the neck-path code? It is finished with passing tests. |
| ot-p3g4 | p3g4-lost-sweep (e6f6a8dc) | 324M | 11 (NAV-115..119; four_doors_guard_test fails on static pins) | no | prio log only | NEEDS DAVID: re-pin the guard and merge, or drop? |
| ot-p5b | p5b-reach-quickscore (dc0a9e28) | 383M | 5 (M840-M846; "5b margin not built, decision needed") | no | prio log only | NEEDS DAVID: the 5b margin decision. |
| synonym-test | synonym-test (15839f83) | n/a (no worktree) | 4 (Dec 21) | no | src/task_config.py lines 565-566 and 641-642 cite tests/synonym/ files that exist only on this branch | KEEP |
| overnight-2 | overnight-2 (55ec08f1), worktree ot-night-2 | 361M | 0 beyond vfp | yes, tip is an ancestor | none | REMOVE branch and worktree, after the untracked report below is saved |
| overnight-2-step2 | overnight-2-step2 (07116e36), ot-night-2b | 350M | 0 beyond vfp | yes | none | REMOVE |
| overnight-2-step3 | overnight-2-step3 (1a1179ed), ot-night-3 | 189M | 0 beyond vfp | yes | none | REMOVE |
| overnight-2-fix2c | overnight-2-fix2c (2b62b9a2), ot-night-2c | 335M | 0 beyond vfp | yes | none | REMOVE |

Notes on this table:
- The Dec 14 queue left items p2c2 to p5b unmerged. Their work is only on these branches. Deleting a worktree keeps the branch and its commits; deleting a branch loses them. "assets/private" in each worktree is a symlink to the main checkout's folder, so removing a worktree does not remove it.
- ot-p3e bench-distance result: it exists but is not in git. `~/projects/ot-p3e/data/logs/bench_distance/summary.json` (layouts 09 and 14; run log run_20261214_161712.log finished 18:20 on Dec 14). Layout 09: creep end true distance 17.4 mm, jump median -0.11 mm, p95 1.25 mm, overshoot 0.0. The branch report still says "results to follow". Removing the ot-p3e worktree would delete this folder (3.4 MB, git-ignored). Copy it out first.
- Other branches seen: audit-final is in main (REMOVE candidate, 0 ahead). cheating-audit-build is 1 commit ahead of main, local and origin. There is no worktree called cheating-audit and no such folder under ~/projects (only Claude cache folders from an old session: ~/.claude/projects/-home-vboxuser-projects-cheating-audit, ~/.cache/claude-cli-nodejs/..., /tmp/claude-1000/...).

## 2. Worktrees (29 in `git worktree list`)

| Worktree | Branch | Size | Untracked files | Branch merged into main? | In vfp? | Recommendation |
|---|---|---|---|---|---|---|
| openarm-tracer-sim (main) | main | 13G | none | n/a | | KEEP |
| openarm-tracer-sim-design-stance-area | design-stance-area-survey | 66M | docs/reports/20261220_0305_overnight_start_state.md (3 KB; same file is committed on vfp) | no (4 ahead) | yes | REMOVE (file is on vfp; the 4 commits are on vfp) |
| openarm-tracer-sim-navigation | navigation-localizer | 702M | assets/ (4 KB), two guess_clouds_failed_starts PNGs in docs/reports | no | no | NEEDS DAVID (see branches) |
| ot-demo | p-demo-video | 911M | none | no | no | NEEDS DAVID |
| ot-night-1 | overnight-locator-fix | 342M | docs/reports/20261220_1248_pick_forearm_clearance.md (16 KB, on neither main nor vfp) | no (20 ahead) | yes | NEEDS DAVID: keep the pick-forearm report? Copy it, then REMOVE |
| ot-night-1a | step1-a-ghost-calibration | 89M | none | no | yes | REMOVE |
| ot-night-1b | step1-b-known-kinds | 324M | none | no | yes | REMOVE |
| ot-night-1d | step1-d-depth-locator | 67M | none | no | yes | REMOVE |
| ot-night-1e | step1-e-gaplog-stancesource | 68M | none | no | yes | REMOVE |
| ot-night-2 | overnight-2 | 361M | same pick_forearm_clearance.md (identical size) | no | yes | NEEDS DAVID (same file as ot-night-1; save one copy) |
| ot-night-2b | overnight-2-step2 | 350M | none | no | yes | REMOVE |
| ot-night-2c | overnight-2-fix2c | 335M | none | no | yes | REMOVE |
| ot-night-3 | overnight-2-step3 | 189M | none | no | yes | REMOVE |
| ot-p2c2, ot-p3b, ot-p3e, ot-p3e2, ot-p3g2a, ot-p3g3, ot-p3g4, ot-p4a2, ot-p5b, ot-pfs | see section 1 | 323-550M each | only the assets/private symlink | no | no | NEEDS DAVID (section 1); the worktree folder can go once the branch is kept |
| ot-p3h | p3h-logging | 573M | none | no | no | NEEDS DAVID |
| ot-diag-pp, ot-diag-pp-h, ot-pp-fix, ot-pp-fix-h, ot-vfp-fix | diag-post-place(-h), postplace-fix(-h), overnight-2-vfp-fix | 206M, 68M, 271M, 68M, 85M | not looked at | | | KEEP (protected) |

None of the 12 older worktrees that were merged into main is left; `~/cleanup_worktrees.sh` (dry run by default) already handles merged ones and skips `*ot-night*` and `*design-stance-area*`, so it will not remove any of the REMOVE rows above. Those need explicit `git worktree remove`.

## 3. Disk

| Item | What it is | Size | Referenced by | Recommendation |
|---|---|---|---|---|
| Kernel 7.0.0-44 | running kernel (`uname -r`) | image/modules ~179M in /lib/modules + headers 172M | it is running | KEEP until after reboot |
| Kernel 7.0.0-48 | installed, not yet booted; /var/run/reboot-required (dated Dec 10) lists linux-image-7.0.0-48-generic, linux-base, dbus, libc6 | 179M + headers 172M | | KEEP; reboot needed to use it |
| linux-headers-7.0.0-30 (+ -generic) | still-installed old headers package | 140M + 32M in /usr/src | nothing found | REMOVE (apt purge; no reboot needed) |
| /lib/modules/7.0.0-{30,34,38,42,43}-generic | leftover module folders of removed kernels | 7.4M each (about 37M) | nothing | REMOVE |
| /usr/src/vboxguest-7.2.20 | VirtualBox guest module source (dkms) | 0 shown (symlink or empty) | the VM | KEEP |
| After reboot into 48 | kernel 44 image, modules, headers | ~350M | | REMOVE then (last) |
| Snaps | `snap changes` 25-39 all Done on Dec 20 ~23:00 UTC: removed snap-store, hwctl, prompting-client, firmware-updater, desktop-security-center (each twice, ids 25-39) and firefox. None of the five is in `snap list --all` now. Still installed: bare, core24, gnome-46-2404, gtk-common-themes, mesa-2404, snapd, snapd-desktop-integration | small | | KEEP the remaining ones (core24/snapd/gnome-46-2404 show Done removals but are listed; I did not check old revisions) |
| ~/.codegraph | codegraph tool cache (versions/ 286M) | 286M | ~/.claude/settings.json (hook `codegraph prompt-hook`); per-project indexes in .codegraph/ of main (112M) and oc_* | KEEP |
| ~/licenses/robot-danger-lab/.venv | Python 3.14 venv used to verify the geo_kin wheel (INSTALL.md steps) | 84M | only INSTALL.md describes it; the project .venv/bin/activate points at the license toml, not this venv; project .venv has its own geo_kin | NEEDS DAVID: remove the test venv, keep the wheel and license toml? (venv is rebuildable from the wheel) |
| ~/synonym_test/venv | gone; ~/synonym_test is an empty folder (David removed the venv on Dec 21 16:00, per progress.md) | 0 | nothing | REMOVE (`rmdir ~/synonym_test`; Claude's rm -rf is denied) |
| ~/scratch | 63 entries: 4d5f 1.2G, p5a_pre 323M, p2b 323M, bias_diag 271M, rest small | 2.1G | 4d5f is an additional working dir of this session; others from Dec reports | NEEDS DAVID: delete the Dec 3-13 scratch copies (p5a_pre, p2b, bias_diag, 4d5f)? |
| data/logs | 297 entries | 1.1G | | see next two rows |
| data/logs/stance_failures | checks.jsonl 598M + failures.jsonl 474M, last written Dec 20 01:35 | 1.1G | src/task_config.py:723 (log folder), experiments/stance_failure_replay.py, exact_check_profile.py, stance_failure_six_run.py | NEEDS DAVID: keep for replays? Everything else in data/logs is under 40M. |
| data/logs/aa62 | does not exist (no such folder anywhere). The name appears in docs (progress.md, design_plan.md, experiments_index.md: "data/logs/aa62/audit_final/...") and as 2 files data/logs/sampler_records/sampler_aa62_stance_*.json (Dec 3) | 0 | docs only | KEEP; doc paths are stale |
| data/logs/bench_distance | does not exist in main; only in worktree ot-p3e (3.4 MB) | | | see section 1 |
| ~/saved_from_worktrees | safety-filter/ and sf-d/ (saved Dec 20 22:51) | 72K | | KEEP (tiny; saved copies of removed worktrees) |
| ~/projects/oc_* (oc_a2, a3, base, breseed, d1, d2, elbow, scripts) | not git worktrees (no .git); look like Nov 9 experiment copies; each has .codegraph | 414+414+415+393+393+393+111 M ≈ 2.5G | oc_scripts reads data/logs/overnight_20261109 | NEEDS DAVID: still needed? (not asked about; found while listing) |
| ~/runs | experiment outputs; dec12_queue, dec14_queue, layouts30*, neck_* | 658M | docs/reports cite them | KEEP |

## 4. Checks

| Question | Answer |
|---|---|
| Does overnight-2-vfp-fix include the 1 mm overshoot change (M865)? | Yes. All three code commits are ancestors of both main and vfp: 29d13606 (config push_overshoot_m), bc69315a (finalized 1 mm, David 2026-12-18), cdb2caa0 (golden fixtures regenerated). `git grep push_overshoot_m` hits src/task_config.py in both. vfp is 80 commits ahead of main but all of main's M865 work is in it. Note: vfp is 16 commits behind main (decoder, grounding, venv-merge work), so a merge is still to be done. |
| Is there a recorded outcome for the M540 confirmation? | Yes. Row M540 (docs/mpvi_decisions.md:913), commit 331584c5 (2026-12-11), full_check_test 32/32. docs/reports/20261211_1522_david_answers.md: "M540: explained in chat; David confirmed it" (item 1 section: confirmed by David). design_plan.md:1313: "David confirmed." No separate re-run after the confirmation exists; the 32/32 run predates it. |
| Dec 12 overnight queue items 1-14 | All 14 built, nothing without trace. Every listed tip commit exists and is an ancestor of main and of vfp, and all 14 branches still exist (table below). Source: docs/reports/20261212_overnight_run.md and 20261213_2248_overnight_summary.md. |

| # | Item | Branch | Tip commit(s) | Status |
|---|---|---|---|---|
| 1 | perception bias | perception-bias-diagnosis | 2119fa7..8c6ae24 | built, in main |
| 2 | base clearance | base-clearance-diagnosis | 92d1814 | built, in main |
| 3 | exact-check profile | exact-check-profile | e7c61e8 | built, in main |
| 4 | N7 relaxed (read) | nav-forward-creep | ce12514 | built, in main |
| 5 | score misses | score-miss-diagnosis | dc1ecc6 | built, in main |
| 6 | creep drift | creep-drift-diagnosis | 0ff608a | built, in main |
| 7 | arm lag | arm-lag-diagnosis | da775e9 | built, in main |
| 8 | test hang (read) | runner-time-limits | a4785c4 | built, in main |
| 9 | neck docs and rows | neck-docs-rows | f550582 | built, in main |
| 10 | place records | place-records | 733473a | built, in main |
| 11 | stance no-peeking | stance-nopeeking | 49c92ca (steps 1-4 and part of 5; 0 of 7 readers switched, see report) | built, in main |
| 12 | heading planner | nav-heading-planner | 8bd3335 | built, in main |
| 13 | filter calibration | localizer-calibration | b7872d5 (src ecf8cdf) | built, in main |
| 14 | replay tolerance | replay-tolerance | cce4bf6 | built, in main |

Caveat: "in main" means the commits are ancestors of main. Items 11 (readers not switched) and 12 (heading planner regression 5 of 14) shipped with open decisions listed in the overnight summary.

## 5. Proposed actions, in order

1. KEEP everything protected (postplace-fix, diag-post-place, overnight-2-vfp-fix, ot-diag-pp*, ot-pp-fix*, ot-vfp-fix).
2. Copy out data not in git: ot-p3e/data/logs/bench_distance/summary.json (and its two truth CSVs, 3.4 MB) and docs/reports/20261220_1248_pick_forearm_clearance.md (16 KB). Both go to main's data/ or docs/reports/ (NEEDS DAVID for the report: keep it?).
3. REMOVE worktrees ot-night-1a, 1b, 1d, 1e, 2b, 2c, 3 (all clean, all in vfp; about 1.4 GB).
4. REMOVE worktrees ot-night-1, ot-night-2, design-stance-area after step 2 (about 770 MB).
5. REMOVE branches overnight-2, overnight-2-step2, overnight-2-step3, overnight-2-fix2c, step1-a, 1-b, 1-d, 1-e, overnight-locator-fix, design-stance-area-survey (all fully in vfp; recreatable from vfp), plus audit-final (in main).
6. REMOVE `rmdir ~/synonym_test`; purge linux-headers-7.0.0-30 and the stale /lib/modules/7.0.0-{30,34,38,42,43}-generic folders (about 210 MB).
7. KEEP synonym-test, navigation-localizer, ~/.codegraph, ~/saved_from_worktrees, ~/runs.
8. NEEDS DAVID, branches p3e, p3e2, p3b, p3h, p4a2, pfs, p2c2, p3g2, p3g3, p3g4, p5b, p-demo-video: per branch, merge, keep the branch only (then the worktree folder goes, about 5 GB total), or drop.
9. NEEDS DAVID: scratch (p5a_pre, p2b, bias_diag, 4d5f, about 2.1 GB), data/logs/stance_failures (1.1 GB), ~/licenses/robot-danger-lab/.venv (84 MB), oc_* folders (about 2.5 GB), cheating-audit-build (1 commit ahead).
10. LAST, needs reboot: reboot into 7.0.0-48 (reboot-required since Dec 10), then purge linux-image, modules and headers of 7.0.0-44 (about 350 MB).
