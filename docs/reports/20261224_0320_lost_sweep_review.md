# Lost-sweep review and branch survey (read-only)

Date: 2026-12-24 (stamp 20261224_0320). Main checkout HEAD 27208d60 at the start. This was a read-only job: no commits, no pushes, no edits to the real trees, no merges left behind. Scratch files are under `/home/vboxuser/scratch/p11/`; the two scratch worktrees were removed and pruned.

## Summary for David (plain language)

- **Branches.** There are 104 local branches (main included). 79 are fully contained in main and 24 are not. All 24 unmerged branches also exist on origin with the same last commit, so none of the unmerged work lives only on this machine. 70 merged branches exist only on this machine; I deleted nothing. `overnight-2-vfp-fix` is inside main: its last commit `493da24a` reached main through merge commit `22965522` ("Merge branch 'postplace-fix' into main").
- **`p3g4-lost-sweep`** is 11 commits that are not in main. Main has moved 346 commits since the branch's starting point, and five files changed on both sides. A trial merge into main now gives three text conflicts in the docs (`docs/design_plan.md`, `docs/mpvi_decisions.md`, `docs/progress.md`). The two source files merge without conflict. Nothing was resolved.
- **The "27 of 30" result.** 27 starts ended with the robot declaring itself confident; 26 of those were right. Start 25 was declared confident and was 17.55 cm off. The camera check refused it once, then passed it at the next stop at the same position, after the camera's aim direction changed. The lidar tests only ask that the scan agree with the map within 10 cm for 80% of beams, which a 17.5 cm shift can still satisfy when the walls run along the shift. The camera threshold was calibrated only on errors of 10 and 15 cm.
- **The guard test fails on that branch** for two reasons: new reads of simulator-related objects in two code sections (most read the robot model file or a private scratch copy at the home pose, not the live simulation), and label lines that still point at the old line numbers.
- **How main starts a run.** Main always starts from a remembered pose (the designed spawn plus a seeded error of 10 cm and 5 degrees), not from a whole-map search. The whole-map search runs only after a full turn fails to give confidence. There is no config switch that chooses between them. The switch that decides whether the localizer runs at all is `NAV_CFG["base_pose_source"]` (default `"localizer"`).
- **Two statements in the branch report do not match the saved data.** The report says the retry drive was reached and passed at start 25; the saved rows show the drive never started. See "Needs a decision".

---

# Part 12: branch survey (one line per local branch)

Sources: `git for-each-ref refs/heads`, `git branch --merged main` / `--no-merged main`, `git branch -r` and `git for-each-ref refs/remotes`, and a read-only `git ls-remote --heads origin` (41 heads; it matches the local remote-tracking refs exactly, so the "On origin" column is current as of this run). "Last commit" is the commit date of the branch tip.

Counts: 104 local branches including main. Merged into main: 79 (plus main itself). Not merged: 24, all 24 on origin at the same tip. Merged and local-only: 70. Merged and on origin: 9. Remote-tracking refs: 42 (`origin` HEAD plus 41 branches).

Branches checked out in other worktrees (not touched): `diag-post-place`, `diag-post-place-h`, `postplace-fix`, `postplace-fix-h`, `main-test-fixes` (in `/home/vboxuser/projects/ot-test-fixes`), `overnight-2-vfp-fix` (in `/home/vboxuser/projects/ot-vfp-fix`).

Main itself: local `main` is 27208d60 (2026-12-24). It contains `origin/main` (7bdc9d02, 2026-12-22) and is 181 commits ahead of it.

Overnight branch: `overnight-2-vfp-fix` (tip 493da24a, 2026-12-21, "Known occluders: results report, M989 corrected ...") is an ancestor of main. Its route: merge commit `22965522` "Merge branch 'postplace-fix' into main" has the second parent `80718dd1`, which contains `493da24a`. It is not contained in the first parent `57f19f8c`. It is also on origin with the same tip.

Local-only merged branches (safe to delete once David decides; not deleted): arm-lag-diagnosis, audit-harness-leftovers, base-clearance-diagnosis, byte-ref-scratch, camera-head, commit-rule-measure, creep-drift-diagnosis, decoder-patterns-config, docs-update, exact-check-profile, f1-heading-follow, f10-segfix-count, f2-filter-bias, f3-creep-false-conf, f4-n5-readers, f5-drive-bias, f6-cross-arm-push, f7-ray-whatif, f8-stool-clearance, f9-check-order, hang-repro, localizer-calibration, look-coverage, main-test-fixes, nav-followup-ac, nav-forward-creep, nav-heading-planner, nav-nopeeking, nav-nopeeking-35, neck-docs-rows, p-decisions-docs, p1a-exact-check, p1a2-order-line, p1b-runner-medians, p1b2-runner-quick, p1c-transit-crash, p1c2-transit-view, p1d-arm-dims, p1f-camera-log, p1g-neck-limits, p2a-locator-ray, p2b-locator-sigma, p2c-detector-kinds, p2d-perception-episodes, p2e-fastcheck-trigger, p2f-stereo, p3f-lean, p3g-band-fix, p3g-lost-moves, p3g2-neck-geometry, p3g2-neck-wiring, p3h-report, p4a-filter-hold, p4b-suite-audit, p4c-explain, p4c2-furniture-tally, p5a-scene-builder, p5d-viewpoint-plan, perception-bias-diagnosis, perception-certainty-drivein, perception-standin, place-records, replay-tolerance, run-capped-exit-code, runner-time-limits, score-miss-diagnosis, shabbat-reports, stance-nopeeking, suite-speedup, transit-crash-fix.

Two local branches have a different tip on origin: `held-weight-ramp-sag-off` (local 2bed24ce, origin 80878489) and `postplace-fix` (local 80718dd1, origin 26a3a023). Both are merged into main.

Table (Merged = contained in main; On origin = remote-tracking ref present, with same tip or tip differs):

| Local branch | Last commit | Merged into main | On origin (remote-tracking ref) |
|---|---|---|---|
| arm-lag-diagnosis | 2026-12-13 da775e9e | yes | no |
| audit-harness-leftovers | 2026-12-08 427f429e | yes | no |
| backup-before-tidy | 2026-10-18 e309d966 | no | yes (same tip) |
| backup-before-tidy-2 | 2026-10-20 ee24cd70 | no | yes (same tip) |
| backup-before-tidy-3 | 2026-10-20 4ca1f5ad | no | yes (same tip) |
| backup-before-tidy-4 | 2026-10-20 429110be | no | yes (same tip) |
| backup-before-tidy-5 | 2026-10-20 0a87afb4 | no | yes (same tip) |
| backup/held-before-rebase-20261105 | 2026-11-05 64b5d5b9 | no | yes (same tip) |
| base-clearance-diagnosis | 2026-12-13 92d18141 | yes | no |
| byte-ref-scratch | 2026-12-13 62698ad6 | yes | no |
| camera-head | 2026-12-10 7773c181 | yes | no |
| commit-rule-measure | 2026-12-11 d7827134 | yes | no |
| creep-drift-diagnosis | 2026-12-13 0ff608a1 | yes | no |
| decoder-patterns-config | 2026-12-21 53502202 | yes | no |
| diag-post-place | 2026-12-21 faea6702 | yes | yes (same tip) |
| diag-post-place-h | 2026-12-21 493da24a | yes | yes (same tip) |
| docs-update | 2026-12-12 0b27cfc9 | yes | no |
| exact-check-profile | 2026-12-13 e7c61e87 | yes | no |
| f1-heading-follow | 2026-12-13 c6e21a26 | yes | no |
| f10-segfix-count | 2026-12-14 81dbf264 | yes | no |
| f2-filter-bias | 2026-12-14 882d6f50 | yes | no |
| f3-creep-false-conf | 2026-12-13 5f9382d6 | yes | no |
| f4-n5-readers | 2026-12-13 bc49a024 | yes | no |
| f5-drive-bias | 2026-12-14 be05ec14 | yes | no |
| f6-cross-arm-push | 2026-12-13 5cabc5d6 | yes | no |
| f7-ray-whatif | 2026-12-13 bf81923d | yes | no |
| f8-stool-clearance | 2026-12-13 5789e99f | yes | no |
| f9-check-order | 2026-12-13 8241c1b7 | yes | no |
| hang-repro | 2026-12-13 44c298bd | yes | no |
| held-weight-ramp-sag-off | 2026-11-09 2bed24ce | yes | yes (tip differs: origin 80878489, 2026-11-05) |
| localizer-calibration | 2026-12-13 60931fa6 | yes | no |
| logging-backup-20261112 | 2026-11-12 b88bd4af | no | yes (same tip) |
| look-coverage | 2026-12-13 b6e4d562 | yes | no |
| main-test-fixes | 2026-12-23 d4d125fa | yes | no |
| nav-followup-ac | 2026-12-12 5e05e244 | yes | no |
| nav-forward-creep | 2026-12-13 efe7efe5 | yes | no |
| nav-heading-planner | 2026-12-13 8bd33351 | yes | no |
| nav-nopeeking | 2026-12-12 a0482b87 | yes | no |
| nav-nopeeking-35 | 2026-12-12 a0482b87 | yes | no |
| neck-docs-rows | 2026-12-13 f5505826 | yes | no |
| overnight-2-vfp-fix | 2026-12-21 493da24a | yes | yes (same tip) |
| p-decisions-docs | 2026-12-15 6f71a647 | yes | no |
| p-demo-video | 2026-12-15 6cb2c87e | no | yes (same tip) |
| p-filter-shapes | 2026-12-15 b6078b4c | no | yes (same tip) |
| p1a-exact-check | 2026-12-14 227df797 | yes | no |
| p1a2-order-line | 2026-12-15 8ccd13fd | yes | no |
| p1b-runner-medians | 2026-12-14 7661753a | yes | no |
| p1b2-runner-quick | 2026-12-15 c6c9e3ec | yes | no |
| p1c-transit-crash | 2026-12-14 34ef81ae | yes | no |
| p1c2-transit-view | 2026-12-15 fec69b91 | yes | no |
| p1d-arm-dims | 2026-12-14 24bc861b | yes | no |
| p1f-camera-log | 2026-12-14 87e478aa | yes | no |
| p1g-neck-limits | 2026-12-14 0c3129c6 | yes | no |
| p2a-locator-ray | 2026-12-14 546e5437 | yes | no |
| p2b-locator-sigma | 2026-12-14 dccd0e6a | yes | no |
| p2c-detector-kinds | 2026-12-15 3390b043 | yes | no |
| p2c2-kinds-world | 2026-12-15 c1dce859 | no | yes (same tip) |
| p2d-perception-episodes | 2026-12-15 d0f8b463 | yes | no |
| p2e-fastcheck-trigger | 2026-12-15 a4113f2a | yes | no |
| p2f-stereo | 2026-12-14 917d2b1c | yes | no |
| p3b-pickmiss | 2026-12-15 1c27b138 | no | yes (same tip) |
| p3b-route-shape | 2026-12-15 f7b83adc | no | yes (same tip) |
| p3e-build | 2026-12-15 5599783a | no | yes (same tip) |
| p3e-distance-measure | 2026-12-14 638b5a6c | no | yes (same tip) |
| p3f-lean | 2026-12-14 32009ae5 | yes | no |
| p3g-band-fix | 2026-12-15 c8b220b8 | yes | no |
| p3g-lost-moves | 2026-12-14 a86e8bc6 | yes | no |
| p3g2-neck-geometry | 2026-12-14 5a0f7a0c | yes | no |
| p3g2-neck-wiring | 2026-12-14 bfcd4981 | yes | no |
| p3g2-study | 2026-12-15 e2bc86e0 | no | yes (same tip) |
| p3g3-neck-drive | 2026-12-15 18e352b7 | no | yes (same tip) |
| p3g4-lost-sweep | 2026-12-15 e6f6a8dc | no | yes (same tip) |
| p3h-logging | 2026-12-15 31be2ae3 | no | yes (same tip) |
| p3h-report | 2026-12-15 8e0952bb | yes | no |
| p4a-filter-hold | 2026-12-15 3ef5b350 | yes | no |
| p4a2-braking | 2026-12-15 9662ed0c | no | yes (same tip) |
| p4b-suite-audit | 2026-12-14 acdca022 | yes | no |
| p4c-explain | 2026-12-14 dd485c75 | yes | no |
| p4c2-furniture-tally | 2026-12-15 0e41589c | yes | no |
| p5a-scene-builder | 2026-12-15 cf962088 | yes | no |
| p5b-reach-quickscore | 2026-12-15 dc0a9e28 | no | yes (same tip) |
| p5d-viewpoint-plan | 2026-12-15 d7d43d8e | yes | no |
| perception-bias-diagnosis | 2026-12-13 8c6ae24b | yes | no |
| perception-certainty-drivein | 2026-12-13 c76e619a | yes | no |
| perception-standin | 2026-12-12 cd63ed32 | yes | no |
| place-records | 2026-12-13 733473a6 | yes | no |
| postplace-fix | 2026-12-23 80718dd1 | yes | yes (tip differs: origin 26a3a023, 2026-12-22) |
| postplace-fix-h | 2026-12-22 d93fd57b | yes | yes (same tip) |
| replay-tolerance | 2026-12-13 cce4bf69 | yes | no |
| run-capped-exit-code | 2026-12-08 d09e718f | yes | no |
| runner-time-limits | 2026-12-13 6bada83e | yes | no |
| safety-filter | 2026-11-29 009308fc | yes | yes (same tip) |
| safety-filter-backup-20261112 | 2026-11-12 b0880663 | no | yes (same tip) |
| safety-filter-plugin | 2026-11-15 b2e752f8 | no | yes (same tip) |
| safety-filter-speed | 2026-11-15 9e6718e6 | yes | yes (same tip) |
| score-miss-diagnosis | 2026-12-13 dc1ecc69 | yes | no |
| shabbat-reports | 2026-12-12 2375ad43 | yes | no |
| stance-nopeeking | 2026-12-13 49c92ca2 | yes | no |
| suite-speedup | 2026-12-12 c39b0d1a | yes | no |
| synonym-test | 2026-12-21 15839f83 | no | yes (same tip) |
| transit-crash-fix | 2026-12-13 109115bc | yes | no |
| world-model-build | 2026-11-05 c7c1fab5 | no | yes (same tip) |
| world-model-sources | 2026-11-05 c71d633a | yes | yes (same tip) |


---

# Part 11: review of branch `p3g4-lost-sweep` (not pushed, not merged)

Branch tip `e6f6a8dc` (2026-12-15, "WIP: progress: result, tests and stop state"). Starting point (merge base) `dbbc47e5`. Worktree of the study: `/home/vboxuser/projects/ot-p3g4` (no longer in the worktree list; its saved copy is at `/home/vboxuser/saved_from_worktrees/p3g4-lost-sweep`, which holds the study outputs under `data/logs/p3g4/`).

## (a) What the branch changes compared with main, and drift

Commits on the branch that are not in main: 11 (`27002767`, `5f75295c`, `c5693a32`, `e26bf74f`, `349f7bde`, `3a5d8bf6`, `9b41aeb2`, `9f3f6b11`, `2ed88ca4`, `5b1f855f`, `e6f6a8dc`). Almost all are "WIP" commits.

Diff against the merge base (8 files, +598 / -78):

| File | Change |
|---|---|
| `src/depth_check.py` | +225 lines, changed: sweep checks of the arm points (`upper_body_points`, `turn_sweep`, `drive_sweep`), `views_at` (one render per neck pose per stop), point classes EMPTY / UNSEEN / HIDDEN / OUTSIDE (NAV-117) |
| `src/self_orientation.py` | +213 lines, changed: turn in 5-degree steps with a 0.5 s stop before each step, camera checks only at stops, sweep check before each turn step, creep and retry drive |
| `src/robot_specs.py` | +15 lines: `look_turn_step_deg` 5.0, `look_dwell_s` 0.5, `sweep_views_deg` (7 poses), `seen_tol_m` 0.05, `sweep_sample_m` 0.02, `own_neighbour_px` 1 (all PROVISIONAL) |
| `experiments/start25_retry_diagnosis.py` | new, 123 lines (read-only diagnosis that uses simulator truth, for diagnosis only) |
| `docs/reports/20261215_0827_nav76_upper_body_sweep.md` | new, 79 lines (the report reviewed here) |
| `docs/mpvi_decisions.md` | +5 rows (NAV-115 to NAV-119) |
| `docs/progress.md` | +14 lines |
| `docs/design_plan.md` | 2 lines (item 3g status) |

Drift:
- Commits since the merge base: 346 on main, 11 on the branch.
- Files changed on main since the merge base: 264.
- Files changed on both sides (same lines may conflict): `docs/design_plan.md`, `docs/mpvi_decisions.md`, `docs/progress.md`, `src/robot_specs.py`, `src/self_orientation.py`.

## (d) Trial merge into a scratch worktree of main (done before (c), aborted, worktree removed)

Command: `git worktree add --detach ~/scratch/p11/trial main` (main at 27208d60), then `git merge --no-commit --no-ff p3g4-lost-sweep`. Output saved at `/home/vboxuser/scratch/p11/trial_merge.txt`. Then `git merge --abort`, `git worktree remove --force`, `git worktree prune`.

Result: **conflicts, three files.** Nothing was resolved.

| File | Conflict hunks | Kind |
|---|---|---|
| `docs/design_plan.md` | 1 (lines 581 to 586 in the merged file) | Both sides edited the same item-3g bullet. Main's version says the build is in the self-orientation study with a camera stand-in; the branch's version edits the same bullet. |
| `docs/mpvi_decisions.md` | 1 (lines 973 to 981) | Both sides add rows after the last row. Main's last row is NAV-98 (shelved item 3e). The branch adds NAV-115 to NAV-119 at the same place. The row numbers do not collide with any row on main. |
| `docs/progress.md` | 1 (lines 1 to 165) | Both sides add a new task entry at the top of the file (main: the 2026-12-23 known-issues entries; branch: the 2026-12-15 entries). |

Auto-merged without conflict: `src/robot_specs.py`, `src/self_orientation.py`, `src/depth_check.py`, the new report and the new diagnosis script. The three merged `.py` files parse (Python `ast` only; no tests were run on the merged tree).

## (b) The "27 of 30" result and the one wrong start

Source: `docs/reports/20261215_0827_nav76_upper_body_sweep.md` on the branch (sections 3 to 5), the study's saved output `data/logs/p3g4/study_20261215_0720/self_orientation_check.json` (30 rows), and the log `data/logs/p3g4/study_20261215_0720.log`.

Saved counts from the JSON: 30 starts; 27 declared confident; 26 correct; 1 wrong (start 25); 3 stopped (start 12: "no clear circle to turn in"; starts 3 and 14: "retry drive blocked: the arms' sweep is not seen"). The report's "27 of 30 confident" and "27 handed over" are consistent with this.

The report's own explanation for start 25 (section 4, verbatim in substance): "Start 25 is the harsh start. In this run the retry drive was not blocked (the main run blocked it), the robot reached confidence after one camera refusal, and the pose was 17.55 cm off. The camera confirmation accepted it." The report does not explain why the scan tests passed.

What the saved data show for start 25 (row 25 of the JSON, and the study log line 48):

| Item | Value |
|---|---|
| Start pose (true) | x 0.871 m, y -4.968 m, heading 171.0 deg |
| Confidence and handover | 57.84 s (handover 57.86 s at the stop); `status` confident; `wrong_confidence` true |
| Error at confidence and at handover | 17.55 cm position, 0.355 deg heading |
| Tries | 1 (`tries` 1; creep 0.0 m; no retry drive ever started) |
| Camera check 1 (t = 56.82 s, next action "turn") | refused: share 0.8665, aim pan +30 deg, comparable samples 6292 of 9567 expected hits, pose 17.56 cm off |
| Camera check 2 (t = 57.84 s, next action "face") | passed: share 0.9913, aim pan -30 deg, comparable samples 4229 of 8339 expected hits, pose 17.55 cm off |
| Lidar phase | located at update 63 (share 0.9565) |
| Turn | reported 360.3 deg; true 327.6 deg at handover (`true_turn_deg`) |

Why the scan tests did not catch it (from the code, `src/self_orientation.py` on the branch):
- The cluster test (95 percent of guess weight within 5 cm and 2 degrees; `_scan_tests`, lines 669 to 678) and the good-fit test (80 percent of usable beams within 10 cm of the map's prediction; `good_fit_share`, lines 440 to 454) both score the filter's own estimate (`scan_pose`, `src/localizer.py` line 269). They test whether the lidar agrees with the map at the estimate. They do not test the estimate against the truth. A 17.5 cm shift can keep 80 percent of beams within 10 cm when most beams hit surfaces that run along the shift. The cluster test checks that the guesses agree with each other, which a tight wrong cluster also satisfies.
- The saved JSON does not contain the `fit_log` values for start 25 (`fit_log` is in the code but not in the output), so I could not confirm the cluster and good-fit numbers at the moment the robot was declared confident. This would need a rerun of start 25 that writes `fit_log`.

Why the camera check did not catch it (from the code and the decision rows):
- The threshold was calibrated on errors of 10 cm and 15 cm only (NAV-73, `docs/mpvi_decisions.md`, "twelve calibration poses ... 10 and 15 cm"). A 17.55 cm error is outside the calibrated range.
- The camera result depends on which pan is aimed at. `DepthChecker.confirm` (`src/depth_check.py` lines 373 to 390) picks the aim pan with the most depth jumps at the believed pose. At the same believed pose (17.56 cm and 17.55 cm off, heading 0.55 deg and 0.36 deg), the two checks aimed at +30 and -30 degrees. The +30 check refused at 0.8665 (threshold 0.90); the -30 check passed at 0.9913. The position had not changed between the two checks, so the second pass came from the aim choice, not from new evidence. The aim scores are not in the saved output, so I could not confirm why the aim flipped.
- The agreement function (`agreement`, `src/depth_check.py` lines 109 to 122) compares only samples where the measured depth is not nearer than the map by more than 0.10 m. Start 25's second check compared 4229 of 8339 expected hits (about half). The excluded samples are not reported, so I cannot say whether they would have disagreed.

Report section 4 and 5 versus the saved rows (needs David's or the manager's check):
- The report says the retry drive "was not blocked" and that the diagnosis's retry corridor check "passed" at the retry stop. The saved row says `tries` 1, `creep_m` 0.0, and `open_choices` `[[1, 173.0, 12.0]]`. The open direction was chosen at the end of the first full turn, and the robot was handed over at the next stop ("face") after the camera passed. The retry drive never ran. So the corridor analysis in section 5 describes a drive that did not happen in this run.
- The turn count in the row is 360.3 deg while the true turn is 327.6 deg. The other harsh-odometry successes show a median reported-to-true turn ratio of 1.08, so the over-count is partly normal for harsh odometry, but start 25's ratio is 1.10. I did not diagnose this.

## (c) Why the guard test fails on the branch

Run: the branch in its own clean worktree (`~/scratch/p11/branch`, detached at e6f6a8dc), through that tree's `experiments/run_capped.sh` under `flock /tmp/overnight_sim.lock`, `CAP_GB=5`, command `python experiments/four_doors_guard_test.py`. Log: `/home/vboxuser/scratch/p11/logs/guard_branch_20261224_032146.log`. The log's first line after the header is `TREE=/home/vboxuser/scratch/p11/branch HASH=e6f6a8dc`. Exit status 1, two checks FAIL. The run took 2.5 s. The log also shows a harmless message: `run_capped.sh` tries to source `.venv/bin/activate` inside the worktree, which has no `.venv` (git-ignored); the venv from the main checkout was already active, so the run used it.

FAIL 1, "no unlisted read of simulator state outside the doors": `src/depth_check.py` 23 reads (not listed), `src/self_orientation.py` 23 reads (not listed). The guard's own scan (`scan_module`, called directly) lists 25 reads in `depth_check.py`; the guard's count is 23. I did not resolve the two-read difference.

FAIL 2, "the known-open counts match the code": the labelled entries are stale. `src/depth_check.py:57-68` and `src/self_orientation.py:305-358` (the LABELS entries) name reads at lines that have moved; for example `src/depth_check.py:57` is labelled `MjData(...)`, which is now at line 59 and 172. Each stale entry is reported as "no such read".

Every read the guard reports, with what it reads (from the guard's own scan, verified by reading the code):

`src/depth_check.py`:

| Line | Guard category | What it reads |
|---|---|---|
| 59 | MjData copy | `mujoco.MjData(model)`: a blank scratch copy, in `camera_pose`; the docstring says only the model is read |
| 61 | name lookup | `model.joint('base_float')` (address of the base joint) |
| 62, 63, 64, 66, 67 | sim state | writes into the scratch copy `d.qpos` (base pose, pedestal, pan and tilt) |
| 64 | name lookup | `model.joint('pedestal_joint')` |
| 69 | name lookup | `model.camera('eagle_cam')` |
| 70 (twice) | sim state | `d.cam_xpos`, `d.cam_xmat`: the scratch copy's camera pose after `mj_forward` |
| 172 | MjData copy | `mujoco.MjData(model)`: a blank scratch copy, in `upper_body_points`, the home pose (arms at home) |
| 173 | name lookup | `model.joint('base_float')` |
| 174, 175, 179 | sim state | writes into the scratch copy `d.qpos` (base, pedestal, arm home joints) |
| 175 | name lookup | `model.joint('pedestal_joint')` |
| 193 | model geometry | `model.geom_bodyid` (model file) |
| 196 | model geometry | `model.geom_type` (model file) |
| 199 | sim state | `d.geom_xmat` (scratch copy after `mj_forward`) |
| 201 | model geometry | `model.geom_dataid` (model file) |
| 203 | sim state | `d.geom_xpos` (scratch copy) |
| 205 | model geometry | `model.geom_size` (model file) |
| 208, 210 | sim state | `d.geom_xpos` (scratch copy) |

`src/self_orientation.py` (home sweep radius and base half-length, both computed from the model file and a private scratch copy at the home pose; `home_sweep_radius_m` starts at line 304):

| Line | Guard category | What it reads |
|---|---|---|
| 312 | MjData copy | `mujoco.MjData(model)`: a blank scratch copy, `home_sweep_radius_m` |
| 313 | name lookup | `model.body('base_link')` |
| 315 (three reads) | sim state and name lookup | writes `d.qpos` (scratch); `model.joint('base_float')` (twice) |
| 316 | name lookup and sim state | `model.joint('pedestal_joint')`; writes `d.qpos` (scratch) |
| 320 | sim state | `d.qpos` write (scratch, arm home joints) |
| 322 | sim state | `d.xpos` (scratch, after `mj_forward`) |
| 327 | model geometry | `model.geom_bodyid` |
| 329 | model geometry | `model.geom_type` |
| 332 | sim state | `d.geom_xmat` (scratch) |
| 333 | name lookup | `mj_id2name(...)` (geom name, for the report) |
| 336 | model geometry | `model.geom_dataid` |
| 338 | sim state | `d.geom_xpos` (scratch) |
| 341 | model geometry | `model.geom_size` |
| 343, 346 | sim state | `d.geom_xpos` (scratch) |
| 347 | model geometry | `model.geom_rbound` |
| 362 | model geometry | `model.geom_quat` (in `base_half_length_m`, starting at line 357) |
| 365 (three reads) | model geometry | `model.geom_pos`, `model.geom_aabb` (model file) |

Reading of the list: none of these reads the live simulation state. All of them read the robot model file or a private scratch copy computed at the home pose (the docstrings of `camera_pose` and `home_sweep_radius_m` say so). The guard cannot tell a scratch read from a live read, so it counts them. The branch therefore needs either the labels re-pinned to the new lines with each read labelled (as the study did for NAV-70 to NAV-76), or the home-pose geometry moved out of these two files. The test's checks themselves were not changed, as the branch report says.

## (e) How main starts a run: remembered start or self-orientation

Answer: **main starts every staged run from the remembered start.** The whole-map self-orientation is used only after a full turn fails to give confidence, or after the robot is lost again while driving. No config switch selects between the two first-start modes.

Code path on main, in order:
1. The staging START phase calls the localizer's `begin()` (`src/staging_source.py:883`, `loc_rt.begin()` in `start_turn`).
2. `LocalizerRuntime.begin()` logs "remembered start, turn at 15 deg/s until confident" (`src/localizer_runtime.py:102`).
3. The runtime's procedure is built with `remembered_pose=self.remembered_pose` (`src/localizer_runtime.py:83`). That pose comes from `make_localizer_runtime` (`src/localizer_setup.py:81`), which passes `remembered_start(seeds["remembered"])` to the runtime (`src/localizer_setup.py:107`).
4. `remembered_start` (`src/localizer_setup.py:45` to `58`) returns `TASK_CFG["spawn_xy"]` and `TASK_CFG["spawn_yaw"]` plus a seeded error: standard deviation `NAV_CFG["remembered_test_error_xy_m"]` = 0.10 m in x and y and `NAV_CFG["remembered_test_error_deg"]` = 5.0 deg in heading (`src/task_config.py:763` and `764`). The comment on those two lines and the function's docstring both say "TESTS ONLY", but no condition in the code checks for a test run, so every run gets the error.
5. The guesses are spread around that pose with `remembered_guess_sd_m` = 0.20 m and `remembered_guess_sd_deg` = 10.0 deg (`src/robot_specs.py:346` and `347`, PROVISIONAL).
6. In `SelfOrientation.after_tick`, the whole-map search runs only when `remembered_pose is None` (`src/self_orientation.py:628`), so the first procedure never does it.
7. Fallback to the whole-map search: after a full turn without confidence, `_end_try` calls `_fall_back_to_full()` when a remembered pose is set (`src/self_orientation.py:814`, the function at line 796). Relocation after "lost again" builds a new procedure with `remembered_pose=None` (`src/localizer_runtime.py:185`).
8. Whether the localizer runs at all: `episode_runner.py` registers the localizer runtime only when `NAV_CFG["base_pose_source"]` is `"localizer"` and the run is automatic with a policy (`src/episode_runner.py:102` to `104`). `NAV_CFG["base_pose_source"]` is `"localizer"` by default (`src/task_config.py:762`); the other value is `"sim_truth_stand_in"`.

The stance search uses a separate belief object, `RememberedBelief`, built from the same `remembered_start` (`src/stance_select.py:466` to `471`).

The neck camera check is on by default in the live localizer: `robot_specs.LOCALIZER_SPECS["camera_position_check"]` = True (`src/robot_specs.py:287`, NAV-75). `make_localizer_runtime` builds the camera when it is set (`src/localizer_setup.py`, the `camera_position_check` branch).

## Needs a decision (David)

1. **Start 25 false confidence.** Still open. Choices: make the camera check reject this pose (its share and tolerance are calibrated only for 10 and 15 cm), or check the retry corridor against the real object (NAV-119). The camera's aim choice should be checked too, since the same pose passed at one aim and failed at the other.
2. **Report sections 4 and 5 do not match the saved rows.** The report says the retry drive was reached and checked; the rows show it was never started. The report needs correcting before anyone relies on it.
3. **`remembered_start` applies its "TESTS ONLY" error in every run** (`src/localizer_setup.py:57`, `src/task_config.py:763`). Either the label is wrong or the error should be gated. This changes what a normal run starts from.
4. **Four-doors guard labels** on the branch need re-pinning, or the home-pose geometry needs moving out of `depth_check.py` and `self_orientation.py`.
5. **Stepped turn cost** (5-degree steps with 0.5 s stops): median time to handover 59.3 s on the branch against 23.8 s on main (report section 3).
6. **Trial-merge conflicts** in the three docs files need a human choice on what text to keep.
7. **Branch cleanup** (70 merged local-only branches, six branches checked out in other worktrees) is a decision, not done here.

## Noticed, not changed

- `docs/reports/20261224_0319_small_flags.md` and `docs/reports/20261224_0319_deleted_postplace_checks.md` are untracked in the main checkout. They are not mine; I left them alone and staged nothing.
- The study's `fit_log` (scan tests at each scan) is not written to the saved JSON, which is why the scan-test numbers for start 25 are unknown.

## Technical block

- Scratch: `/home/vboxuser/scratch/p11/` (table `table.md`, branch lists, `trial_merge.txt`, guard log `logs/guard_branch_20261224_032146.log`).
- Worktrees: `~/scratch/p11/trial` (removed), `~/scratch/p11/branch` (removed); `git worktree list` shows the original 7 entries only.
- Main at start: 27208d60. Branch tip reviewed: e6f6a8dc. Merge base: dbbc47e5.
- Commands run that change git state: `git worktree add` and `remove` (scratch), `git merge --no-commit` plus `git merge --abort` (scratch). No commits, no pushes, no branch changes, no edits in the real trees.
- Read-only network: `git ls-remote --heads origin` (41 heads).
- Tests run: `experiments/four_doors_guard_test.py` on the branch tree, exit 1 (two FAIL checks, as above). Not run: any other test; no test was run on the trial merge.
- Numbers from the study JSON: 30 starts, 27 confident, 26 correct, 1 wrong (start 25, 17.55 cm), 3 stopped; start 25 camera checks 0.8665 (refused) and 0.9913 (passed).
