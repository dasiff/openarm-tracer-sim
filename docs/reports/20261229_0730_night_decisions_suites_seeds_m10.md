# David's night decisions (Dec 28-29): bias term restored, two suites, seeds m10

Times are EST (VM clock minus 5 h). Branch hotplate-camera. Nothing pushed, nothing merged into main.

## Plain-language summary

1. **The change that dropped the box-centre bias term (M1081, commit efb89d0d) is undone.** I reversed that commit's diff for the one source file (`src/perception/visible_features.py`), so the file is byte for byte what it was before. No formula or number changed. Row M1086 records why (wrong edge fits during the place formed a second hotplate track). The five locator and perception tests I ran all exit 0. Committed (12f24048) at 9:41 pm EST, before the suites.
2. **Tonight's hotplate-camera suite ran six tests at an 8 GB cap.** The queued script (already running in tmux) could not be edited safely, so I made an uncommitted two-line edit in the branch's own `experiments/run_tests.sh` (the branch suite reads that file only when it starts; main's suite uses main's own file). All six tests passed, each admitted at once at cap 8 GB and run alone. After the suite the file was restored with `git checkout`; `git status` shows no change in `experiments/`. The cap change is not committed.
3. **Both suites finished.** Main: 133 tests exit 0, 3 exit 1. Branch: 134 exit 0, 4 exit 1. All failures are known (list below).
4. **Seeds 1 to 3 on the branch (tag m10): all three SUCCESS, the beaker rests fully on the plate each time, and no second hotplate track forms in any of them.** Seed 2 is rougher than before: the place's DOWN step ended about 50 mm above the plate, the hand opened there, and the beaker dropped onto the plate with a 71 N impact; it still rests fully on the plate, 23.05 mm off centre (was 14.24 mm).

## Mistake to know about
At about 9:43 pm EST I ran `bash experiments/run_tests.sh LIST_ONLY` meaning to list tests; the script took "LIST_ONLY" as the tag and began a real suite on the branch. I stopped it after about 2 minutes (12 small tests, one cut off). It left only logs (`data/logs/suite_LIST_ONLY_*` in the branch worktree). It did not overlap the night suite and no memory reservation remained.

## Technical block

**Commits (branch hotplate-camera):** 12f24048 (undo M1081, row M1086), 2b446181 (progress), plus this report's commit. Main: this report copied.

**Files changed:** `src/perception/visible_features.py` (restored to the pre-efb89d0d state), `docs/mpvi_decisions.md` (row M1086), `docs/progress.md`. Uncommitted and since reverted: `experiments/run_tests.sh` (cap 8 GB, headroom -1.5 GB for the six named tests only; headroom -1.5 keeps admission at MemAvailable >= 6.5 GB, the same as the other 6 GB tests, because 8.5 GB can never be free on this 9.2 GB VM).

**Item 1 tests (exit 0):** perception_visible_features_test, perception_box_footprint_test, perception_locator_test, perception_known_occluders_test, perception_postplace_test.

**Suites** (main started 10:00 pm EST, branch 2:10 am EST; both finished by 6:20 am EST):

| suite | exit 0 | exit 1 | the failures |
|---|---|---|---|
| main_dec28_night | 133 | 3 | reach_map_restamp (on experiments/known_failing.txt since Dec 22); no_peeking_guard_test (localizer_log.py:67, odometry_log.py:41, same on main before); safety_filter_braking_test (the speed check you told me to leave) |
| branch_dec28_night | 134 | 4 | the same three, plus perception_kinds_test (2 checks, the known failure) |

No timeouts, no out-of-memory kills (exit 143), no rejections (exit 75).

**The six 8 GB tests (branch):** all exit 0, each admitted after 0 s wait at cap 8 GB.

| test | result | peak memory |
|---|---|---|
| nav_pipeline_follow_test | 14/14 | 6.12 GB |
| nav_pipeline_follow_localizer_test | 14/14 | 6.08 GB |
| stance_select_pipeline_test | 7/7 | 5.91 GB |
| stance_select_moved_test | 9/9 | 6.01 GB |
| mpvi_pipeline_test | 14/14 | 5.81 GB |
| pipeline_perception_success_test | 3/3 | 6.29 GB |

**Seeds m10** (11:20 am to 12:14 pm UTC = 6:20 to 7:14 am EST; folders `data/m7/m10_seed{1,2,3}`; compared with the earlier p2 runs, which had no bias term for boxes):

| | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| outcome | SUCCESS | SUCCESS | SUCCESS |
| place offset (p2) | 9.75 mm (9.51) | 23.05 mm (14.24) | 4.19 mm (3.39) |
| whole base disc on the plate | yes, room x 30.4 / y 38.5 mm | yes, room x 19.5 / y 29.5 mm | yes, room x 36.3 / y 38.1 mm |
| second hotplate track | no | no | no |
| looks exporting a track with under 100 looks (after 80 s) | 0 | 0 | 0 |
| looks with fused error over 3 sd | 0 | 0 | 0 |
| fused hotplate error after 80 s, max | 9.0 mm | 30.4 mm | 14.7 mm |
| fused sd after 80 s | 16.5-17.8 mm | 21.5-22.4 mm | 14.1 mm |
| single-look claimed sd after 80 s | 52-59 mm | 49-54 mm | 49-52 mm |
| filter HOLD ticks | 32 (84.27-84.47 s) | 0 | 0 |
| peak memory | 6.04 GB | 6.13 GB | 5.98 GB |
| beaker-hotplate peak contact force | 5.8 N | 71.2 N | 1.0 N |

The earlier m9/p2 runs had a second track from 90.2 to 98.8 s in seed 1 (24 looks with fused error over 3 sd, up to 49.5 mm); that is gone. The cost is as predicted by the earlier finding: the single-look sd is about 52 mm again, so the fused sd is larger (14 to 22 mm instead of 9 to 14 mm) and the slow zone around the hotplate is wider.

**Seed 2 in detail:**
- The m10 and p2 episode logs first differ at 60.8 s by 7e-9 m in the pedestal height (a tiny change from the restored bias term, then chaotic).
- In the place, the DOWN step lasted 2.2 s and the beaker was still at z 1.0779 m when the OPEN step began at 87.40 s; its resting height on the plate is 1.0277 m, so it was released about 50 mm up (p2 seed 2 was released 13.7 mm up; seeds 1 and 3 about 1 mm).
- During 84-87.4 s the filter reported KONG_PUSH on the hotplate with margin 74.5 mm (10 mm + 3 x 21.5 mm), speed limit 0.04 m/s, and the arm's tool speed only 0.001-0.013 m/s. That is consistent with the wider zone slowing the DOWN so much that it ran out of time; the logs show the slowdown but I did not prove the step's time limit as the cause.
- The beaker then fell onto the plate at 87.72 s: beaker speed 0.769 m/s, contact 71.2 N (above 4 N for 6 ticks), beaker overlap with the plate -5.9 mm, then it settled 23.05 mm off centre, fully on the plate. Hotplate moved at most 0.034 mm.
- Hand speed within 60 mm of the hotplate 0.092 m/s (157 ticks) is above the 0.04 m/s limit, as in the earlier seed 2 runs (left as is, per your instruction); left finger 0.670 m/s at 69.71 s is the gripper closing at PICK: CLOSE, not an arm move.

**Not built / not changed:** nothing new built. The speed check and the speed-limit problem are as they were.

**Needs a decision:**
1. Seed 2's high release (about 50 mm) and 71 N landing with the bias term back: leave, or let the place's DOWN step wait for arrival, or something else. The cause is the wider zone from the larger hotplate sd.
2. Whether the bias-term-back runs, with no second track but a wider zone, are the wanted trade (the earlier m9/p2 runs had a tighter zone and a second track).
3. The throwaway `track_check.py` is saved in `docs/reports/20261228_build_task2_data/`; its second-track test is "exported track with under 100 looks after 80 s".
