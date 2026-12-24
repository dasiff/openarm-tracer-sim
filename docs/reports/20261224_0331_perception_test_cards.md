# Perception tests: a card for each of the 8 failing tests (Part 6, read-only)

Date: 2026-12-24, 03:31. Read-only investigation. No file in the repo was edited, staged or committed; the only new file is this report. The test logs from the runs below were written under `data/logs/` (git-ignored) at the paths the brief gave, and the clean copies and scripts are under `~/scratch/p6/`.

## Plain summary

The eight tests are the checks for the robot's perception code (the part that works out where the beaker is from the camera). The failures are in the test expectations and in inputs the code now refuses, not in simulated physics. Each fails because the test still expects an older rule, or because it reads a setting that was removed, or because it passes an input the code now refuses. The code moved on and the tests were not updated; I did not edit them.

Every test that passes on the older commit 57f19f8c was traced down the main line of commits to the first commit where it fails. Four tests trace to two commits: the look rule (commit 82842554) and the held-beaker rule (commit 13eb6428). The locator test traces to commit a737a2e9, which removed the camera-pose gate setting. The three tests that do not exist on 57f19f8c were not traced, as the brief requires.

| Test | Passes on 57f19f8c? | First failing commit (main line) | Cause in one line |
|---|---|---|---|
| perception_frame_gate_test | Does not exist there (added in a2c973b1) | Not traced (file absent on 57f) | Reads the camera-pose gate setting `frame_pose_gate_m`, which commit a737a2e9 removed; the rule it tests was removed by M942 |
| perception_fusion_test | Yes | 82842554 (Step 2e-1, M948 to M953) | Still expects the removed "uncertain" moved flag and the removed `empty_count` field |
| perception_kinds_test | Yes | 82842554 (same commit as fusion) | Last check of its section 8 reads the removed `empty_count`; not related to the unmerged branch (see card 3) |
| perception_locator_test | Yes | a737a2e9 (Step 2b/2c-i) | Last check reads `frame_pose_gate_m`, removed from the settings by that commit |
| perception_robot_moves_test | Does not exist there (added in 13eb6428) | Not traced (file absent on 57f) | Passes slip readings without their uncertainty; the code now refuses them (commit d6943f92) or treats them as zero-width |
| perception_shared_source_test | Yes | 13eb6428 (Step 2d-1, M946/M947) | A "held" flag set on the world model no longer reaches the perception chain; held now comes from the finger signals |
| perception_switch_test | Yes | 13eb6428 (same commit as shared source) | Same cause: the held beaker does not follow the pad set on the world model |
| perception_visible_features_test | Does not exist there (added in 2ddf4fa3) | Not traced (file absent on 57f) | Its `n_fits == 16` clause expects extra fits that the default (linear) covariance no longer makes (M997, commit 87680e99) |

Results on today's main (HEAD 27208d60): the same failures as the log of 964aae81 for seven of the eight tests. The robot_moves test differs: commit d6943f92 (Dec 24, 03:18, after the log) made the test stop early with an error at its check 4 instead of running to the end with five failed checks.

---

## Card 1. perception_frame_gate_test

**(a) What it checks.** That a camera picture taken from a spot the robot does not believe it is at is thrown away (no objects, no empty-spot claims), and that a picture taken where the robot believes it is, even a few centimetres off, is kept.

**(b) Decision rows.** M900 (the pose gate, 1.0 m), which M900 itself says is "Superseded by M942". M942 removed the checkpoint: the camera now waits for the robot to spawn, so no early picture is taken. M942 also removed the setting the test reads.

**(c) What a failure would mean for the robot.** Nothing new to the robot, because the rule the test guards no longer exists. The test cannot say whether the early "ghost" beaker (3 to 4 m away, seen before the robot was placed) is still prevented; that protection is now the spawn wait (M942), which this test does not cover. The spawn-wait test (`experiments/perception_spawn_wait_test.py`) was not run here.

**(d) Checks that fail today.** The test stops before its first check:
- `KeyError: 'frame_pose_gate_m'` at `experiments/perception_frame_gate_test.py` line 46 (`gate = float(PERCEPTION_CFG["frame_pose_gate_m"])`). The setting was removed from `PERCEPTION_CFG` by commit a737a2e9 (its diff removes the line `"frame_pose_gate_m": 1.0`). So 0 of the 8 checks run.

**(e) Main 57f19f8c.** The file does not exist there. It fails in the same way on the postplace-fix tip (80718dd1) and on HEAD (27208d60). Not bisected, as the brief requires.

---

## Card 2. perception_fusion_test

**(a) What it checks.** The rules for deciding whether a new camera sighting belongs to a beaker the robot already knows, how sure the robot is of the position, when a new beaker is confirmed (after three sightings), when a beaker has "moved", and how a held object follows the gripper and is released. Pure numbers, no simulator.

**(b) Decision rows.** M479 (fusion), M480 (matching and confirmation), M481 (the moved rule; rules (a) and (d) superseded by M948), M752 (same viewpoint). M948 removed the "5 empty looks" count and the "uncertain" flag; M950 says a clear look decides; M953 is the lost status.

**(c) What a failure would mean for the robot.** The test covers the robot's picture of where the beaker is. A wrong rule could merge two beakers into one or miss that the beaker moved. Today's failure is a crash in a test that still expects the removed rule, so it does not show that the current rule is wrong.

**(d) Checks that fail today.**
- 17 checks in sections (a) to (c) pass.
- The first check of section (d) crashes: `AttributeError: 'WorldObject' object has no attribute 'empty_count'` at line 109 (the printout of the check "4 empty frames and a sighting elsewhere: both kept, flagged uncertain"). The test reads `old.empty_count` and expects `moved_flag == "uncertain"`. M948 removed both (`WorldObject` no longer has the field; `experiments/perception_look_result_test.py` asserts that it has none, and that test passes). The checks of section (d) and section (e) do not run.

**(e) Main 57f19f8c.** Passes (`PASS`, exit 0). The first failing commit on the main line is **82842554** ("Step 2e-1: moved and lost by a clear look (M948 to M953)"): its parent 13eb6428 passes and 82842554 fails. It removes the `empty_count` counting and the "uncertain" flag from `src/perception/fusion.py` (8 removed lines contain `empty_count`).

---

## Card 3. perception_kinds_test

**(a) What it checks.** That the stand-in camera reports every known object kind in view (the beaker and the hotplate) and no unknown ones, that the position errors of each kind are the ones the settings give, that the hotplate is placed on the bench at its true base, and that the other objects (a stool) are kept as their own entries.

**(b) Decision rows.** M720 to M723 (known kinds, per-kind errors), M920 (hotplate errors), M921 (other kinds are fused), M922 (a fixed kind is never counted as "seen empty"), M923 (the hotplate entry switch).

**(c) What a failure would mean for the robot.** If the hotplate were located wrongly, the place step could put the beaker in the wrong spot on the hotplate. Today's crash is at the last check of section 8, which reads the removed `empty_count` field; the other checks pass.

**(d) Checks that fail today.**
- 55 checks pass and 0 print FAIL.
- Crash `AttributeError: 'WorldObject' object has no attribute 'empty_count'` at line 376, inside check "a fixed kind is never 'seen empty' (row M922): the hotplate is not flagged moved after being missed". Same cause as card 2 (M948). The check does not run.

**(e) Main 57f19f8c.** Passes (exit 0). The first failing commit on the main line is **82842554** (the same as card 2).

*Is it related to the unmerged branch p2c2-kinds-world? No.* The branch (tip c1dce859) was branched from main at dbbc47e5 (Dec 15), before commit 82842554, so it still has the `empty_count` field and never reaches the crash. Its own version of this test fails with **9 FAIL lines** (run from a clean copy, exit 1): "known kinds are the beaker and the hotplate ('beaker', 'hotplate', 'stool', 'scene_object')", "an unknown label (a stool) is not reported" (100 reported), "a per_kind entry for a kind that is not known is refused", "hotplate sigma_px = sqrt(2^2 + 1^2) at a 60 px box" (3.61 vs 2.24), "hotplate steady-offset floor = 2 px" (3.0), "measured hotplate error sd matches its own sigma" (3.63 vs 2.24 px), "hotplate at 100 px is detected at its own rate" (0.136 vs 0.429), "with noise off the hotplate is located at its true base" (error 9.29e-03 m), and "the horizontal error of the located point is below 1e-6 m" (9.29e-03). Those come from the branch's own decided changes: its commit d5b99d2b says the hotplate noise was set to the beaker's values and the hotplate is now a flat-box fit, and the branch's commit notes say "perception_kinds_test has 9 checks that the decided changes break (not edited)". So the branch's failures are a different set with a different cause.

---

## Card 4. perception_locator_test

**(a) What it checks.** The geometry that turns a pixel in the camera picture into a point on the bench: where the ray hits, how the uncertainty grows with distance and with a shallow viewing angle, the centre correction for round objects (M710), the occlusion term (M901), and the known-height rule (M700).

**(b) Decision rows.** M478 (locator), M700 (mid-height ray), M710 (box-centre bias term), M901 (occlusion term). The failing check reads the setting from M900 (superseded by M942).

**(c) What a failure would mean for the robot.** A wrong hit point or a wrong uncertainty would make the robot aim at the wrong spot or trust the estimate too much or too little. Today's failure is a missing setting, not a wrong number.

**(d) Checks that fail today.**
- 43 checks pass. No FAIL lines.
- The last check crashes: `KeyError: 'frame_pose_gate_m'` at line 227 (`check("occlusion_coef and frame_pose_gate_m are in PERCEPTION_CFG and positive", ...)`). The `occlusion_coef` half of that check is fine; `frame_pose_gate_m` is the removed setting (commit a737a2e9).

**(e) Main 57f19f8c.** Passes (exit 0). The first failing commit on the main line is **a737a2e9** ("Step 2b/2c-i: the camera waits for the spawn, ticks to the episode end..."). Its parent 27ebb152 passes and a737a2e9 fails. Its diff removes `"frame_pose_gate_m": 1.0` from `PERCEPTION_CFG` (the M900 gate). That is the change behind the failure.

---

## Card 5. perception_robot_moves_test

**(a) What it checks.** The rules for what the robot's own hand tells the picture: a finger pushing the beaker, settling after a push, the grasp (held) decided from finger signals, the held beaker following the hand, the drops (squeeze lost, fingers closed too far, camera slip), and release. The test uses scripted signals and the real fusion.

**(b) Decision rows.** M946 (accidental push), M947 (held object, evidence-based), M1000 (grasp offset in the pad's frame), M1001 (release uncertainty), M1002 and M995/M996 (where the beaker is put at a drop or release), M1004 (camera slip rule: three disagreeing looks in a row). The test was written against M947 and is not updated for M1000 to M1004.

**(c) What a failure would mean for the robot.** A held beaker that is not followed, or a drop that is not noticed, would leave the robot believing the beaker is in its hand when it is not (or the reverse). These checks are the ones that catch that.

**(d) Checks that fail today.** At the log hash 964aae81 and at the postplace tip 80718dd1 (the same five), section 4 and section 5 fail:
- 4. "the estimate is the pad plus the offset, every tick, sightings within slip_check_m do not move it": estimate printed as [0.3875 0.1175 0.9].
- 4. "the held sd is the fixed slip value (5 mm) after 10 cm of travel": sd 0.475 m (expected 0.005 m).
- 4. "a sighting 10 cm away is a slip: DROP, not a move to the sighting": events [] (most likely because the beaker had already been dropped during the travel, which is what the 0.475 m uncertainty in the line above shows; not traced further).
- 4. "after the slip the estimate is the hand's last position, not the sighting": estimate [0.3875 0.1175 0.9].
- 5. "estimate at the hand's last position": estimate [0.3 0.1 1.1].

Reason (from the code and the test): the test passes the camera slip readings as bare positions, with no uncertainty. The current code (M1004) reads a bare position as uncertainty 0, so the gate is zero-wide and every reading 1 cm off the hand counts as a disagreement. Three in a row make a camera slip drop. The drop sets the beaker's uncertainty to pad height divided by 2 (0.95 / 2 = 0.475 m, which matches the printed value), which is why the held-sd check reads 0.475. Check 5 expects the beaker at the bare pad position to 1e-12; the code puts it at pad plus the stored grasp offset (M1000, M995), which prints the same to four decimals. The exact offset value was not traced further.

At HEAD (27208d60), commit d6943f92 (Dec 24, 03:18) made a bare position an error: the test stops in check 4 with `ValueError: a slip look needs its sd: pass (position (3,), sigma_m), not a bare position (got array([0.3125, 0.1005, 0.9]))`. It logs 23 PASS lines and no FAIL line (the log at 964aae81 had 43 PASS).

**(e) Main 57f19f8c.** The file does not exist there (added in 13eb6428). Not bisected, as the brief requires. Fails on 80718dd1 and on 27208d60 as above.

---

## Card 6. perception_shared_source_test

**(a) What it checks.** That every world model of one simulation shares one perception chain (one set of camera sightings and one beaker tracker), that two world models at the same simulator time advance it once, and that a "held" statement made on one world model reaches the chain when another world model calls it.

**(b) Decision rows.** M549 (the perception switch and the shared source). Section 3 expects the older path, where a held flag set on the world model reaches the chain; the held rule that replaced it is M947 (held decided from the finger signals) and M946.

**(c) What a failure would mean for the robot.** If two copies of the beaker tracker could disagree, the pick and the safety filter might plan around different beaker positions. Today's failures are in the held check: a hold said on one world model does not reach the chain.

**(d) Checks that fail today.** 18 of 21 pass; 3 fail (at 964aae81 and on 80718dd1, and on 27208d60 the same three):
- "world A's call sees the hold: fusion.set_held is called (calls 0)": a hold said only on world B does not call the tracker's hold function, because since 13eb6428 the chain decides "held" from the finger signals.
- "the pad is read through world B, for the left hand (pad calls [])": the pad is read only when a finger presses or the beaker is held (the chain's own docstring), and in this stub test no finger signal is given, so the pad is never read.
- "the held beaker sits at the pad": the same cause.

**(e) Main 57f19f8c.** Passes all 21 checks (exit 0). The first failing commit on the main line is **13eb6428** ("Step 2d-1: the robot moves things: accidental push (M946), evidence-based held object (M947)"). The two commits just before it on the main line, 3df6129c and 16cc2742, pass; 13eb6428 fails. The diff of `src/perception/source.py` removes the old branch "a beaker that the world says is held (world.held_by) follows the pad" and replaces it with the finger rule.

*On the unmerged branch* c1dce859 (p2c2-kinds-world, based on the older commit dbbc47e5, before 13eb6428) this test exits 0 with all checks passing. Its commit message says it "fixes perception_shared_source_test exit 1" from a placeholder model. The branch's older base is the likely reason it passes; it was not verified further.

---

## Card 7. perception_switch_test

**(a) What it checks.** The switch that chooses the beaker's source (the simulator's true position or the perception chain), that the right source is built for each setting, and that the perception chain follows a held beaker, keeps it at the pad, and leaves it at the last pad position on release.

**(b) Decision rows.** M549 (the switch), M472 to M483 (perception stand-in rules), M946 and M947 (held rule that replaced the world-model hold path).

**(c) What a failure would mean for the robot.** A carried beaker that is not followed by the perception chain would stay where the bench detection puts it. The planner and the safety filter would then think the beaker is still on the bench while it is in the gripper.

**(d) Checks that fail today.** 38 pass; 2 fail (at 964aae81, on 80718dd1, and on 27208d60, the same two):
- "c. the held beaker is at the pad (detections at the bench do not move it)": entry [0.2462 0.0982 0.8], pad [0.5 0.1 0.95].
- "c. on release the beaker stays at the last pad position": entry [0.2462 0.0982 0.8].

Reason: the test sets the hold on the world model (`world3.set_held("left", "beaker")`). Since 13eb6428 the chain decides "held" from the finger signals, so the beaker stays at the bench detection. The other held checks in section 3c pass (the flag `held_by` is set by the test directly, and the beaker is not located twice).

**(e) Main 57f19f8c.** Passes (exit 0). The first failing commit on the main line is **13eb6428**, the same as card 6.

---

## Card 8. perception_visible_features_test

**(a) What it checks.** The method that estimates the beaker's base position from the box edges the camera can still see when an arm or the image border cuts the box, and that the uncertainty this method reports is the right size and shape (wider along the line of sight, narrower across it).

**(b) Decision rows.** M983 (partly superseded), M984, M985, M986 (the fit rule), M987 (edge tolerance and covariance, D1 and D2), M988 (shifted-box covariance, off by default under M997), M989 (known occluders), M997 (linear covariance is the default; says "the clause 'n_fits == 16' ... now fails under the default; not edited (needs David)").

**(c) What a failure would mean for the robot.** The uncertainty of the beaker position tells the robot when to look again. Too small would make it trust a bad estimate; too large would make it look more often than needed. The failing clause only checks how many extra fits the covariance took, not the position.

**(d) Checks that fail today.** 61 pass; 2 fail (at 964aae81, on 80718dd1 and on 27208d60, the same two), both on the same clause (line 289):

```
len(f4.edges) == 4 and abs(f4.sigma_m / old[1] - 1.0) < 0.25 and f4.n_fits == 16
```

- "4-edge fit at dist 0.9: sd 21.5 mm within 25 % of the box-centre sigma 21.5 mm (extra fits 0)"
- "4-edge fit at dist 1.4: sd 35.7 mm within 25 % of the box-centre sigma 35.9 mm (extra fits 0)"

What `n_fits` counts: the number of extra fits the covariance took when the shifted-box (unscented) method is used (`src/perception/visible_features.py` line 57 and line 352). Under the default linear covariance it is 0 (line 57's comment: "0 when the linear covariance was used (the default, M997)"). The uncertainty ratio part of the clause passes (21.5 against 21.5 mm and 35.7 against 35.9 mm, both well inside 25 %). Only the `n_fits == 16` part fails.

**(e) Main 57f19f8c.** The file does not exist there (added in 2ddf4fa3). Not bisected, as the brief requires. The clause was made to fail by commit 87680e99 (its message: "perception_visible_features_test 4-edge n_fits==16 clause now fails (not edited)"); that is from the commit message and was not verified by a run.

---

## Needs a decision

These are questions for David. I made no choice on any of them, and I did not edit any test or setting.

1. **frame_gate_test:** retire it, rewrite it for the spawn wait (M942), or keep it as a record of the removed gate? The spawn-wait test was not run here.
2. **locator_test, last check:** remove the `frame_pose_gate_m` clause (the setting is gone), or restore a setting? Restoring one would be a number choice.
3. **fusion_test and kinds_test:** rewrite the "uncertain flag", `empty_count` and "seen empty" checks to the look rule (M948 to M950), or retire them?
4. **shared_source_test and switch_test, held checks:** which path is the held truth going forward? The tests expect a world-model hold (old); the code uses the finger signals (M947). Either the tests change or the code's rule changes; that is a design decision.
5. **robot_moves_test:** the test passes slip readings with no uncertainty (refused since d6943f92). Its expected values (fixed 5 mm held uncertainty, one-reading drop at 10 cm, drop at the bare pad position) follow M947, while the code follows M1000, M1001, M1004 and M995/M996. Which set should the test check?
6. **visible_features_test, `n_fits == 16` clause:** check `n_fits == 0` under the linear default, or turn on `shifted_box_covariance` for this test? M997 says "needs David".
7. **p2c2-kinds-world (unmerged):** its own kinds test has 9 failures from its decided changes (commit d5b99d2b). Does the kinds test get updated on that branch before any merge? Its shared_source test passes there only because the branch predates 13eb6428; a merge would need a check.
8. **Baseline for this work:** the brief used 964aae81 for the logs; main has moved on (d6943f92 changed robot_moves after it). Confirm which hash the test results should be quoted against.

---

## Technical block

### Commits and runs

Runner: `~/scratch/p6/run_one.sh <hash> <test>`. It makes `git archive` copies at `~/scratch/p6/<hash>`, links `deps` to the main checkout's `deps` (the archive leaves empty submodule folders; the originals were moved aside to `deps.archived_placeholder`, not deleted), and runs the copy's own script:

```
cd ~/scratch/p6/<hash> && source <main>/.venv/bin/activate && export CAP_GB=5 MUJOCO_GL=egl && flock /tmp/overnight_sim.lock bash ~/scratch/p6/<hash>/experiments/run_capped.sh <main>/data/logs/p6_<hash>_<test>.log bash -c 'echo TREE=$(pwd) HASH=<hash>; python experiments/<test>.py'
```

Notes on the copies: `run_capped.sh` prints "`.venv/bin/activate: No such file or directory`" because the copy has no `.venv`; the venv was already activated from the main checkout, so the run is unaffected. Every log has the `TREE=` line equal to its copy path (checked in the logs below).

Results (exit code as the test returned; the log is in `data/logs/p6_<hash>_<test>.log`):

| Commit | Role | Test | Exit | TREE line in log |
|---|---|---|---|---|
| 57f19f8c | base (main) | fusion, kinds, locator, shared_source, switch | 0 each | `TREE=/home/vboxuser/scratch/p6/57f19f8c HASH=57f19f8c` |
| 57f19f8c | base (main) | frame_gate, robot_moves, visible_features | not run: file absent (`MISSING`) | n/a |
| 80718dd1 | postplace-fix tip | all 8 | fusion 1, kinds 1, locator 1, shared 1, switch 1, frame_gate 1, robot_moves 1, visible_features 1 | `TREE=/home/vboxuser/scratch/p6/80718dd1 HASH=80718dd1` |
| 27208d60 | main HEAD | all 8 | fusion 1, kinds 1, locator 1, shared 1, switch 1, frame_gate 1, robot_moves 1, visible_features 1 | `TREE=/home/vboxuser/scratch/p6/27208d60 HASH=27208d60` |
| c1dce859 | p2c2-kinds-world tip | kinds 1, shared_source 0 | | `TREE=/home/vboxuser/scratch/p6/c1dce859 HASH=c1dce859` |
| cdb2caa0 | base of the main-line bisect (the commit before the chain starts at 2347bfbe) | fusion, kinds, locator, shared, switch | 0 each (base check) | `TREE=/home/vboxuser/scratch/p6/cdb2caa0 HASH=cdb2caa0` |

Bisect on the main line (first-parent history from cdb2caa0 to 80718dd1, 121 commits). The first attempt used the date-ordered list of `git rev-list 57f19f8c..80718dd1`; it was discarded because the history is not linear (a commit it marked as "first fail", af67ed2d, is not a descendant of the last "pass", 353125fa). The second attempt used the first-parent chain (`git rev-list --reverse --first-parent --topo-order`), and each boundary is a chain neighbour. Results (exit codes; 0 pass, 1 fail):

| Test | Commits tried (exit) | Last pass | First fail |
|---|---|---|---|
| fusion | cdb2caa0 0, a737a2e9 0, 13eb6428 0, 8430543d 1, 0b4ff0e9 1, 6e99dd6c 1, 175c1cf4 1, 82842554 1 | 13eb6428 | **82842554** |
| kinds | cdb2caa0 0, a737a2e9 0, 13eb6428 0, 8430543d 1, 0b4ff0e9 1, 6e99dd6c 1, 175c1cf4 1, 82842554 1 | 13eb6428 | **82842554** |
| locator | cdb2caa0 0, 27ebb152 0, 1a34a077 0, 71312292 0, 92338615 0, a737a2e9 1, 0b4ff0e9 1, 6e99dd6c 1 | 27ebb152 | **a737a2e9** |
| shared_source | cdb2caa0 0, a737a2e9 0, 3df6129c 0, 16cc2742 0, 13eb6428 1, 8430543d 1, 0b4ff0e9 1, 6e99dd6c 1 | 16cc2742 | **13eb6428** |
| switch | cdb2caa0 0, a737a2e9 0, 3df6129c 0, 16cc2742 0, 13eb6428 1, 8430543d 1, 0b4ff0e9 1, 6e99dd6c 1 | 16cc2742 | **13eb6428** |

Chain positions (oldest = 0, excluding the base): a737a2e9 15, 27ebb152 14, 1a34a077 7, 3df6129c 16, 16cc2742 17, 13eb6428 18, 82842554 19, 175c1cf4 20, 8430543d 22, 6e99dd6c 30, 0b4ff0e9 60. Every failing commit listed is after the first failing commit, so the search has no reversed pair. The bisect assumes that once a test fails it stays failing along the line; the traces above satisfy that.

Discarded first-attempt runs (non-linear list, logs kept under `data/logs/p6_<hash>_*.log`): 351a2c3a, 17afb258, d23778c1, c280304e, 8430543d, 353125fa, af67ed2d. Their results are not used.

Commits that changed the failing checks (from `git show --stat` and diffs):
- 82842554: `src/perception/fusion.py` (107 lines), `src/task_config.py` (13 lines), `src/perception/look_result.py` (new). Removes the "uncertain" flag and `empty_count` (rows M948 to M953).
- a737a2e9: `src/task_config.py` removes `"frame_pose_gate_m": 1.0`; `src/episode_runner.py`, `src/control_loop.py` (the camera waits for the spawn, row M942).
- 13eb6428: `src/perception/source.py` (112 lines) removes the world-model hold path ("a beaker that the world says is held (world.held_by) follows the pad") and uses finger signals; new `src/perception/robot_moves.py` and `experiments/perception_robot_moves_test.py` (rows M946, M947).
- 87680e99: `src/task_config.py` sets `shifted_box_covariance` default False (row M997); its message names the n_fits clause.
- d6943f92 (after the log hash): `src/perception/robot_moves.py` raises `ValueError` on a bare position (no default sd).
- 2ddf4fa3: adds `experiments/perception_visible_features_test.py` (first appearance).
- a2c973b1: adds `experiments/perception_frame_gate_test.py` (first appearance; row M900).

### Raw failing lines from the runs (copied from the logs)

- 80718dd1 and 27208d60, fusion: `AttributeError: 'WorldObject' object has no attribute 'empty_count'`; kinds: the same message; locator: `KeyError: 'frame_pose_gate_m'`; frame_gate: `KeyError: 'frame_pose_gate_m'` (the log of 80718dd1 at `data/logs/p6_80718dd1_perception_frame_gate_test.log`).
- shared_source (80718dd1): `FAIL  world A's call sees the hold: fusion.set_held is called (calls 0)`; `FAIL  the pad is read through world B, for the left hand (pad calls [])`; `FAIL  the held beaker sits at the pad`; `FAIL (3 failed)`.
- switch (80718dd1): `FAIL  c. the held beaker is at the pad (detections at the bench do not move it) (entry [0.2462 0.0982 0.8   ], pad [0.5  0.1  0.95])`; `FAIL  c. on release the beaker stays at the last pad position (entry [0.2462 0.0982 0.8   ])`; `FAIL (2): ...`.
- robot_moves (80718dd1): `FAIL  4. the estimate is the pad plus the offset ... ((estimate [0.3875 0.1175 0.9   ]))`; `FAIL  4. the held sd is the fixed slip value (5 mm) after 10 cm of travel   ((sd 0.47500, at grasp 0.00500))`; `FAIL  4. a sighting 10 cm away is a slip: DROP, not a move to the sighting   ((events []))`; `FAIL  4. after the slip the estimate is the hand's last position, not the sighting   ((estimate [0.3875 0.1175 0.9   ]))`; `FAIL  5. estimate at the hand's last position   ((estimate [0.3 0.1 1.1]))`; `FAIL (5 failed): ...`.
- robot_moves (27208d60): `ValueError: a slip look needs its sd: pass (position (3,), sigma_m), not a bare position (got array([0.3125, 0.1005, 0.9   ]))`; 23 `PASS` lines, 0 `FAIL` lines.
- visible_features (80718dd1 and 27208d60): `FAIL 4-edge fit at dist 0.9: sd 21.5 mm within 25 % of the box-centre sigma 21.5 mm (extra fits 0)`; `FAIL 4-edge fit at dist 1.4: sd 35.7 mm within 25 % of the box-centre sigma 35.9 mm (extra fits 0)`.
- kinds on c1dce859 (branch): 9 `FAIL` lines (listed in card 3); `=== exit 1 at 03:27:54`.
- shared_source on c1dce859 and 57f19f8c: all checks PASS, `=== exit 0`.

### Counts from the 964aae81 logs (today's log hash, before d6943f92)

| Test | PASS lines | FAIL lines |
|---|---|---|
| fusion | 17 (then crash) | 0 |
| kinds | 55 (then crash) | 0 |
| locator | 43 (then crash) | 0 |
| shared_source | 18 | 3 |
| switch | 38 | 2 |
| robot_moves | 43 | 5 |
| visible_features | 61 | 2 |
| frame_gate | 0 (crash at start) | 0 |

### Other notes

- The `p6_*` logs are in `data/logs/` (git-ignored). `~/scratch/p6/bisect_results_v2.json` has the bisect record; `~/scratch/p6/bisect_results.json` is the discarded first attempt.
- The copies `~/scratch/p6/<hash>` contain no `.venv`; they link `deps` to the main checkout.
- Untracked report files from other sessions are present in `docs/reports/` (not mine; left alone).
- The overnight lock `/tmp/overnight_sim.lock` was used through `flock`; each run waited its turn and no run was started in parallel.
