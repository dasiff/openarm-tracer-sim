# Deleted checks in perception_postplace_test, and the clear_viewpoints check (Part 7)

Date: 2026-12-24, 03:19. Repo main at 27208d60. Read-only: this file is the only thing written. No test was run; the one log read is `data/logs/p2before_20261224_perception_postplace_test.log` (not rerun).

## Plain-language summary

1. **Nine checks were removed, not eight.** Commit 5dd18133 (Dec 22) removed six checks from section 8 and three from section 9(a) of `experiments/perception_postplace_test.py`. The "8" in the Dec 22 release-slip report is an arithmetic slip (it says section 8 had 5).
2. **What they tested.** All nine tested the old release rule (decision M995, Dec 21): after a release, the beaker's height and "resting on" record came from the support surface under it. Decision M996 (Dec 22) removed that lookup, and the function `_settle_release` was deleted in 700271c4. The tests had nothing left to call, so they were removed.
3. **Status.** Seven of the nine are obsolete as written. Two describe things that are still true (the release keeps the beaker's x and y; the world-model record is written), and each is now covered by a check that still exists (check 7 of this file, which tests the full released position including height; section 9(b)). One real gap remains: "release onto the hotplate gives a hotplate record" has no test now (see Needs a decision).
4. **Current check 2.** The check in this file that is called "check 2" does not call `clear_viewpoints`; it tests the real release code and is sound. The check that does call `clear_viewpoints` is check 2 of `experiments/perception_robot_moves_test.py`. It fakes the drop by calling the fusion function itself, so it does not test the robot's drop code. Section 3 gives the fix in text, with one decision for David (the drop's uncertainty).
5. **Not approved.** The Dec 22 review flagged the deletion as "not approved by you", and no decisions-log row records it. Only the removal of `_settle_release` is recorded (M996).

## 1. The nine deleted checks

Source: `git show 5dd18133 -- experiments/perception_postplace_test.py`. All nine lines are `check(...)` calls. Their protected row is M995 (the section headers and comments cite it). "Today" is judged against the rows as they stand on main.

| # | Check name (exact text in the code) | What it checked, in plain words | Test setup (before deletion) | Status today | Rule that made it obsolete, or what covers it |
|---|---|---|---|---|---|
| 1 | `8(a) the released height is the plate top (1e-9)` | After a release, the beaker's base height is the top of a hotplate 7 cm above the bench, when the hotplate is under the beaker. | `src._settle_release(World6(xy8, plate_z8), o.name)`, beaker at (0.30, 0.10). | Obsolete. | M996: no surface lookup at release; the release height is the hand plus the grasp offset (M995 as amended). A height from the support surface is set later by a look, under the M994 order kept by M999. Not tested at release now; section 6 of this file tests the settled height from the support surface (M994). |
| 2 | `8(a) the released xy is unchanged` | The release keeps the beaker's x and y. | Same call; compares xy with (0.30, 0.10). | Principle still right; the check as written is obsolete. | Covered by check 7 of this file: "the released estimate is the pad plus the grasp offset (1e-9)". |
| 3 | `8(a) the released sd is unchanged` | The release keeps the beaker's sd (0.005 m). | Same call; compares sd with the value before the release. | Obsolete. | M1001: with a pad frame, the release sd is the largest of three per-direction values. Without a frame it is slip_sd_m, which check 7 tests ("released sd equals slip_sd_m"). |
| 4 | `8(a) the support is hotplate` | After a release over the hotplate, the "resting on" record is hotplate. | Same call. | Obsolete. | M996: the record is the plan's destination, by name, set with `set_place_destination`. Covered by `experiments/perception_release_slip_test.py` A1 ("the release records the plan's destination as 'resting on': hotplate"). |
| 5 | `8(b) the released height is the bench top (1e-9)` | Same as 1, with the hotplate far away: the height is the bench top. | `_settle_release(World6((3.0, 3.0), plate_z8), o.name)` on a fresh source. | Obsolete. | M996 and M999 (the bench-validity change of cc2f521f was reverted; no surface lookup at release). |
| 6 | `8(b) the support is bench` | Same as 4 with the hotplate far away: the record is bench. | Same call. | Obsolete. | M996: the record is set from the plan's destination, not from the geometry at release. |
| 7 | `9(a) the released beaker's support is hotplate` | After the release under the hotplate, the object's support is hotplate. | `_settle_release(rw, o.name)` with `RecWorld` (hotplate centred under the beaker). | Obsolete. | M996, as for 4. Covered by release_slip A1. |
| 8 | `9(a) the BEAKER entry was written` | The world-model export writes a BEAKER entry. | `src._export(rw, 0.0)`, then `rw.store.get("beaker")` is not None. | Still right as a rule; the write still happens (`source.py` `_export`, about lines 989 to 1006). | Covered by section 9(b) of this file, which asserts the entry exists and its `supported_by` (bench). |
| 9 | `9(a) the BEAKER entry says supported_by hotplate` | The exported record says hotplate after a release on the hotplate. | Same as 8, with the record from the release. | Obsolete as written. | M996: the record is the plan's destination, set by `set_place_destination` before the release. No current test covers an exported record that came from a destination (see Needs a decision). |

Protected row for all nine: M995 (amended by M996 and M999, "PARTLY WITHDRAWN" in its own row text).

Values at the last commit that still had `_settle_release` (5a13f1ba), from the Dec 22 read-only report (`docs/reports/20261222_1600_readonly_followups.md`, Part F1). All nine passed there. I did not rerun that commit; the values are that report's.

## 2. The count: nine, not eight

- The commit's diff removes ten `check(...)` lines. One of them, `2. estimate equal to the pad`, is replaced by `2. estimate equal to the hand plus the grasp offset` (a changed expectation, not a deletion). That leaves nine deleted.
- Section 8 had six checks: four under 8(a) (rows 1 to 4) and two under 8(b) (rows 5 and 6). Section 9(a) had three (rows 7 to 9).
- Eight is wrong. The release-slip report (`docs/reports/20261222_0615_release_slip_fixes.md`, review flag 5, line 315) says "8 checks deleted (section 8: 5, section 9(a): 3)". The section 8 count there should be 6. The read-only follow-up (`docs/reports/20261222_1600_readonly_followups.md`, F1) gives nine, which is right.
- The deletion is disclosed only in the commit message. Nothing in `docs/progress.md`, `docs/mpvi_decisions.md` or `docs/design_plan.md` records approval of removing the tests. M996 records the removal of `_settle_release` only. The review flag says "not approved by you". I found no later record that David approved it.

## 3. Check 2

### 3.1 Which check 2

- **Check 2 of `experiments/perception_postplace_test.py`** (the current file): "a release is recognised at the start of opening, from the gripper target (row M992)". It does **not** call `clear_viewpoints`. Its setup: the fingers close on the beaker with the gripper target at 0.0 and stop; then one tick with the target open gives exactly `[RELEASE]`. Its assertions: the beaker is not held; its estimate is the pad plus the grasp offset (1e-9); its sd is slip_sd_m; the notes say `release_by_target` and not `finger_opening_5mm`.
  - It tests robot code. `go_t` calls `sim.rm.step`, which is `RobotMoves.step` (`src/perception/robot_moves.py`, line 184), through the grasp and release branches.
  - Limits: the hand tuple has no pad frame, so the frame-based grasp offset (M1000) and release sd (M1001) are not exercised here. The offset is read from the estimate right after the grasp, so this check shows the release keeps the grasp offset; check 7 tests the offset's value against the beaker's true base point.
  - No change is needed.
- **Check 2 of `experiments/perception_robot_moves_test.py`** is the one that calls `fus.clear_viewpoints(name)` (line 141). Review flag 6 of the Dec 22 release-slip report says the same. I take this to be the check meant. Its name is "2. the estimate starts from the hand-based position and is updated by fusion, not replaced by the resting sightings".

### 3.2 What it does today, in plain words

1. It makes a beaker at (0.30, 0.10, 0.90) with sd 0.03 and a first viewpoint from the camera pose `CAM`.
2. It sets the beaker unsettled by hand, presses the pad into it for three ticks with three sightings (checks that a press is not resting), then calls `fus.clear_viewpoints(name)` itself, with the comment "a drop clears the object's viewpoints (row M996)".
3. It sends three resting sightings, 5 cm off the hand-based position and from `CAM`. The first counts as new evidence, the repeats from the same camera do not, and the beaker settles.
4. It asserts the estimate starts at the hand-based position, is not the resting spot, and is within 1 mm of the inverse-variance mean of the hand-based position (sd 0.03) and the first look.

### 3.3 Why this does not test the robot's code

- The drop never happens. The test sets `unsettled` by hand and never holds the beaker, so no drop event, no `drop:<reason>` look and no drop sd (z / reach_sd_n) are involved.
- The robot's drop code is what should clear the viewpoints (M1003). This test clears them itself, so the test would pass if the robot's drop code never cleared them.
- What it does exercise is `RobotMoves._resting` and `PerceptionFusion.reseed` (the settle step, M993). That is worth keeping, but the drop's clearing is not tested here.
- The drop-clearing itself is already tested: `experiments/perception_release_slip_test.py`, A6, "drop: the drop clears the viewpoints", drives a real grasp and drop through `RobotMoves.step`.

### 3.4 The real code path

| Step | Real function | File and line |
|---|---|---|
| Per-tick entry | `RobotMoves.step(t, name, hands, seen, slip_seen)` | `src/perception/robot_moves.py:184` |
| Drop (pressure, past width, camera slip) | `RobotMoves._held_tick`, the `if reason is not None:` branch: release at pad + grasp offset, sd = max(slip_sd_m, pad z / reach_sd_n), then `self.fusion.clear_viewpoints(name)` (row M1003), `set_unsettled(True)`, `set_look_needed(True, "drop:<reason>")` | `src/perception/robot_moves.py:309` onward; the clear call is at line 366 |
| Settle (resting looks) | `RobotMoves._resting`, which calls `self.fusion.reseed(name, list(st.run))` at settle_count 3 within settle_radius_m 1 cm | `src/perception/robot_moves.py:294` |
| Fusion of the resting looks | `PerceptionFusion.reseed`, with the 3 sd gate and the same-viewpoint rule | `src/perception/fusion.py` (reseed follows `_same_viewpoint`) |
| The clear | `PerceptionFusion.clear_viewpoints(name)` | `src/perception/fusion.py:249` |

The other `clear_viewpoints` calls in the real code are the grasp (`robot_moves.py:264`), the push (`:283`) and the release (`:339`).

### 3.5 How it should be written (text only, not applied)

Function under test: `RobotMoves.step` (through the drop branch of `_held_tick`, line 366, and then `_resting`, line 294, and `fusion.reseed`). The test must not call `clear_viewpoints` itself.

Setup:
1. `fus, name = make_object(est=EST0, sd=0.01)`; `rmv = RobotMoves(fus)`; `sim = Sim(rmv, name)`; `o = fus.objects[name]`.
2. `grasp(sim, pad_g)` with `pad_g = (EST0[0], EST0[1], BENCH_Z + 0.05)`, as section 4 does. Assert GRASP is in the events. Set `offset = o.estimate - pad_g` (read right after the grasp).
3. `p_last = pad_g + (0, 0, 0.20)`; `ev = sim.go(p_last, GRIP, 0.0)`. This is a real pressure drop.
4. `start = o.estimate.copy()`; `start_sd = o.sigma_m`.
5. Resting looks: `base = EST0 + (0.06, 0, 0)` (as now). Use the same sequence as the current check: one look 2 mm from `base`, then two looks 5 cm from `base` (`sighting(base + [0, 0.05, 0])`), then one more 5 cm look, each with `seen=[...]` and the hand far away (`np.array([0.9, 0.9, 0.95])`, `OPEN`, force 0.0).

Assertions:
- A. `ev == [f"{DROP}:pressure"]` (after step 3).
- B. `o.viewpoints == []` right after the drop (the real call at `robot_moves.py:366`).
- C. `o.unsettled` and `o.look_needed` and `o.look_reason == "drop:pressure"` after the drop.
- D. `np.allclose(start, p_last + offset, atol=1e-9)`: the drop places the beaker at the hand plus the offset.
- E. `abs(start_sd - max(slip_sd_m, p_last[2] / reach_sd_n)) < 1e-12`: the drop's sd formula.
- F. After the first three looks (2 mm, then 5 cm, 5 cm): `o.unsettled` and `SETTLED` not in the events (two sightings in a row are not enough; the far one restarts the run). Keep this sub-check as now.
- G. After the third 5 cm look: `SETTLED in ev` and `not o.unsettled`.
- H. `not np.allclose(o.estimate, start, atol=1e-9)`: the first look after the drop moved the estimate, so it counted as new evidence.
- I. `float(np.linalg.norm(o.estimate - wmean)) < 1e-3`, where `wmean = (start / start_sd**2 + look_pos / look_sd**2) / (1/start_sd**2 + 1/look_sd**2)`, `look_pos = look[0].pos` and `look_sd = look[0].sigma_m` (read from the item, not typed in).
- J. `len(o.viewpoints) == 1`: the repeats from the same camera pose added no evidence.

What this discriminates: if the drop did not clear the viewpoints (B fails), the first look is from a viewpoint already used, so it is not fused, and H and I fail. That is the bug this check is for.

Caution: with the real drop sd, `start_sd` = 1.15 / 2 = 0.575 m (pad z 1.15 m). The look then carries almost all the weight, so I would be close to the look itself and cannot tell "mean" from "replace". See Needs a decision, item 1.

## Needs a decision (David)

1. **The drop's uncertainty in the rewritten robot_moves check 2.** Options: (a) keep the real drop sd (0.575 m here), so the expected value is almost the look itself; the viewpoint test (B, H, J) still discriminates, but the "mean, not replace" test (I) does not; (b) after the real drop, set the object's sd to 0.03 with `fus.set_position` in the test, labelled as a test-only value, so the mean is informative. I have not chosen; it is a number.
2. **A replacement for deleted check 9 (release onto the hotplate, exported as `supported_by hotplate`).** It is not covered now. Coverage needed: `set_place_destination("hotplate")`, then the release, then `_export`, then the record is hotplate. Should it be added? My recommendation is yes, as a new check in `perception_release_slip_test.py`.
3. **Whether to accept the removal of the nine checks, and to record it.** It was not approved and no decisions-log row records the test removal. Option: a dated note in M996 or a new row.
4. **Whether to rewrite robot_moves check 2 at all, or to leave it and add a note.** Both options are for David; the change to the test is the manager's to brief.
5. **The comment in robot_moves check 2 cites M996 for the viewpoint clear; it should cite M1003.** A comment change; left as is.

## Noticed, not changed

- `experiments/perception_postplace_test.py`, lines 1 to 8: the docstring lists only check 1 (the camera housing). Sections 2 to 7 and 9 are not listed.
- `experiments/perception_postplace_test.py`, line 329: the comment "(as the removed section 8 had it)" refers to deleted code.
- `experiments/perception_robot_moves_test.py`, line 137: the comment cites M996; it should be M1003 (see item 5).
- `docs/reports/20261222_0615_release_slip_fixes.md`, line 315: "8 checks deleted (section 8: 5, section 9(a): 3)" should read 9 checks (section 8: 6, section 9(a): 3).

## Could not establish

- Whether the old values in section 1 (all nine passing at 5a13f1ba) are right today: I did not rerun that commit. The values come from `docs/reports/20261222_1600_readonly_followups.md`, F1.
- Whether `perception_robot_moves_test.py` check 2 passes on main today. The read-only follow-up (F2) reports it passing at 26a3a023; main at 27208d60 was not run.
- Whether David approved the test deletion. I found no record; only the review's "not approved by you".
- The current postplace log (`data/logs/p2before_20261224_perception_postplace_test.log`) shows `PASS`, `=== exit 0 at 00:10:39`, and sections 1 to 7 and 9 only (no section 8). I read it; I did not rerun it.

## Technical block

- Repo: `/home/vboxuser/projects/openarm-tracer-sim`, branch main, HEAD 27208d60. No file changed except this report.
- Deletion commit: 5dd18133 (2026-12-22, removes 9 `check(...)` lines in sections 8 and 9(a), changes 1 line "2. estimate equal to the pad" to a new expectation). Function removal: 700271c4 (`_settle_release` removed; the tests then crashed on the missing name). Function added: 1c2c94aa (M995).
- Counts: section 8 = 6 checks (8(a) 4, 8(b) 2); section 9(a) = 3; total deleted = 9.
- Rows: M995 (protected; partly withdrawn), M996 (removed `_settle_release`; record = plan destination), M999 (surface order restored), M1001 (release sd), M1003 (viewpoint clears at grasp, release, push, drop), M1000 (grasp offset), M994 (support surface order).
- Robot-code call sites of `clear_viewpoints`: `src/perception/robot_moves.py` lines 264 (grasp), 283 (push), 339 (release), 366 (drop). Definition: `src/perception/fusion.py:249`.
- Current check 2 of `experiments/perception_postplace_test.py`: tests real `RobotMoves.step`; no clear call; no change needed.
- Check 2 of `experiments/perception_robot_moves_test.py` (line 141 `fus.clear_viewpoints(name)`): tests fusion settle, not the drop; rewrite text in section 3.5.
- Replacement coverage: `experiments/perception_release_slip_test.py` A1 (destination to "resting on"), A5(a) (drop placement), A6 (clears at grasp, release, push, drop via real code).
- Tests run: none. Log read: `data/logs/p2before_20261224_perception_postplace_test.log` (exit 0, PASS).
