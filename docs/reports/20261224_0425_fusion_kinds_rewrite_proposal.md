# Proposal: rewriting the checks of perception_fusion_test and perception_kinds_test that depend on the removed 5-empty-looks rule

Written for: David, to approve each replacement before anything is edited. Read-only task (Part A6 of the Dec 24 brief): no repository file was changed except this report.

## Plain-language summary

Two tests crash on the same missing field, `empty_count` of a fusion object. Rows M948 to M953 (Dec 20) removed the old rule that counted five "empty looks" at an object's spot, flagged the object "uncertain" and then merged it with a sighting elsewhere. Today the fusion only asks for a look; a clear look decides "moved" or "lost" (M950).

I ran both tests in a scratch copy of main (`~/scratch/a6`, commit e5ddbe1b) with every crashing check caught, so the rest ran.

- `perception_fusion_test`: 32 checks, 25 pass. Seven depend on the removed rule: 3 crash and 4 fail. All seven are listed below.
- `perception_kinds_test`: 56 checks, 55 pass. One depends on the removed rule (it crashes).

For each of the eight I propose a replacement whose expected value is cited from the text of M948 to M953. I ran every proposed replacement against the current code in the scratch copy: all eight pass. Nothing was edited in the repository.

## 1. What the two tests do today (raw)

| Test | Tree and commit | Exit | First error |
|---|---|---|---|
| perception_fusion_test | main checkout, e5ddbe1b | 1 | AttributeError: 'WorldObject' object has no attribute 'empty_count' |
| perception_kinds_test | main checkout, e5ddbe1b | 1 | same |

With crashes caught (scratch, run through that tree's run_capped.sh; script `skipcrash.py` wraps each statement-level `check(...)` in try/except and prints CRASH):

- fusion: logs `~/scratch/a6/data/logs/dec24/perception_fusion_test_skip_*.log`; 25 ok, 3 CRASH, 4 FAIL.
- kinds: `perception_kinds_test_skip2_*.log`; 55 of 56 passed, 1 CRASH.

## 2. The eight checks, one by one

Rules used for the expected values (from `docs/mpvi_decisions.md`):

- M948: "update() no longer counts empty spots and never merges an object or declares it moved or lost: it only asks for a look (M949). The 'uncertain' moved flag is gone: moved_flag is None or 'moved' (set by a MOVED look, M950)."
- M949: the look triggers. (1) "unknown_sighting": an unclaimed sighting of the same kind within near_m of a known object. (2) "not_found": "the object's spot is in view and nothing claimed it (a held or lost object is not asked)". A trigger changes no position and no status.
- M950: only a clear look decides; a clear look on a bare spot with a nearby unknown same-kind sighting is MOVED (merge), otherwise LOST.
- M952: near_m = 0.15 m.
- M953: a lost object has status "lost"; "status lost after a clear look only".

Common scene: `scene()` = one beaker sighting at x = 0.5, spot test says every spot is in view. The other sighting is at x = 0.9, which is 0.4 m away and therefore farther than near_m (0.15 m), so it never triggers "unknown_sighting".

| # | Test and check (section) | Today | Why it depends on the removed rule | Proposed replacement (same setup) and the expected value, with its source |
|---|---|---|---|---|
| 1 | fusion (d): "4 empty frames and a sighting elsewhere: both kept, flagged uncertain" | CRASH (the check's own detail text reads `empty_count`; the flag test would also fail) | expects moved_flag "uncertain" and reads empty_count | After the 4 frames: two beakers; `beaker_0` still at x = 0.5; `moved_flag is None`; `look_needed` and `look_reason == "not_found"`. Source: M948 (never merges, no "uncertain", moved_flag None); M949 trigger 2 (spot in view, nothing claimed it). |
| 2 | fusion (d): "both hold (5 empty frames, a sighting elsewhere): the object moves there, one object left" | FAIL | expects the automatic merge (rule d) after the 5th empty frame | After the 5th frame: still two beakers; `beaker_0` at 0.5; `moved_flag is None`. Source: M948 ("never merges an object or declares it moved"; the automatic merge of rule (d) is superseded). Moving now needs a clear look (M950): that case is already tested in `perception_look_result_test.py`, check 1 ("bare spot + unknown same-kind sighting nearby -> moved"). |
| 3 | fusion (d): "a second object seen alongside before is never merged: both kept, the first flagged uncertain" | FAIL (2 objects, flag None) | expects the "uncertain" flag | Two beakers; `beaker_0` at 0.5; `moved_flag is None`; `look_reason == "not_found"`. Source: M948, M949 trigger 2. |
| 4 | fusion (d): "empty spot but no sighting elsewhere: not moved, flagged uncertain" | FAIL | expects the "uncertain" flag | One beaker; `status != "lost"`; `moved_flag is None`; `look_needed` with `look_reason == "not_found"`. Source: M948; M953 ("status lost after a clear look only"); M949 trigger 2. |
| 5 | fusion (d): "spot out of view: never counted empty, not moved" | FAIL | expects "uncertain" and `empty_count == 0` | Spot test says nothing is in view: two beakers; `status != "lost"`; `moved_flag is None`; `look_needed` False. Source: M949 trigger 2 requires the spot to be in view. Matches check 4 of `perception_look_result_test.py` ("an object out of view for 10 frames is not lost, not moved and not asked for a look"). |
| 6 | fusion (d): "old spot still sighted: never moved (empty count resets on each match)" | CRASH (`empty_count`) | reads empty_count | Both beakers sighted every frame: two beakers; `beaker_0` at 0.5; `moved_flag is None`; `look_needed` False (a claimed object is not "not_found"). Source: M948; M949 trigger 2 ("nothing claimed it"). |
| 7 | fusion (f): "with no spot test (a fixed kind) an object missed 11 frames is never counted empty or moved" | CRASH (`empty_count`) | reads empty_count | Hotplate, `visible_spots_fn = None`, 11 empty frames: `moved_flag is None`; `look_needed` False; `status != "lost"`. Source: M948/M949; the "None means no spot is ever checked" rule is in the `fusion.update` docstring (M949 trigger 2 needs "in view"). My reading, not a quoted line of M948 to M953: David to confirm. |
| 8 | kinds, line 376: "a fixed kind is never 'seen empty' (row M922): the hotplate is not flagged moved after being missed" | CRASH (`empty_count` in the condition and in the detail) | reads empty_count | One hotplate object in the kinds fusion after the missed frames: `moved_flag is None`; `look_needed` False; `status != "lost"`. Same source and the same reading as 7 (source.py:905 passes `spots = None` for a fixed kind, row M922). |

## 3. Results of the proposed checks against the current code

Scratch file `~/scratch/a6/experiments/a6_candidates.py` (checks 1 to 7) and a scratch edit of the kinds test (check 8):

- Checks 1 to 7: ALL OK (log `~/scratch/a6/data/logs/dec24/a6_candidates_cand_*.log`).
- Check 8: kinds test 56 of 56, exit 0 (log `perception_kinds_test_cand8_*.log`); observed `('confirmed', False, None)` = status, look_needed, moved_flag.

These runs only show that the proposals are consistent with the code today. The expected values come from the M948 to M953 text above, not from the observed output.

## 4. Other items in the two files that mention the removed rule (comments, not checks)

- `perception_fusion_test.py`, docstring lines 3 to 4 and the section header `print("(d) moved: both conditions, both kept until then")`, and the comment "frames 2 to 5: a sighting 0.4 m away, the old spot empty": they describe the removed rule. They would be renamed with the replacements.
- `perception_fusion_test.py` (f) header says "a fixed kind has no 'moved' rule": still true.
- `perception_kinds_test.py` line 368 comment "the hotplate (a fixed kind) is never counted moved even when its spot looks empty": still true; the word "empty" there is about the spot test, not the removed count.

## 5. Overlap with an existing test

`perception_look_result_test.py` check 8 already covers "the old 5-empty-looks rule is gone: 8 frames of an empty spot in view with a sighting elsewhere give no moved, no uncertain, no merge; no empty_count field; the spot asks for a look (not_found)". Replacements 1, 2 and 4 repeat part of that on the fusion test's own scenes. David may prefer to drop some of them instead of rewriting.

## Needs a decision (David)

1. Approve, change or reject each of the eight replacements (table, section 2). Nothing is edited until then.
2. Replacements 7 and 8 rest on my reading that a fixed kind (no spot test) asks for no look. Confirm.
3. Whether to drop replacements 1, 2 and 4 because `perception_look_result_test.py` check 8 covers the same rule.

## Noticed, not changed

- None beyond section 4.

## Technical block

- Tree: `/home/vboxuser/projects/openarm-tracer-sim`, main, e5ddbe1b. Scratch worktree `~/scratch/a6` (detached e5ddbe1b; deps, assets/private and .venv symlinked, never copied). Removed after the task.
- Each run used the run_capped.sh of the tree it ran in (CAP_GB=2).
- Scratch tooling: `skipcrash.py` (try/except around each statement-level check), `a6_candidates.py`.
