# Design: stance area, shared look routine, survey setting and prioritized search list

Date: 2026-12-20, 01:37 UTC. Docs only: no code, no config value, no behaviour change, no full test suite, not pushed.

Written for: David (design decisions); the team reading the design plan.

## Summary

David's decisions of 2026-12-19 are now written into the design plan as section 22, with decision rows M866 to M877 in the decisions log. The section covers four ideas:

- **Stance area.** Far from the objects, the robot works out a set of stances that still work anywhere inside each object's uncertainty zone, computed by formula rather than search. While driving it heads for the middle of that set.
- **Shared look routine and knowledge base.** One look routine fills the knowledge base from the fake detector, and one lookup asks where an object is. A setting chooses between "survey" (look at everything the plan names before the first move) and "find as we go" (look when a step comes up).
- **Position-unknown grouping.** Stance grouping must accept objects whose position is not known yet, so both settings work.
- **Prioritized search list.** When an object is not where expected, the robot searches places in ranked order, with "checked and empty" marks and a visible or needs-opening status for each place.

All numbers are PROVISIONAL. The open points are listed under "Needs a decision" and none of them is decided.

## Commits (branch design-stance-area-survey, worktree ../openarm-tracer-sim-design-stance-area, from main 3cc3b43a)

- 8f0d2f49: progress entry (task started).
- f8e1f297: design section 22, decision rows M866 to M877, cross-references in sections 13 and 17.7.
- This report and the progress summary: committed in the next commit (see docs/progress.md).

Files changed: docs/design_plan.md (new section 22; one status line in section 13; one status bullet in section 17.7), docs/mpvi_decisions.md (rows M866 to M877), docs/progress.md, this report.

## What the code has today (checked 2026-12-20, file:line)

- Knowledge base: `src/world_model.py:79` (Entry: name, kind, phrases, position, found, last seen; no uncertainty field), `:129` (WorldModel).
- Lookup by phrase: `src/grounding.py:53` (resolve; exact match, no uncertainty, no time).
- Refresh at dispatch: `src/grounding.py:211`.
- Search stub: `src/grounding.py:81-87` (returns not_implemented); the stop message `:167-170`.
- Replan on a new or moved object: not in `src/orchestrator.py`. The moved-object rule is in `src/perception/fusion.py:16-18` only. Route replans (`src/nav_follower.py:139-141`) are for the drive.
- Fake detector: `src/perception/detector.py:91`; perception source `src/perception/source.py:53`, `:273`; switch `src/world_model.py:505`.
- Look-route viewpoints: `src/viewpoint_plan.py:287` (planning only; computed on each call; not stored at map build; not wired). The look itself (M580) is not built.
- Fast-check trigger: `src/perception/fastcheck_trigger.py:33` (built, not wired).
- Edge regions (M300): `src/usable_edges.py:27`, `src/edge_sampling.py:91`, `:122`; `src/stance_select.py:403`.
- Analytic reach band: `src/stance_sampling.py:86` (draw_batch), `:29` (outer_limit_m); limits `src/task_config.py:703-704`.
- Corridor: `src/stance_score.py:289` (world frame); exact check heading-relative at `src/stance_score.py:655`.
- One stance for the plan: `src/stance_select.py:406`; "shared" or "repositioning needed": `src/reach_model.py:274-295`.
- Pick target from simulator truth (M861): `src/mpvi_modules.py:292-297`.
- Named map areas: `src/fixture_map.py:70`; lab map `data/safety_filter/lab_map.json` has 23 fixtures including bench_top, back_counter_top, hood_worktop, cab_body. No closet and no shelf.
- Cabinet and shelf stances: not built (`src/task_config.py:725`).
- Frontier exploration: not built.
- Survey and find-as-we-go settings, expected-effects update, arrival lookup check: not built.

## Findings that need David's attention

- The Nov 9 rule (drive to the middle of the area) and the Dec 14 rule (heading-relative corridor) have no row in `docs/mpvi_decisions.md`. The Dec 13 report lists the corridor frame as open. Row M868 records David's 2026-12-19 restatement; the Dec 14 corridor rule is written as the brief states it, flagged.
- The commit criteria: the repo has the Dec 11 wording (section 17.7, restated by M561 on Dec 12) and no Dec 14 row.
- The paper's passage E11 and the Appendix D schema (`src/mpvi_schemas.py`, Segment) have no "area" field. The only place field today is the navigation segment's target (`src/mpvi_schemas.py:54`). The place for a manipulation step needs a field or a rule. Not in excerpts, ask David.
- E11 says the knowledge base is queried first and search runs only when the location is unknown. "Find as we go" as briefed calls the look when the step comes up. The difference is open (Needs a decision).
- The lab map names no closet and no shelf, so those rows of the likelihood table have no places to match yet.
- Look-route viewpoints are computed on each call. The brief says "computed when the map is built": a new requirement, open.
- The knowledge-base entry has no uncertainty field; the uncertainty is kept in the fusion.

## PROVISIONAL numbers

| Number | Value | Unit | Status |
|---|---|---|---|
| Uncertainty zone width | 2 standard deviations | none | inherited from the exact check |
| Inner reach limit | 0.0497 m | m | inherited, `src/task_config.py:703` |
| Outer reach limit | 0.89 m (r0 + 2 x sr) | m | inherited, `src/task_config.py:704`, M299 |
| Pedestal height range | 0.05 to 0.25 m | m | inherited, M299 |
| Heading spread for the sampler | 15 deg | deg | inherited, M301 (proposed, not confirmed) |
| Speed target while driving | 0.1 s per update | s | existing target; not measured |
| Drive speed for the look cost | 0.3 m/s | m/s | inherited, `src/task_config.py:629` |
| Look time per place | 5.0 s | s | new starting value |
| Checked-and-empty expiry | 300 s of sim time | s | new starting value |
| Likelihood table | beaker bench 0.60, cabinet 0.25, closet 0.10; hotplate bench 0.90; thermometer bench 0.40, cabinet 0.30, closet 0.20 (others as in section 22) | 0 to 1 weights | new starting values; David reviews |
| Certainty criterion | 2 cm | cm | inherited from the Dec 11 rule |
| Fast-check movement threshold | 10 mm | mm | existing (M751) |

## Needs a decision (not decided)

- Whether the stance area's size replaces the options-running-out commit criterion (the size measure is not defined yet).
- Survey or find-as-we-go as the default for multi-task plans.
- Whether find-as-we-go looks only after a lookup fails (E11) or every time a step comes up.
- The likelihood table values (starting values above).
- The checked-and-empty expiry time (300 s starting value).
- The look time (5.0 s starting value) and its weight in the cost.
- How the last-seen place combines with the likelihood (strict tiers, or one weighted score).
- Needs-opening places: skipped and reported only, or stop the run; whether they are ranked or left out of the list; whether opening is planned later as a manipulation step.
- The field that names the place for a manipulation step (not in excerpts, ask David).
- Whether the pick updates its target from the detector as the arm closes in (open since Dec 15; reverses M861 for the pick if yes).
- An uncertainty field on knowledge-base entries (interface change).
- How much less older sightings count, and on what time scale.
- The Nov 9 and Dec 14 rules: confirm the wording and whether they need rows.
- The commit criteria's dates (Dec 14 wording not found).
- The uncertainty width and the speed scope of the area.
- Whether look-route viewpoints are stored at map build.
- Whether the survey's flag before the first move stops the run or warns.
- Whether a new or moved object replans the whole plan or only the affected steps.
- Whether frontier exploration starts before or after the needs-opening report.
- Which is built first: the grouping search (section 17.6) or the search list.

## Not done

- No code, no config change, no tests, no full test suite, no push.
- The stance area was not timed. The timing measurement is the first build step.
- The config block is in the design plan, not in `src/task_config.py`.
- No Co-Authored-By line in any commit.
- The running tmux session s12_ov2 (seed 1 with the 1 mm overshoot, M865 regression; log `data/logs/sweep_stall_diag_20261217/s1_overshoot1mm_20261220_012105.log`) was not touched.
