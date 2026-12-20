# Design revision: David's answers of 2026-12-19 (docs only)

Date: 2026-12-20, 02:56 UTC. Branch design-stance-area-survey, worktree ../openarm-tracer-sim-design-stance-area. Docs only: no code, no config, no behaviour change, no tests, not pushed.

Written for: David (design decisions) and the team reading the design plan.

## What changed

- Section 22 of docs/design_plan.md is rewritten with David's answers. Every number is marked PROVISIONAL or "inherited".
- Decision rows M866 to M893 in docs/mpvi_decisions.md replace the earlier M866 to M877. Each row keeps all nine columns.
- Section 12 (the demo sentence about true object poses) is fixed to say exactly: the demo generator's stance search reads true positions as a labelled stand-in until perception completes a pick; demo images and expert arm motions use the truth (row M880).
- Section 17.7 status bullet: the commit rule stays as decided Dec 11 until the room-for-error study has run; the certainty criterion is 2 cm (PROVISIONAL, row M871).
- docs/progress.md: one line for this revision.

## What David decided (recorded as rows)

- Stance area study first, with the room for error logged against the old option count over 30 layouts (M866).
- Stance area by formula, uncertainty width 2 standard deviations, corridor relative to the robot's heading (M867, M869); the driving rule to the middle of the good area (M868).
- The 0.1 s budget covers the whole update, all pieces (M870).
- Certainty criterion: 2-standard-deviation radius of 2 cm or less, PROVISIONAL, relative rule later; last call still fires (M871).
- Look routine and lookup; knowledge-base uncertainty field, zero for truth (M872, M873); no aging; no carry-over between runs (M874, M875).
- Survey as the default for multi-task plans; find-as-we-go only when the lookup fails (M876, M877).
- Expected effects and confirmation by look; flag before the first move (M878).
- Pick keeps the true beaker pose; estimate-versus-truth gap logged (M879). Demo truth and estimate roles (M880).
- Stance grouping accepts "position unknown" (M881).
- Search ranking: named place first, then likelihood divided by cost; last-seen tier removed (M882).
- No new plan field now; a later optional field costs one re-recording of cached plans (M893).
- Likelihood table starting values with an "other" row; checked-and-empty expiry 3600 s; cost in seconds with drive, neck (60 deg/s) and settle time; flat 5 s look time dropped (M883 to M885).
- Viewpoints stored with the map and recomputed when it changes; today computed per call (M886).
- Needs-opening places marked, skipped, reported; fallback order frontier first, then doors, named place opened first (M887, M888).
- Failure rule: warn and continue; no relaxed limits or stop rules (M889). New or moved object: re-resolve, no LLM call (M890).
- Build order (M891). Plans today and the Gemini question parked (M892).

## Findings (flagged, not decided by me)

- The Nov 9 and Dec 14 rules have no decisions-log row in the repository. Rows M868 and M869 record them as David's Dec 19 confirmations.
- The Dec 14 viewpoint decision (M886) has no row either.
- The "detector fix" in the build order: section 18.3 records the mid-height ray and the calibrated uncertainty as built on 2026-12-14, with the coefficient PROVISIONAL. The scope of step one is open.
- The fusion already holds a precision-weighted estimate with a sigma, and its same-viewpoint rule (10 degrees, 0.3 m) is in src/perception/fusion.py:79-90 and :158-159. Nothing was changed.
- Named places: the lab map names no closet and no shelf.

## Not done

- No code, no config value in src/task_config.py, no tests, no build, no timing.
- Nothing pushed. No Co-Authored-By line. The main folder and other worktrees were not touched.
- The settle time (1.0 s), the 3600 s expiry and the likelihood values are starting values for David to review.
