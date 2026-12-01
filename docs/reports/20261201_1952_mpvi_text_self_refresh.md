# mpvi_text_test refreshes its own Gemini replies: two live runs, both stopped by a 503

Date 2026-12-01. Code: bb2f841 (the self-refresh rule, as briefed by David 2026-12-01) and f86d736 (the refresh report counts live calls attempted and failed; no change to the rule). Nothing pushed. No reply was stored, so experiments/llm_cache is unchanged (2 files).

## What was asked

Make experiments/mpvi_text_test.py fetch any missing Gemini reply live (cache_or_live by default), with live calls 15 s apart; quota or rate-limit errors wait 60 s and retry up to 3 times; a live call that still fails ends the test with a separate "GEMINI UNAVAILABLE" message; a REFRESHED line says what was fetched. --mode cache_only replays as before.

## What happened

Run 1 (`--out scratch/4d5f/mpvi_a`, log `scratch/4d5f/logs/MPVI_refresh_1.log`), start time not recorded, exit 1:
- The planner reply was served from the store.
- The VLM checker call for segment 1 (gripper_closed, eagle_cam) got `503 UNAVAILABLE` ("This model is currently experiencing high demand") after 1 try. The 503 is a server overload, not a rate-limit or quota error, so the 60 s retry rule did not apply.
- The episode became PLAN_FAILED at segment 2/4 (Pick up the beaker), so the test's pipeline checks failed as a consequence.
- The test printed `GEMINI UNAVAILABLE: checker call failed: ...` as the brief requires.
- The report then said "no live call: every reply was stored", which was wrong: one live call had been made and had failed. Fixed in f86d736.

Run 2 (`--out scratch/4d5f/mpvi_b`, log `scratch/4d5f/logs/MPVI_refresh_2.log`), started 19:42:55 with the fixed report, exit 1:
- The same VLM call (segment 1, gripper_closed) got the same `503 UNAVAILABLE` after 1 try. The planner reply again came from the store.
- The report now reads: `live calls attempted: 1, failed: 1`.
- Same PLAN_FAILED at segment 2/4 and the same GEMINI UNAVAILABLE line.

## Checks in run 2

| Check | Result |
|---|---|
| GEMINI UNAVAILABLE (separate message, key removed) | FAIL, as briefed |
| stored replies match the current scene (no cache miss) | PASS |
| plan has pick and place, each after a navigation | PASS |
| no keyword disagreement | PASS |
| episode outcome SUCCESS, every segment done | FAIL (PLAN_FAILED at segment 2/4, caused by the 503) |
| grounded objects | FAIL (only the beaker was grounded; caused by the failed episode) |
| log has the planner call then one VLM call per deciding check | FAIL (only the planner call; the VLM call failed before logging a reply) |
| every deciding check has a VLM verdict beside the oracle's | FAIL (the VLM verdict is ERROR) |
| each deciding check took its image on its own tick | PASS |
| drop monitor: no drop, no error | PASS |
| place's return to home is its own log line | FAIL (the place never ran) |

The failures after the first check follow from the 503. The test did not fail for a reason of its own. Run 1 showed the same pattern.

## What is not verified

- The refresh path has not fetched a reply successfully, so the self-refresh rule is untested end to end. The rate-limit wait and retry, and the 15 s pacing between live calls, are not exercised by these runs.
- Run b (a second run with no changes, expected to make no live calls and pass from the stored replies) has not been done, because it needs a successful refresh first.

## Decision for David (not built)

Should a `503 UNAVAILABLE` ("high demand") from Gemini count as a rate limit, so the test waits 60 s and retries up to 3 times like a 429 or quota error? The brief names only rate-limit and quota errors. Until this is decided, the test ends with GEMINI UNAVAILABLE on the first 503, which is the brief's behaviour. Either answer is a small change to the retry rule in experiments/mpvi_text_test.py.

## Commits

- bb2f841: the self-refresh rule and the GEMINI UNAVAILABLE check (test only).
- f86d736: the refresh report counts live calls attempted and failed.
- This report and the M368 decision row, committed together.
