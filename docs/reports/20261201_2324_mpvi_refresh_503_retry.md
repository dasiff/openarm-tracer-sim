# mpvi_text_test refresh: temporary server errors retried like rate limits (M368 note); refresh run and no-change rerun (run b)

Date 2026-12-01. Decision (David, 2026-12-01, M368 dated note): a 503 UNAVAILABLE is treated like a rate limit (wait 60 s, retry up to 3 times per call). The same for the other temporary server errors. Stop and report if a call still fails after the retries.

## What changed (commit with this report; code commit before it)

- `experiments/mpvi_text_test.py`: the retry rule now treats these as rate limits (60 s, up to 3 retries per call): 429 and RESOURCE_EXHAUSTED (as before), quota (as before), and the temporary server errors 500 (INTERNAL), 502 (BAD_GATEWAY), 503 (UNAVAILABLE, "high demand"), 504 (DEADLINE_EXCEEDED), and any message that says "try again later". Daily quota (LLMDailyQuota) is still not retried.
- `docs/mpvi_decisions.md`: dated note added to M368 (the open question is answered).

## Run 3: the refresh (log data/logs/mpvi_refresh_3_20261201_2252.log, out scratch/4d5f/mpvi_c, exit 1)

- The first live call (the checker's VLM at segment 1, gripper_closed) got 503 three times; each time the rule waited 60 s and retried (retry 1/3, 2/3, 3/3). The fourth attempt succeeded: the VLM said YES, the oracle PASS, agree.
- The second live call (the VLM at segment 3, gripper_opened) succeeded: the VLM said NO, the oracle PASS, DISAGREE. The pipeline stopped the plan at segment 4/4 ("the VLM says NO: the task is not complete"; no retry: the beaker is not in the left hand).
- Result: REFRESHED: 2 Gemini replies recorded (stored in experiments/llm_cache). The test's exit 1 is from its own pipeline checks (the episode outcome, the VLM-versus-oracle disagreement), not from a service error.

## Run b: no-change rerun (log data/logs/mpvi_refresh_b_20261201_2307.log, out scratch/4d5f/mpvi_d, exit 1)

Expected: no live calls, the same replies from the store. Actual: not a replay.
- The planner reply came from the store (key d4d9caeda5a5), as expected.
- The sampler drew different stances: seed 272818910 (run b) against 811929025 (run 3). The seed is taken from the clock when the test does not pin it, so the stances, the rendered images and the VLM cache keys differ. The run therefore made live calls: 2 attempted.
- Live call 1: 503 UNAVAILABLE three times, each followed by the 60 s wait and retry (3 of 3 used), then it failed. The checker call failed, so the episode stopped at segment 4/4 with PLAN_FAILED ("checker call failed ... 503 UNAVAILABLE"). The test reports this as GEMINI UNAVAILABLE.
- Live call 2: succeeded and was stored: REFRESHED: 1 Gemini reply recorded.

## Stop and report

Per the brief: a call still failed after the retries, so the rerun stops here; no further retries were made. The retry rule worked (3 of 3 waits per failing call), but the service did not recover within the retries for the call in run b.

## Stored replies (commit 04915d6, separate from the code)

Three new reply pairs in experiments/llm_cache: f59adad0... and c0d19b40... (run 3 and run b, the VLM replies), and d45d0455... (run 3). Their keys include the rendered image, so they only match a run with the same stance.

## Open issues (for David)

1. The test does not pin the sampler seed, so a rerun draws different stances and misses the stored replies. The no-change rerun (run b) cannot pass until the seed is pinned (for the refresh: `--sampler-seed` or the test's own seed) or the cache keys stop depending on the image. This is a test design choice: not changed here.
2. The refresh's pipeline result (the VLM says NO at segment 4 while the oracle says PASS, in run 3) is a real disagreement between the checker and the oracle. It is reported, not fixed.
3. Run b stopped on a 503 after three retries. Whether the retry count should be higher for 503 is David's call; the brief set 3.
4. The rule uses the substrings 500/502/503/504 in the error text. A message that mentions those numbers for another reason would also be retried (none seen in these runs).

## Commits

- Code and M368 note: the commit "M368 dated note (David 2026-12-01): ..." (before the runs).
- Stored replies: 04915d6.
- This report: committed with the progress entry.
