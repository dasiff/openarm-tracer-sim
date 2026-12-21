# Rule-based decoder task: already built (M866, M867); nothing rebuilt

Date: 2026-12-21. Written for: David.

## Finding
The decoder this task describes was built on Dec 20 (commit 71d567d6, row M866) and changed on Dec 21 at your request (commit 46fae142, row M867). Building it again would undo M867, so I built nothing and made no code change.

## Where the task text and the repo differ
| Task text | Repo today | Why |
|---|---|---|
| DECODER_PATTERNS table (verbs, preps, plan) in src/task_config.py | models/instruction_grammar.json, rules like "(put\|place) {x} (on\|in) {y}"; DECODER_CFG has grammar_file, learn, pending_file | M867: you chose a data file so phrasings are added without code |
| Test in tests/test_instruction_decoder.py | experiments/instruction_decoder_test.py (74 checks) | project rule: tests are experiments/<name>_test.py, listed in run_tests.sh |
| Decoder first, LLM fallback, no API call on decoded path | Same, in src/mpvi_planner.py | M866 |

## Checkpoints
1. Decoder output on six sentences (put/place, move, pick up/grab, with and without articles): four segments for place and move (nav beaker, pick up the beaker, nav hotplate, place the beaker on the hotplate), two for pick. "pour the water into the beaker" gives None (no rule), as the grammar has no pour rule.
2. Not run: comparing with the cached LLM reply was not repeated; the existing test file covers the plan shape. Open if you want the diff.
3. Targeted tests, venv, exit 0: instruction_decoder_test 74/74, llm_calls_test 35/35, mpvi_postprocess_test 54/54. Logs data/logs/*_dupcheck.log.

## Needs a decision
- Do you want the DECODER_PATTERNS table in config anyway (reverting M867), or is the JSON grammar the final form? 
- Do you want a pour-style rule added to the grammar (one JSON line) as the extensibility example?
