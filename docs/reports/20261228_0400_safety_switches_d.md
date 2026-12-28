# Part D: the three safety switches that are off while their tests expect them on

Date 2026-12-28 (runs 21:27 to 22:14 on 2026-12-27). Read-only: the switches were turned on by a temporary override in a throwaway script (`~/scratch/m5/switch_on.py`, `switch_e2e.py`); no config, test or source was changed.

## 1. What the three switches are and why they are off

| Switch | Where | What on does | Decision row | Off since |
|---|---|---|---|---|
| Step limit (`presend_step_limit`) | `src/task_config.py:1084` (`SAFETY_FILTER_PLUGIN_CFG`) | The filter checks the step the arm can take in one tick (the source's command clipped to 3.33 mrad per joint), not the whole gap between the last sent command and the new one | M940 (David's task 1a, Dec 20) | 2026-12-20, commit bea81a92 |
| Rest latch (`rest_no_cushion`) | `src/safety_filter/config.py` BRAKING | An arm at rest with 0 to 1.33 mm of room to a pair does not latch its stop; it creeps forward into the room | M954 (my fix that night, "PROVISIONAL, David to confirm"; not from a task) | same commit |
| Guard landing push (`guard_landing_push`) | `src/safety_filter/config.py` RESOLVER | After the jump-through guard shortens a step, the first sweep pushes every pair with a shortfall above 0, not only those at or above 0.5 mm | M955 (my fix that night, "PROVISIONAL, David to confirm") | same commit |

**Why they were turned off.** Commit bea81a92 ("Switch defaults to False after checkpoint 1 closed-loop failures ... David to decide"), written by the overnight run, set all three to False with the note "checkpoint 1 closed-loop runs failed with it on (seeds 2 and 3); kept for David's decision" (`docs/progress.md` lines 93 to 94 of the Dec 20 entries; decisions-log notes on M940, M954, M955). The explanation of those failures is in `docs/reports/20261220_2320_checkpoint2_status.md` ("Checkpoint 1 explanation"):
- **Seed 2** failed in both chains: the braking look-ahead latched at rest with the palm 15 to 16 mm above the bench, the sent command was flat for 2 to 3 s, the pick gave up. M954 fixed only the exact-cushion case (room 1.33 mm), not room at or below 0.
- **Seed 3 (and seed 1)**: the held beaker touched the hotplate on OVER; SHORTEN_ZERO held 340 and 990 ticks. M955 cannot act there, because the jump-through guard raises SHORTEN_ZERO before the sweep that M955 changes.
- **Step limit**: the filter checks the candidate clipped to 3.33 mrad (84 to 88 % of ticks at the clip), but the arm's executed step has a median of 0.3 to 0.95 mrad and is 0 on 790 to 1600 ticks per run; checking the executed step is what decision A asked for, and this does not.
The evidence that exists is therefore: those Dec 20 closed-loop runs (checkpoint 1 logs, seeds 1 to 3, on the tree of that date) and the pure tests. A note: the comments next to the two safety_filter switches in `config.py` still say "True (default)" while the value is False (noticed, not changed).

## 2. Tests with the switch turned on (temporary override)

| Test | Switch on | Result | Peak memory | Time |
|---|---|---|---|---|
| `safety_filter_step_limit_test` | step limit | exit 0, all checks (including "the default switch is on") | 2.8 GB | 8 s |
| `safety_filter_braking_rest_latch_test` | rest latch | exit 0, ALL PASS (including "the switch defaults to True") | 2.3 GB | 4 s |
| `safety_filter_guard_landing_test` | guard landing | exit 0, ALL PASS | 2.8 GB | 15 s |

With the shipped (off) defaults each of the three fails exactly one check, the "default is on" check (suite log of 2026-12-26: `FAILED (1): the default switch is on`, `config: the switch exists and defaults to True`, `setup: the switch exists and defaults to True`). So **these three suite failures are only the switch value, not the rule's behaviour**: with the switch on, every check passes.

## 3. Seed 1 with each switch on (whole pick-and-place, camera on, main, 6 GB cap)

| Switch on | Outcome | Place offset | Run time | Peak memory | Compared with the all-off baseline |
|---|---|---|---|---|---|
| none (baseline, Part A run) | SUCCESS | 9.44 mm | 18 min | 4.30 GB | - |
| Step limit | **FAILURE** | 200 mm (no place) | 13 min 39 s | 4.38 GB | the pick fails: "STALL: IN (pick): the hand has stopped for 2.0 s, 78.8 mm from its waypoint, outside the 5 mm stop tolerance", gave up after 2 tries, the place was skipped (M944) |
| Rest latch | SUCCESS | 9.44 mm | 15 min 53 s | 4.36 GB | `summary.json` and `episode_log.csv` **byte-identical** to the baseline |
| Guard landing | SUCCESS | 9.44 mm | 15 min 57 s | 4.31 GB | byte-identical to the baseline |

Reading, with its limits:
- The **step limit does change a clean run, for the worse**: seed 1 passes with it off and stalls in the pick with it on. This agrees with the Dec 20 explanation that the clipped candidate makes the filter hold an arm that is actually free to move.
- The **rest latch and the guard landing push never act in seed 1** (the logs are identical to the byte); they cost nothing there, and they also show nothing there. Whether they help or harm seeds 2 and 3, where the Dec 20 failures happened, was **not measured** here: the brief asked for seed 1 only, and the tree has changed a great deal since Dec 20 (known occluders, M1051, the hotplate as a free body), so those seeds would have to be rerun with each switch on to know.
- Each run is one seed. "Identical" is a statement about this seed only.

## Needs a decision (David)
1. The step limit: keep off (it breaks seed 1), or revisit what it checks (the executed step, as decision A said).
2. The rest latch and guard landing: leave off (no effect seen in seed 1; the tests pass when on), or rerun seeds 2 and 3 with each on to see if the Dec 20 failures are still there.
3. Either way the three tests should stop failing in the suite: edit the expectation "default is on" to the shipped value, or turn the switch on. I changed nothing.
