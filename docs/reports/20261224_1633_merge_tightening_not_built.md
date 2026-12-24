# Part 4 (tighten the clear-look merge, M950): not built, and why

Written for: David. Nothing in `src/` or in any test was changed for this part; the evidence below comes from a scratch copy that was removed afterwards.

## Plain-language summary

The brief asks that a second real object, one that first came into view after the known object was last seen, is never merged into the known object, even when it lies within 0.15 m of the known object's empty spot, and that "a merge happens only for the same object moved".

I could not find a way to do both. In the code (`src/perception/source.py`, `_judge_look`, the loop that begins "row M971 ... an unknown same-kind object born on an ordinary frame since the object was last seen") the only objects that can be merged are exactly those that first came into view at or after the known object's last sighting. That loop is decision **M972** (David, Dec 20; the code comment calls it M971, which is the wrong row number: row M971 is about drops). Its purpose is the case "the object moved while it was out of view, and the detector then saw it at the new spot on ordinary frames". An object that moved looks, to the code, the same as a second object that appeared: both are new objects born after the last sighting. Nothing in the data tells them apart. The only rule that keeps "the same object moved" merging and refuses "a second object" would need a new discriminator, and choosing one is a design decision (the brief says to make none).

Reading the sentence literally (a candidate born after the last sighting is never merged) removes the whole M972 loop. I tried exactly that in a scratch copy and ran the tests:

| Test | Tree and hash | Before | With the M972 loop removed |
|---|---|---|---|
| perception_look_result_test | main c8a959d2 / scratch p4lit (c8a959d2 + edit) | exit 0, 30 PASS | exit 0 |
| perception_fusion_test | same | exit 0, 29 ok | exit 0 |
| forced_moved_hidden_test | same | exit 0, 7 PASS | **exit 1**, 3 of 7 pass: checks 3 to 6 fail (the look says "lost", the beaker stays at the old spot, two beaker objects remain, status lost) |
| forced_end_of_run_test | same | exit 0, 18 PASS | **exit 1**, 17 of 18: "moved 4-6. the report row says moved" fails (row status "found") |

So the literal change makes a beaker that was moved while hidden by the arm end up "lost" with a duplicate object, and it breaks two existing tests that encode M972. The two tests David asked about, `perception_look_result_test` and `perception_fusion_test`, pass before and after because the rule lives in `source.py`, not in `look_result.py` (which only receives the "nearby sighting" as an input): a check in `perception_look_result_test.py` can only call `apply_look` with a scripted candidate, so it could not test the choice of candidate. A new check for the brief's case would belong in a test that runs the source (for example `forced_moved_hidden_test`, whose premise is the opposite case).

Nothing was committed for this part.

## Needs a decision (David)

1. Which rule tells "the same object moved" from "a real second object"? Candidates (none chosen here): (a) keep M972 as it is (a second object that appears after the last sighting and lies within 0.15 m of a bare spot is merged; the existing exclusion for objects co-seen with the known one stays); (b) drop M972 (a moved-while-hidden object is then LOST and a second object appears; the two forced tests change); (c) a new discriminator, for example require the old spot to have been in view and empty on the frames before the new object was born, or limit the merge to the look's own frame; this needs your wording and a number if any.
2. If (b) or (c): the expected values of `forced_moved_hidden_test` (checks 3 to 6) and `forced_end_of_run_test` ("moved 4-6") change, and M972 is superseded.

## Noticed, not changed

- `src/perception/source.py` line ~445: the comment cites "row M971" for the MOVED reading; the row is M972.

## Technical block

- Tree `/home/vboxuser/projects/openarm-tracer-sim`, main, c8a959d2. Before runs (through `experiments/run_capped.sh`, `CAP_GB=4`): logs `data/logs/dec24c/p4_before_*.log`.
- Scratch copy `~/scratch/p4lit` (detached c8a959d2, `deps/`, `assets/private`, `.venv` symlinked); removed with `git worktree remove --force` and `git worktree prune`. The scratch logs went with it; the results are in the table above.
