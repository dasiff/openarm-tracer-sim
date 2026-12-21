# Fresh unknown-word check and the ambiguity gap

Branch `synonym-test`. Encoder all-MiniLM-L6-v2, CPU, offline. Prototypes as in `prototype_test.py` (kind name plus the TUNING half from `split.json`). Threshold fixed at 0.30.

## Gap

**The gap rule is not met by any gap in the grid.** At threshold 0.30, the original ambiguous pair `glass surface` (to beaker, gap 0.339) is still auto-accepted at every gap up to 0.30.

The check below uses the **fallback gap 0.26**, the smallest grid gap with the fewest auto-accepted original ambiguous pairs (1 of 7). It is not a rule-derived value and needs David's decision.

## Word lists and overlap

- `fresh_unknown.txt`: 25 words. **11 are on no earlier list.** On the earlier unknown list (9): bottle, cup, drawer, funnel, jar, lid, mug, shelf, tray. On the earlier known list, i.e. synonyms of a kind, not unknown words (5): burner, flask, glassware, test tube, vial.
- `fresh_ambiguous.txt`: 9 phrases; on the earlier known list: counter, glass, heater, hot plate, lab glass, table, work surface.

## Result at the chosen gap

| check | result (gap 0.26) |
|---|---|
| fresh unknown words wrongly accepted (all 25) | **2 of 25**: burner -> hotplate (0.698, gap 0.262), glassware -> beaker (0.775, gap 0.342) |
| fresh unknown words wrongly accepted (the 11 not on any earlier list) | **0 of 11** |
| fresh unknown words asked | 23 of 25 |
| fresh ambiguous phrases auto-accepted | 6 of 9: glass -> beaker (0.833, gap 0.418), lab glass -> beaker (0.790, gap 0.394), the glass -> beaker (0.724, gap 0.382), hot plate -> hotplate (0.832, gap 0.430), heater -> hotplate (0.734, gap 0.289), table -> bench_top (0.679, gap 0.316) |
| held-out known accepted on the right kind (prototype_grid.csv, threshold 0.30, gap 0.26) | 19 of 30 (63%) |
| original ambiguous pairs auto-accepted (same gap) | 1 of 7 |

## Every fresh unknown word and phrase

Real wrong acceptances (words on no earlier list): **0**. Words the list calls unknown but that are known synonyms: `burner` is on the known list as a synonym of `hotplate`, so accepting it as `hotplate` matches the known list; it is not an unknown word; `glassware` is on the known list as a synonym of `beaker`, so accepting it as `beaker` matches the known list; it is not an unknown word.

| word | kind | best match | similarity | gap | outcome at chosen gap |
|---|---|---|---|---|---|
| flask | unknown (also on an earlier list) | beaker | 0.565 | 0.252 | asked |
| test tube | unknown (also on an earlier list) | beaker | 0.366 | 0.048 | asked |
| vial | unknown (also on an earlier list) | beaker | 0.530 | 0.124 | asked |
| petri dish | unknown | hotplate | 0.401 | 0.060 | asked |
| funnel | unknown (also on an earlier list) | beaker | 0.482 | 0.178 | asked |
| crucible | unknown | hotplate | 0.234 | 0.007 | asked |
| pipette | unknown | bench_top | 0.406 | 0.064 | asked |
| spatula | unknown | hotplate | 0.401 | 0.063 | asked |
| rack | unknown | bench_top | 0.582 | 0.131 | asked |
| sink | unknown | bench_top | 0.416 | 0.001 | asked |
| fume hood | unknown | hotplate | 0.411 | 0.099 | asked |
| shelf | unknown (also on an earlier list) | bench_top | 0.543 | 0.056 | asked |
| drawer | unknown (also on an earlier list) | bench_top | 0.478 | 0.097 | asked |
| cup | unknown (also on an earlier list) | beaker | 0.518 | 0.072 | asked |
| bottle | unknown (also on an earlier list) | beaker | 0.590 | 0.224 | asked |
| jar | unknown (also on an earlier list) | beaker | 0.522 | 0.181 | asked |
| mug | unknown (also on an earlier list) | beaker | 0.586 | 0.103 | asked |
| lid | unknown (also on an earlier list) | beaker | 0.581 | 0.107 | asked |
| stirrer | unknown | hotplate | 0.505 | 0.160 | asked |
| burner | unknown (also on an earlier list) | hotplate | 0.698 | 0.262 | ACCEPTED (wrong) |
| glassware | unknown (also on an earlier list) | beaker | 0.775 | 0.342 | ACCEPTED (wrong) |
| container | unknown | beaker | 0.612 | 0.204 | asked |
| bin | unknown | bench_top | 0.412 | 0.012 | asked |
| cabinet | unknown | bench_top | 0.433 | 0.007 | asked |
| tray | unknown (also on an earlier list) | bench_top | 0.511 | 0.055 | asked |

| ambiguous phrase | best match | similarity | gap | outcome at chosen gap |
|---|---|---|---|---|
| glass | beaker | 0.833 | 0.418 | AUTO-ACCEPTED |
| lab glass | beaker | 0.790 | 0.394 | AUTO-ACCEPTED |
| the glass | beaker | 0.724 | 0.382 | AUTO-ACCEPTED |
| hot plate | hotplate | 0.832 | 0.430 | AUTO-ACCEPTED |
| heater | hotplate | 0.734 | 0.289 | AUTO-ACCEPTED |
| work surface | bench_top | 0.571 | 0.219 | asked |
| counter | bench_top | 0.544 | 0.147 | asked |
| top | bench_top | 0.538 | 0.109 | asked |
| table | bench_top | 0.679 | 0.316 | AUTO-ACCEPTED |

## Fresh unknown words wrongly accepted at each gap (for information, threshold 0.30)

| gap | fresh unknown wrongly accepted (of 25) | held-out known right kind (of 30) | original ambiguous auto-accepted (of 7) |
|---|---|---|---|
| 0.00 | 24 | 30 | 7 |
| 0.02 | 21 | 26 | 7 |
| 0.04 | 21 | 25 | 7 |
| 0.06 | 18 | 24 | 6 |
| 0.08 | 14 | 24 | 4 |
| 0.10 | 12 | 24 | 4 |
| 0.12 | 10 | 23 | 4 |
| 0.14 | 8 | 22 | 4 |
| 0.16 | 7 | 21 | 4 |
| 0.18 | 6 | 21 | 3 |
| 0.20 | 5 | 19 | 3 |
| 0.22 | 4 | 19 | 2 |
| 0.24 | 3 | 19 | 2 |
| 0.26 | 2 | 19 | 1 |
| 0.28 | 1 | 15 | 1 |
| 0.30 | 1 | 15 | 1 |
