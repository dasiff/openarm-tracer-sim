# Prototype experiment: kind name plus known synonyms

Branch `synonym-test`. Encoder all-MiniLM-L6-v2, CPU, offline. Prototype of a kind = mean of the vectors of the kind name and the kind's TUNING words (synonyms and variants), length 1. Scored: the HELD-OUT half of the known words (30), the 40 unknown words, the 7 ambiguous words. Grid: the earlier test's grid (13 thresholds x 16 gaps), unchanged.

## Candidate (not a decision)

Chosen from the unknown words and the TUNING half only (zero unknown wrong accepts, then the highest known accept on the tuning words scored leave-one-out, then the smallest threshold, then the smallest gap): **threshold 0.30, gap 0.24**. (Scored in-sample, a tuning word is compared with a prototype that contains itself; that would pick threshold 0.30, gap 0.24. The leave-one-out pick is used.)

| at the candidate | tuning half (leave-one-out) | tuning half (in-sample) | HELD-OUT half |
|---|---|---|---|
| known accepted on the right kind | 14/33 (42%) | 23/33 (70%) | 19/30 (63%) |
| known accepted on the WRONG kind | 0 | 0 | 0 |
| known words offered to the operator | 19 | 10 | 11 |
| unknown words wrongly accepted | 0 of 40 | same | 0 of 40 |
| ambiguous words auto-accepted | 2 of 7 | same | same |
| all words offered to the operator (held-out known + unknown + ambiguous) | | | 56 of 77 |

## Side by side with the kind-name-only result, same grid point

| at threshold 0.30, gap 0.24 | kind name only (earlier test) | prototype (this test) |
|---|---|---|
| known accepted on the right kind, the 30 held-out words | 13/30 (43%) | 19/30 (63%) |
| known accepted on the right kind, all 63 words (earlier test's own number) | 25/63 (40%) | not comparable (33 of the 63 are tuning words) |
| unknown words wrongly accepted | 1 of 40 | 0 of 40 |
| ambiguous words auto-accepted | 1 of 7 | 2 of 7 |
| the earlier test's own best point with zero unknown wrong accepts | threshold 0.50, gap 0.22: 38% of 63 | |

## Prototype-to-prototype similarity

| | beaker | hotplate | bench_top |
|---|---|---|---|
| beaker | 1.000 | 0.517 | 0.468 |
| hotplate | 0.517 | 1.000 | 0.488 |
| bench_top | 0.468 | 0.488 | 1.000 |

## Held-out known words NOT accepted on the right kind at the candidate

| true kind | word | outcome | best match | similarity | gap to second |
|---|---|---|---|---|---|
| beaker | pyrex | asked | beaker | 0.498 | 0.014 |
| beaker | vial | asked | beaker | 0.530 | 0.124 |
| beaker | test tube | asked | beaker | 0.366 | 0.048 |
| beaker | beacker | asked | beaker | 0.346 | 0.028 |
| beaker | beker | asked | beaker | 0.328 | 0.017 |
| hotplate | cooktop | asked | hotplate | 0.617 | 0.141 |
| bench_top | tabletop | asked | bench_top | 0.501 | 0.102 |
| bench_top | the surface | asked | bench_top | 0.475 | 0.018 |
| bench_top | lab table | asked | bench_top | 0.608 | 0.190 |
| bench_top | the flat surface | asked | bench_top | 0.392 | 0.020 |
| bench_top | countertop | asked | bench_top | 0.629 | 0.180 |

## Unknown words and ambiguous words at the candidate

Highest-scoring unknown words (best match, similarity, gap):

| word | best match | similarity | gap | outcome |
|---|---|---|---|---|
| bottle | beaker | 0.590 | 0.224 | asked |
| mug | beaker | 0.586 | 0.103 | asked |
| lid | beaker | 0.581 | 0.107 | asked |
| shelf | bench_top | 0.543 | 0.056 | asked |
| jar | beaker | 0.522 | 0.181 | asked |
| cup | beaker | 0.518 | 0.072 | asked |
| tray | bench_top | 0.511 | 0.055 | asked |
| kettle | hotplate | 0.507 | 0.056 | asked |

Ambiguous words:

| word | best match | similarity | gap | outcome |
|---|---|---|---|---|
| platform | bench_top | 0.386 | 0.067 | asked |
| stand | bench_top | 0.385 | 0.078 | asked |
| hot surface | hotplate | 0.665 | 0.247 | AUTO-ACCEPTED |
| glass plate | beaker | 0.679 | 0.172 | asked |
| heating vessel | hotplate | 0.586 | 0.212 | asked |
| equipment | bench_top | 0.453 | 0.048 | asked |
| glass surface | beaker | 0.693 | 0.339 | AUTO-ACCEPTED |

## Other zero-wrong-accept points on the held-out half (for information, not used to choose)

| threshold | gap | held-out known accepted on the right kind | wrong kind |
|---|---|---|---|
| 0.60 | 0.00 | 20/30 | 0 |
| 0.60 | 0.02 | 20/30 | 0 |
| 0.60 | 0.04 | 20/30 | 0 |
| 0.60 | 0.06 | 20/30 | 0 |
| 0.60 | 0.08 | 20/30 | 0 |
