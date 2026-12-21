# Synonym test: threshold and gap results

Branch `synonym-test`. Encoder all-MiniLM-L6-v2 (pinned commit 1110a243, hash verified), CPU only, offline. Each word is compared by cosine similarity with the three catalogue kinds (`beaker`, `hotplate`, `bench_top`, the last written as "bench top"). Nothing was picked; the table below is for David.

## Plain-language summary

**No threshold and gap on the grid meets both targets (95% of known words accepted, at most 1% of unknown words wrongly accepted).** The encoder cannot separate the two groups when it is given only the three kind names to compare against.

- **The encoder often gets the kind wrong.** For 50 of the 63 known words (79%) the best match is the right kind. For 13 it is not, so even a threshold of 0 would accept those on the wrong kind. Examples: `lab counter` and `tabletop` are matched to `beaker`, `work surface` and `worktop` to `hotplate`, and the misspellings `beker` and `bekar` to `bench_top`. Real synonyms are 35 of 45 right (78%), and misspellings and variants are 15 of 18 right (83%).
- **Known and unknown words score about the same.** Known words have a median best similarity of 0.43. Unknown words have a median of 0.33 and reach 0.52 (`mug` and `lid` look like a beaker; `jar` and `bottle` too). So any threshold low enough to accept most known words also accepts unknown ones.
- **The trade-off:** at threshold 0.30 and gap 0.00, 75% of known words are accepted but so are 68% of unknown words. To keep unknown wrong-accepts at 0 (with 40 unknown words, one wrong word is already 2.5%, so "at most 1%" means none), the best known accept is **38%**, at threshold 0.50 and gap 0.22. The other 62% would be asked of the operator, and for all but one of them the right kind is on the operator's list.
- **The cap of 3 never cuts anything off.** The catalogue has only 3 kinds, so the right kind is always in the top 3 (cap cut-off rate 0% at every gap). The cap only matters once the catalogue has more than 3 kinds.
- **The gap does its job for ambiguous pairs.** With a gap of 0.26 or more, both kinds of 6 of the 7 ambiguous pairs are offered; at 0.10 it is 5 of 7.
- **The run is deterministic:** two separate runs gave byte-identical files (scores, grid, vectors).

**Where the algorithm choice is David's:** the test used the kind name alone as the thing to compare against. Comparing each word against the kind name plus its known synonyms (taking the best of them) might raise known accept, but that is untested, and it is a change of algorithm. It is not done here.

## Python version

The sim runs on Python 3.12.14 (project venv `.venv`, `pyvenv.cfg` version 3.12; CLAUDE.md says 3.12; there is no pyproject, only `requirements.txt`, which names no Python version). The test venv runs Python 3.14.4. **They differ.** Nothing was changed. The encoder and its dependencies (torch 2.16.0+cpu, transformers 5.27.1, sentence-transformers 6.3.0) are in the test venv only; the project venv has none of them.

## Lists after the update

- `known_synonyms.txt`: 63 entries = 45 synonyms (15 per kind) + 18 variants (6 per kind, tagged `variant`).
- `unknown_words.txt`: 40, unchanged. No word in it is also in the known list, so none was removed.
- `ambiguous_words.txt`: 7 pairs, unchanged.
- `bench_top` kept as a matchable kind; its synonyms already include table, tabletop, work surface and bench; "table top" is in as a variant.

## Could not determine / not done

- A grid point meeting both targets does not exist, so there is no "smallest threshold and gap" to propose. Section 4 lists the failing words at the best compromise point instead (threshold 0.50, gap 0.22: highest known accept with 0 unknown wrong-accepts). That point is shown only to make the failures concrete.
- The test does not model what the operator does after being asked, only what is auto-accepted and what is on the list.
- The algorithm alternatives (comparing against synonyms as well as the name, a larger encoder, a different label text such as "lab bench") were not tried, as they are algorithm choices.
- The kind label text for `bench_top` is "bench top" (underscore to space). A different label would change the `bench_top` rows; not tried.

## 1. Threshold x gap table

Each cell is `known accept % / unknown wrong-accept %`. Known accept = the word is accepted without asking AND the accepted kind is the right one (63 words, variants included). Unknown wrong-accept = an unknown word is accepted without asking (40 words). Targets: known >= 95 and unknown <= 1. Cells that meet the unknown target are marked with `*`.

| threshold \ gap | 0.00 | 0.02 | 0.04 | 0.06 | 0.08 | 0.10 | 0.12 | 0.14 | 0.16 | 0.18 | 0.20 | 0.22 | 0.24 | 0.26 | 0.28 | 0.30 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.30 | 75/68 | 68/62 | 67/55 | 62/50 | 60/40 | 59/35 | 59/28 | 56/22 | 54/15 | 49/12 | 46/8 | 43/5 | 40/2 | 35/0* | 32/0* | 29/0* |
| 0.35 | 67/42 | 60/40 | 59/38 | 56/35 | 56/32 | 54/32 | 54/28 | 52/22 | 51/15 | 48/12 | 44/8 | 41/5 | 40/2 | 35/0* | 32/0* | 29/0* |
| 0.40 | 54/28 | 54/28 | 52/25 | 51/25 | 51/25 | 51/25 | 51/22 | 49/18 | 48/15 | 46/12 | 43/8 | 41/5 | 40/2 | 35/0* | 32/0* | 29/0* |
| 0.45 | 46/12 | 46/12 | 46/12 | 46/12 | 46/12 | 46/12 | 46/10 | 46/10 | 44/10 | 44/10 | 43/8 | 41/5 | 40/2 | 35/0* | 32/0* | 29/0* |
| 0.50 | 38/2 | 38/2 | 38/2 | 38/2 | 38/2 | 38/2 | 38/2 | 38/2 | 38/2 | 38/2 | 38/2 | 38/0* | 37/0* | 35/0* | 32/0* | 29/0* |
| 0.55 | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 29/0* | 27/0* |
| 0.60 | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* | 22/0* |
| 0.65 | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* | 19/0* |
| 0.70 | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* | 17/0* |
| 0.75 | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* |
| 0.80 | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* |
| 0.85 | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* | 13/0* |
| 0.90 | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* | 10/0* |

Grid points meeting both targets: **0**.

Highest known accept with unknown wrong-accept <= 1%: **38%** at threshold 0.50, gap 0.22 (smallest threshold and gap that give it). Highest known accept anywhere on the grid: 75% (threshold 0.30, gap 0.00), where 68% of unknown words are wrongly accepted.

## 2. Which kind is the best match (no threshold)

- all known words: best match is the right kind for 50 of 63 (79%)
- synonyms: best match is the right kind for 35 of 45 (78%)
- misspellings and variants: best match is the right kind for 15 of 18 (83%)

By kind:

| kind | words | best match right |
|---|---|---|
| beaker | 21 | 19 |
| hotplate | 21 | 19 |
| bench_top | 21 | 12 |

Known words whose best match is the WRONG kind (no threshold can fix these; they can only be asked about):

| true kind | word | variant | best match | similarity | gap to second |
|---|---|---|---|---|---|
| beaker | beker | yes | bench_top | 0.264 | 0.006 |
| beaker | bekar | yes | bench_top | 0.244 | 0.001 |
| hotplate | magnetic stirrer |  | beaker | 0.351 | 0.168 |
| hotplate | lab stove |  | beaker | 0.417 | 0.134 |
| bench_top | counter |  | beaker | 0.343 | 0.064 |
| bench_top | work surface |  | hotplate | 0.321 | 0.027 |
| bench_top | tabletop |  | beaker | 0.317 | 0.021 |
| bench_top | worktop |  | hotplate | 0.392 | 0.050 |
| bench_top | lab table |  | beaker | 0.346 | 0.042 |
| bench_top | the surface |  | beaker | 0.373 | 0.068 |
| bench_top | the flat surface |  | beaker | 0.284 | 0.042 |
| bench_top | lab counter |  | beaker | 0.475 | 0.253 |
| bench_top | tabel | yes | beaker | 0.311 | 0.066 |

Similarity of the best match: known words median 0.433 (min 0.244); unknown words median 0.333, max 0.516. The two ranges overlap, which is why no threshold separates them.

Highest-scoring unknown words:

| word | best kind | similarity | gap to second |
|---|---|---|---|
| mug | beaker | 0.516 | 0.210 |
| lid | beaker | 0.485 | 0.111 |
| jar | beaker | 0.473 | 0.221 |
| bottle | beaker | 0.461 | 0.190 |
| funnel | beaker | 0.459 | 0.256 |
| cup | beaker | 0.428 | 0.123 |
| chair | bench_top | 0.424 | 0.199 |
| shelf | bench_top | 0.421 | 0.039 |

## 3. The operator's list: cap of 3 and the gap

The list holds every kind within `gap` of the best match, at most 3. The catalogue has only 3 kinds, so the right kind is always in the top 3: the cap can never cut it off (cap cut-off rate 0% at every gap). The cap only starts to matter when the catalogue has more than 3 kinds. The columns below show what the gap itself does.

| gap | ambiguous pairs: kind A offered | kind B offered | both offered | known words: right kind NOT in the list | right kind not in top 3 |
|---|---|---|---|---|---|
| 0.00 | 71% | 29% | 0% | 21% | 0% |
| 0.02 | 71% | 29% | 0% | 17% | 0% |
| 0.04 | 86% | 29% | 14% | 16% | 0% |
| 0.06 | 86% | 43% | 29% | 11% | 0% |
| 0.08 | 100% | 43% | 43% | 5% | 0% |
| 0.10 | 100% | 71% | 71% | 5% | 0% |
| 0.12 | 100% | 71% | 71% | 5% | 0% |
| 0.14 | 100% | 71% | 71% | 3% | 0% |
| 0.16 | 100% | 71% | 71% | 3% | 0% |
| 0.18 | 100% | 71% | 71% | 2% | 0% |
| 0.20 | 100% | 71% | 71% | 2% | 0% |
| 0.22 | 100% | 71% | 71% | 2% | 0% |
| 0.24 | 100% | 71% | 71% | 2% | 0% |
| 0.26 | 100% | 86% | 86% | 0% | 0% |
| 0.28 | 100% | 86% | 86% | 0% | 0% |
| 0.30 | 100% | 86% | 86% | 0% | 0% |

The 7 ambiguous pairs, per gap, are in `ambiguous_lists.csv` (the list the operator would see).

## 4. Failing words at the compromise point (threshold 0.50, gap 0.22)

No grid point meets both targets, so these are the words at the point with the highest known accept that still keeps unknown wrong-accept <= 1%. They are NOT final values.

Known words not accepted: **39 of 63** (62%). 'Accepted wrong kind' = 0. The rest would be asked of the operator; the last column says whether the right kind is on that list.

| true kind | word | variant | best match | similarity | gap | outcome | right kind on operator list |
|---|---|---|---|---|---|---|---|
| beaker | vial |  | beaker | 0.490 | 0.214 | asked | yes (beaker + bench_top) |
| beaker | test tube |  | beaker | 0.293 | 0.139 | asked | yes (beaker + bench_top + hotplate) |
| beaker | flask |  | beaker | 0.412 | 0.183 | asked | yes (beaker + hotplate) |
| beaker | measuring cylinder |  | beaker | 0.317 | 0.223 | asked | yes (beaker) |
| beaker | graduated cylinder |  | beaker | 0.343 | 0.068 | asked | yes (beaker + hotplate + bench_top) |
| beaker | pyrex |  | beaker | 0.463 | 0.150 | asked | yes (beaker + hotplate) |
| beaker | beker | yes | bench_top | 0.264 | 0.006 | asked | yes (bench_top + beaker + hotplate) |
| beaker | beeker | yes | beaker | 0.296 | 0.011 | asked | yes (beaker + bench_top + hotplate) |
| beaker | beacker | yes | beaker | 0.345 | 0.122 | asked | yes (beaker + bench_top) |
| beaker | bekar | yes | bench_top | 0.244 | 0.001 | asked | yes (bench_top + beaker + hotplate) |
| hotplate | heater |  | hotplate | 0.433 | 0.052 | asked | yes (hotplate + beaker + bench_top) |
| hotplate | burner |  | hotplate | 0.390 | 0.009 | asked | yes (hotplate + beaker + bench_top) |
| hotplate | stove |  | hotplate | 0.365 | 0.008 | asked | yes (hotplate + beaker + bench_top) |
| hotplate | cooktop |  | hotplate | 0.385 | 0.013 | asked | yes (hotplate + bench_top + beaker) |
| hotplate | stirrer plate |  | hotplate | 0.432 | 0.031 | asked | yes (hotplate + beaker) |
| hotplate | magnetic stirrer |  | beaker | 0.351 | 0.168 | asked | yes (beaker + hotplate) |
| hotplate | heating element |  | hotplate | 0.317 | 0.166 | asked | yes (hotplate + beaker + bench_top) |
| hotplate | electric burner |  | hotplate | 0.309 | 0.057 | asked | yes (hotplate + beaker + bench_top) |
| hotplate | the hot thing |  | hotplate | 0.479 | 0.251 | asked | yes (hotplate) |
| hotplate | warmer |  | hotplate | 0.388 | 0.180 | asked | yes (hotplate + beaker + bench_top) |
| hotplate | induction plate |  | hotplate | 0.398 | 0.207 | asked | yes (hotplate + bench_top) |
| hotplate | cooking plate |  | hotplate | 0.482 | 0.194 | asked | yes (hotplate + beaker) |
| hotplate | lab stove |  | beaker | 0.417 | 0.134 | asked | yes (beaker + hotplate + bench_top) |
| hotplate | heat source |  | hotplate | 0.439 | 0.130 | asked | yes (hotplate + beaker) |
| hotplate | hot plat | yes | hotplate | 0.479 | 0.255 | asked | yes (hotplate) |
| bench_top | table |  | bench_top | 0.401 | 0.177 | asked | yes (bench_top + hotplate + beaker) |
| bench_top | workbench |  | bench_top | 0.360 | 0.084 | asked | yes (bench_top + hotplate + beaker) |
| bench_top | counter |  | beaker | 0.343 | 0.064 | asked | yes (beaker + hotplate + bench_top) |
| bench_top | countertop |  | bench_top | 0.378 | 0.005 | asked | yes (bench_top + beaker + hotplate) |
| bench_top | work surface |  | hotplate | 0.321 | 0.027 | asked | yes (hotplate + beaker + bench_top) |
| bench_top | tabletop |  | beaker | 0.317 | 0.021 | asked | yes (beaker + bench_top + hotplate) |
| bench_top | desk |  | bench_top | 0.385 | 0.059 | asked | yes (bench_top + hotplate + beaker) |
| bench_top | worktop |  | hotplate | 0.392 | 0.050 | asked | yes (hotplate + bench_top + beaker) |
| bench_top | lab table |  | beaker | 0.346 | 0.042 | asked | yes (beaker + bench_top + hotplate) |
| bench_top | the surface |  | beaker | 0.373 | 0.068 | asked | yes (beaker + bench_top + hotplate) |
| bench_top | work table |  | bench_top | 0.280 | 0.055 | asked | yes (bench_top + hotplate + beaker) |
| bench_top | the flat surface |  | beaker | 0.284 | 0.042 | asked | yes (beaker + hotplate + bench_top) |
| bench_top | lab counter |  | beaker | 0.475 | 0.253 | asked | NO (beaker) |
| bench_top | tabel | yes | beaker | 0.311 | 0.066 | asked | yes (beaker + bench_top + hotplate) |

Unknown words wrongly accepted at this point: **0 of 40**.

Ambiguous words auto-accepted at this point (they should be asked): 1 of 7: hot surface -> hotplate

