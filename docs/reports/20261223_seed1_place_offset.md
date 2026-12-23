# Seed 1 place offset change (1.8 mm -> 8.74 mm) after the clock fix eef78c2f

Written for: David (follow-up to docs/reports/20261223_bisect_weight_clock.md). M1005 is now marked ACCEPTED.

Metric: place_offset_mm = horizontal distance of the beaker base from the hotplate top at the END of the run (experiments/pipeline_pick_place_run.py:185). Plate = (0.8000, 0.6600) m in both runs.
Source: per-step traces of the report's own pipeline runs (before: ~/scratch/place_drop/trace2_s*.jsonl; after: ~/scratch/bisect_weight_clock/after/trace_s*.jsonl). No new simulation was run.

| seed | landing offset before -> after (mm) | slide after landing before -> after (mm) | end offset before -> after (mm) |
|---|---|---|---|
| 1 | 6.65 -> 9.15 | 4.86 -> 0.42 | 1.80 -> 8.74 |
| 2 | 1.01 -> 3.55 | 6.07 -> 0.04 | 5.29 -> 3.56 |
| 3 | 4.36 -> 4.21 | 8.84 -> 0.03 | 6.86 -> 4.19 |

Finding 1 (main): the old 1.8 mm was luck. With the bug the beaker lifted and fell back and slid 4.9 to 8.8 mm after touchdown; the end offset was touchdown offset plus a random slide. In seed 1 the slide (-4.4 mm in x) happened to point at the plate. After the fix the beaker stays where it lands (slide <= 0.4 mm), so the end offset is the true landing error.
Finding 2: the landing point itself moved +2.9 mm in x (seed 1) and +1.2 mm (seed 2), about 0 (seed 3). It tracks the sag layer's position trim logged just before landing: x trim before -2.36 mm, after +0.47 mm (diff 2.83); seed 2 -2.61 vs -1.38 (diff 1.23). The z trim was +19 mm before the fix and about -2 to -3 mm after. So the sag layer had been compensating the missing weight support; with the clock fixed that trim is gone, and its x part no longer shifts the landing.
Not established: why the sag trim differs (state loaded from saved values vs learned in-run), and what sets the remaining 4 to 9 mm landing offset. Not investigated: no sim run, no code change. Landing offsets of 4 to 9 mm are the real accuracy of the place, now visible.
