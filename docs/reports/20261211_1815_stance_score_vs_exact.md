# Job 10: current stance score against the exact checks (Dec 3 layouts30 run)

2026-12-11, branch shabbat-reports. NOT COMMITTED (David's instruction for this job).

## What was built and run

- New script: `experiments/stance_score_vs_exact.py` (`--runs`, `--out`, `--selftest`). Selftest: PASS (synthetic rows, no scene, no scoring).
- Dec 3 run: `nice -n 19 python experiments/stance_score_vs_exact.py --runs ~/runs/layouts30 --out ~/runs/stance_score_vs_exact_dec3`
  (tmux `score_vs_exact`, log `data/logs/stance_score_vs_exact_dec3_20261211_181253.log`). Wall 51 s, peak RSS 184 MB (`/usr/bin/time -v`). No MuJoCo scene loaded.
- One-off check with the pre-M520 maps `data/reach_map` (the maps the Dec 3 search used), same script with the maps folder overridden (scratch driver, output `~/runs/stance_score_vs_exact_dec3_oldmaps`): identical class counts, no row changes class.
- Outputs: `~/runs/stance_score_vs_exact_dec3/rows.csv` (5199 rows) and `summary.json`.

## Scope (what the score does not see)

- `score_stance` runs with `calc=None`. The M532 calc rules (body, home clearance, eagle view with grippers, path-in through the environment, `src/stance_calc.py`) need the layout's MuJoCo environment, so they are not in these numbers.
- Path-in is not a scene question: the record's `path_in` result goes to the score as `path_in_ok` (base-room rule).
- Stances: 5140 search draws and 59 pedestal probes (7 probes that repeat a draw are dropped). The 299 draws the search never checked (after the accepted draw) are `exact-not-run` and left out.
- Exact outcome: the first failing check of path_in, body, full_check, dry_run, with its reason. Pass = accepted.

## Headline (Dec 3, 5199 stances, 0 score errors)

| class | count |
|---|---|
| agree-pass | 11 |
| agree-fail | 4849 |
| score-pass / exact-fail | 27 (13 causes, 6 layouts) |
| score-reject / exact-pass | 13 (2 causes, 4 layouts) |
| exact-not-run | 299 |

Search draws only: agree-pass 3, score-reject/exact-pass 4 (the accepted draws of layouts 1, 4, 5, 9). The other 3 accepted draws (layouts 0, 3, 7) agree-pass. Probes: 17 exact passes, 9 of them score-rejected.

### score-pass / exact-fail (27): by exact check: full_check 16, dry_run 6, body 5

- body: `touches openarm_body_link0_collision vs bench_top` and similar. Calc rule M532, not in the score.
- full_check: eagle-view corner margin (beaker or hotplate corner near the image edge; the score's view rule has no grippers), arms at home too close to bench, hotplate or beaker wall (calc clearance, M532), and `no place angle window` (place feasibility is left to the exact check, M523).
- dry_run: `pick ... stall, the hand has stopped` (a dynamic failure; no score term can see it).
- Expected by design until the calc rules are in the score (needs a scene run).

### score-reject / exact-pass (13): by hard rule

- voxel reach: 11 (layouts 4, 5, 9: accepted draws 41, 41, 25 and their probes).
  - Layouts 5 and 9: the exact check's accepted pick is approach bin 10 (300 degrees, from the dry-run record); the score's voxel rule tests bin 0 (the bin of the base-to-beaker direction, M523). Bin-choice mismatch. Not tested whether bin 10 would pass the voxel rule.
  - Layout 4 (draw 41): both use bin 0; the score says 20 % of the voxels within 2 cm of the pre-grasp are unreachable, yet the exact check solved the pre-grasp at 0 degrees. Not explained.
- approach: 2 (layout 1: accepted draw 1 and one probe). The corridor rule says no clear pick angle; the exact check accepted pick angles 0, 30 and 330 degrees. Not traced (corridor margin and hand half-width against the exact check).

## Found along the way

- `src/stance_score.py` `best_pedestal` uses `view_model`, which is neither a parameter nor a module name, so it raises NameError when called. Nothing calls it (grep). Not fixed.

## Shabbat run (`~/runs/layouts30_shabbat`)

- At 18:15 the folder holds only `code/` (no `layout_NN` folders yet). Run the script after the batch has finished (it reads whatever layout folders exist):
  `cd /home/vboxuser/projects/openarm-tracer-sim-reports && source .venv/bin/activate && nice -n 19 python experiments/stance_score_vs_exact.py --runs ~/runs/layouts30_shabbat --out ~/runs/stance_score_vs_exact_shabbat`
  (wrap with `/usr/bin/time -v` and a log under `data/logs/`, as above). The score code is this worktree's `src/stance_score.py`, not the run's code folder.

## Unsure and open

- The full comparison needs the calc rules, which need a MuJoCo environment (`stance_calc.build(layout)`, about 5 s per layout). Not run: no scene while the other job holds memory. Needs David's go.
- Voxel bin choice: the score's bin is the base-to-beaker direction; the exact check picks its own approach. Layouts 5 and 9 show the two differ. Which one the score should use is a design question (M513, M523); not changed here.
- Layout 4 voxel case and layout 1 approach case: causes not traced.
- Proposed, not added (asked for only the listed arguments): a `--maps` flag and a `--calc` mode that loads the layout environment (needs a scene).
