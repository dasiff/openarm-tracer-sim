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

## Addendum (2026-12-11): --calc mode and --maps

- `--calc` adds the M532 calc hard rules (`stance_calc.calc_rules` on `stance_calc.build` of each layout). Calc runs only on rows whose no-calc score passes. A calc reject makes the score reject and the class is recomputed; a calc pass changes nothing. New columns `calc_applied` and `calc_reject_rule` (in both modes). Output files and classes unchanged.
- Dec 3 with the rule applied literally: 60 rows need calc, not 38. The extra 22 are score-pass rows whose exact check never ran (exact-not-run, in layouts 0, 3, 4, 7). They are not classified, but their calc result is recorded. Same 7 layouts need an environment either way.
- `--maps` (default `data/reach_map_ext`). The calc environment uses its own maps (`data/reach_map`, set in layouts30_pedestal), whatever `--maps` says.
- Partial files: `<out>/partial/layout_NN.json` per finished layout, with the maps and the mode in the header. A restart reuses them; another maps folder or mode stops the run. Scratch cache cleared and the environment dropped after each layout.
- No-calc rerun with the new code (`~/runs/stance_score_vs_exact_dec3_v2`): identical classes and scores to the first run (5199 rows, 0 differences).
- Calc path not run against a scene (none loaded here). Tested with a stub `stance_calc` through the real `run()`: 7 builds, 60 calls, partial restart gives identical rows, merge moves classes as designed. The real calc result is not known yet.

### What the calc environment is (decision for David)

`stance_calc.build` goes through `~/runs/camera_study/neck/grid_neck.py` and `~/runs/camera_study/study_world.py`. study_world's loader deletes every loose body (bench instruments, loose furniture) from the scene (David's answer of 2026-12-04). The Dec 3 episode and the exact checks used the full world. So a calc reject can come from the study world, not the Dec 3 world. study_world also runs `os.chdir` to the main project and puts that project first on `sys.path` (`experiments/` then comes from the main project; `src/` stays the worktree's). The script therefore passes absolute paths only.

### Command, memory, heavy step (run through the memory queue)

    cd /home/vboxuser/projects/openarm-tracer-sim-reports && CAP_GB=4 bash experiments/run_capped.sh data/logs/stance_score_vs_exact_calc_dec3_$(date +%Y%m%d_%H%M%S).log python experiments/stance_score_vs_exact.py --runs ~/runs/layouts30 --out ~/runs/stance_score_vs_exact_dec3_calc --calc

- Memory: not measured (no scene loaded). Estimate 2 to 3.5 GB peak. The stance optimizer's M532 runs were OOM-killed at a 4 GB cap before the per-layout scratch clear (2026-12-09 and 2026-12-10), so CAP_GB=4 is the cap used there. Measure the first layout's peak, then set the cap by the rule (peak x 1.25 + 0.5 GB).
- Heavy step: `SC.build` once per layout with a score-pass row (7 times here). It is the scene load (study-world MjSpec compile in `FullCheck`), the reach maps (`data/reach_map`, 12 bins) and the furniture and world model. Roughly 5 s per build (stance_calc docstring). The calc calls are light: 60 calls, about 0.5 s each (M532 notes).
- Expected time: a few minutes.
- Shabbat run: the same command with `--runs ~/runs/layouts30_shabbat --out ~/runs/stance_score_vs_exact_shabbat_calc`, after the batch finishes.

## Shabbat records (2026-12-12)

Run: `~/runs/layouts30_shabbat`, 30 layouts, 5111 stances. This run has search draws only. It has no probe rows, so the Dec 3 columns include 17 probe passes that the Shabbat columns do not have.

Outputs: `~/runs/stance_score_vs_exact_shabbat` (no calc), `~/runs/stance_score_vs_exact_shabbat_calc` (calc). Logs: `data/logs/job10_shabbat.log` (peak RSS 180 MiB, 53 s), `data/logs/job10_calc_shabbat.log` (peak RSS 2.44 GiB, 1 min 30 s). Dec 3 calc log: `data/logs/job10_calc_dec3.log` (peak RSS 2.34 GiB, 1 min 48 s). The calc runs built the layout environment 8 times (Shabbat) and 7 times (Dec 3).

### Class counts

| class | Dec 3, no calc | Dec 3, calc | Shabbat, no calc | Shabbat, calc |
|---|---|---|---|---|
| stances | 5199 | 5199 | 5111 | 5111 |
| agree-pass | 11 | 11 | 1 | 1 |
| agree-fail | 4849 | 4861 | 4669 | 4677 |
| score-pass / exact-fail | 27 | 15 | 10 | 2 |
| score-reject / exact-pass | 13 | 13 | 10 | 10 |
| exact-not-run | 299 | 299 | 421 | 421 |
| calc applied (score-pass rows) | not applied | 60 | not applied | 52 |
| calc rejected | not applied | 17 | not applied | 15 |

Calc rejects by class: Dec 3 took 12 from score-pass / exact-fail and 5 from exact-not-run. Shabbat took 8 from score-pass / exact-fail and 7 from exact-not-run. A calc reject on an exact-not-run row changes its score result only, not its class.

### Disagreement groups (Shabbat)

| class | cause | count | layouts |
|---|---|---|---|
| score-pass / exact-fail (no calc) | arms at home too close to bench_top (full_check) | 4 | 0 |
| score-pass / exact-fail (no calc) | touches openarm_body_link0_collision vs bench_top (body) | 3 | 0 |
| score-pass / exact-fail (no calc) | stall, the hand has stopped (dry_run, pick in) | 2 | 3, 14 |
| score-pass / exact-fail (no calc) | beaker corner 7 too near the eagle image edge (full_check) | 1 | 19 |
| score-pass / exact-fail (calc) | stall, the hand has stopped (dry_run, pick in) | 2 | 3, 14 |
| score-reject / exact-pass (both) | voxel reach | 6 | 3, 4, 5, 7, 9, 11 |
| score-reject / exact-pass (both) | approach: no clear pick angle | 1 | 1 |
| score-reject / exact-pass (both) | elbow + overext | 1 | 16 |
| score-reject / exact-pass (both) | place proxy | 1 | 19 |
| score-reject / exact-pass (both) | place proxy + voxel reach | 1 | 14 |

### What changed and what the score still misses

- Calc does its job on the score-pass side. It removes 8 of the 10 Shabbat score-pass / exact-fail rows: the 7 layout-0 arm and body hits and the layout-19 eagle corner. On Dec 3 it removed 12 of 27.
- The score-reject side did not change, and calc cannot change it, because calc only runs on score passes. The score rejects 10 of the 11 draws the exact check passed in Shabbat (Dec 3: 13 of 24 passes, 4 of 7 search draws). Six of the ten are voxel reach. The bin-choice mismatch seen on Dec 3 (layouts 5 and 9) is the likely cause. That is an inference; it is not traced for these layouts.
- The place-proxy rule (M533) rejects two draws that the exact check passed (layouts 14 and 19). Dec 3 had no place-proxy rejects. Not traced.
- Dynamic stalls stay missed. Calc cannot see a "hand has stopped" failure, and no static term can either: 2 in Shabbat, 6 in Dec 3 with calc. Dec 3 also keeps 8 eagle-corner and 1 place-angle-window cases after calc.
- Coverage is partial. 421 Shabbat draws (299 on Dec 3) never reached the exact check, so agreement covers 4690 of 5111 Shabbat draws (4900 of 5199 on Dec 3).
