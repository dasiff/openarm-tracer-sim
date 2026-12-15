# Item 2e: fast-check trigger (Dec 14 run, branch p2e-fastcheck-trigger)

Brief (David): re-run the stance fast check when the perceived beaker estimate changes enough: its spread (sigma) shrinks by at least 20 % OR its position moves more than 10 mm since the last fast check; a new sighting from the same viewpoint never triggers. Values PROVISIONAL.

## 1. Where things are today (main 55b44d9)

**The fast check does not exist in the code.** The design names it as tier (b) of the commit rule (design plan 17.7, M561, NOT BUILT; M584 and M585 say the same). No file under src/ or experiments/ runs a quick approximate check of a chosen stance on a world update. What exists:

| Piece | Where | What it does today |
|---|---|---|
| Stance choice (once) | src/stance_select.py:403 `apply_stance_selection`, called from src/mpvi_pipeline.py:71 | Chooses the stance before the staging turn, then the full check and the trial run. Runs once per episode. |
| Stance search uses sim truth | src/stance_select.py:444 `make_sim_world_model(..., source="sim_truth")` | The stance search and its trial world always read the simulator's true beaker, whatever the perception switch says (job 13 step 2, interim). |
| Pipeline world (perception switch) | src/world_model.py:505 `make_sim_world_model`; switch PERCEPTION_CFG["source"] (src/task_config.py:1050, default "sim_truth") | With "sim_truth" one SimGroundTruthSource; with "perception" the PerceptionSource is added. Called at src/mpvi_pipeline.py:80. |
| Beaker estimate update (the only writer) | src/perception/source.py:89 `__call__` (runs `_chain` once per new sim time, then `_export`) and :238 `_export` (writes the beaker entry with its sigma) | The stand-in chain adds sightings to fusion at the detector's rate (PERCEPTION_CFG rate_hz 5, src/task_config.py:1061 area). |
| Fusion: evidence and sigma | src/perception/fusion.py:93 `_add_evidence` (precision sum, estimate, sigma), :87 `_sigma` (max of fused sigma and floor / sqrt(viewpoints)), :117 `update` | A sighting from a NEW viewpoint is fused (sigma shrinks, estimate moves). A sighting from a USED viewpoint is only claimed (fusion.py:131 to :137): no change to sigma or estimate. |
| Same-viewpoint test | src/perception/fusion.py:79 `_same_viewpoint`: turn <= redraw_angle_deg AND move <= redraw_move_m, against every viewpoint used for the object | Thresholds: PERCEPTION_CFG redraw_angle_deg 10 deg, redraw_move_m 0.3 m (src/task_config.py:1055-1056, rows M475, M479). |
| Re-scoring while driving (M500) | src/stance_score.py:713 `rescore_neighbourhood` | Exists, +-10 cm, +-10 deg, +-4 cm neighbourhood. Its only callers are experiments/stance_score_study.py:423 and experiments/stance_score_test.py:214. Not called by the pipeline. |
| Stance-level drive-in study | experiments/perception_drivein_changes.py (thresholds 5, 10, 20 mm and 20, 50 % shrink, lines 38-39) | Counts how often such triggers would fire in logged drive-ins. Reads logs only; no trigger is wired. |

**What triggers a fast check today: nothing.** There is no event, no timer and no world-model callback that re-runs a stance check. The beaker estimate can change every sim tick with the perception switch on, and no code reads that change for the stance.

**Consequence for this item.** With perception off (default "sim_truth") the beaker estimate never changes through PerceptionSource, so a trigger wired to it would never fire. With perception on there is no fast check to re-run. The trigger can be built and tested as a pure rule, but it has no consumer until the fast tier (M561 (b)) is built. That is a design choice for David (see "Needs a decision" in the final report section).

## 2. Plan

1. This section (done).
2. Trigger module src/perception/fastcheck_trigger.py, config keys in PERCEPTION_CFG (rows M750, M751), a public same-viewpoint wrapper in fusion (row M752). Not wired into any pipeline module.
3. Pure-numpy test experiments/fastcheck_trigger_test.py (no MuJoCo), entry in experiments/run_tests.sh; targeted tests and experiments/four_doors_guard_test.py.
4. Docs: design plan 17.7 status, decisions rows, progress log, this report.
