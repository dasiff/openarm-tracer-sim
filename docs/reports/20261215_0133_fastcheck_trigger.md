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

## 2. What was built (step 2, commit fd8a13c)

| Item | Where | Value |
|---|---|---|
| Shrink rule (M750, PROVISIONAL) | src/task_config.py PERCEPTION_CFG `fastcheck_shrink_frac` | 0.20: re-run when sigma <= 0.8 x sigma at the last fast check |
| Move rule (M751, PROVISIONAL) | src/task_config.py PERCEPTION_CFG `fastcheck_move_m` | 0.010 m, 3-D, strictly more than 10 mm |
| Same viewpoint (M752) | src/perception/fusion.py `is_new_viewpoint` (public wrapper of `_same_viewpoint`, no behaviour change) | the fusion's own redraw thresholds: redraw_angle_deg 10 deg, redraw_move_m 0.3 m (rows M475, M479, both PROVISIONAL from Dec 8). No new numbers. |
| Trigger | src/perception/fastcheck_trigger.py `FastCheckTrigger`, `adds_evidence` | `due()` needs a check recorded by `ran()` first, a new-evidence update (not held, new viewpoint), then shrink OR move |
| Not wired | no change in src/stance_select.py, src/mpvi_pipeline.py, src/perception/source.py | the fast check does not exist (section 1) |

Spread = sigma_m, the 1-D position sd the fusion keeps. The fusion keeps no covariance matrix, so "covariance size" is not used.

## 3. Tests

Unit test: experiments/fastcheck_trigger_test.py (pure numpy, no MuJoCo, exit 0). Added to experiments/run_tests.sh.

Run on the VM: 2026-12-15 01:33 UTC.

| Test | How run | Result |
|---|---|---|
| fastcheck_trigger_test | direct, pure numpy | PASS, exit 0 (20 checks: config, shrink 25 % yes / 15 % no / sigma growing no, move 11 mm yes / 9 mm no, 3-D diagonal cases, same viewpoint never triggers with a control, new viewpoint shrink fires, no repeat after ran(), held object, nothing due before the first check, copy of the estimate) |
| four_doors_guard_test | direct (static AST scan, no simulation) | PASS, exit 0 |
| perception_detector_test, perception_locator_test, perception_fusion_test, perception_switch_test, perception_shared_source_test, perception_camera_log_test, perception_no_peek_test, perception_kinds_test | run_capped SIM_MAX_JOBS=2 CAP_GB=4, one after another (chain tmux p2e_tests, summary data/logs/p2e_tests_20261215_013419.txt; per-test logs in data/logs/) | PASS, exit 0 for all 8 (queued from 01:34 UTC until about 06:20 UTC behind another 6 GB job) |
| fastcheck_trigger_test (chain run) | run_capped CAP_GB=4 (same chain) | PASS, exit 0 |
| four_doors_guard_test (chain run) | same chain | PASS, exit 0 |

Note: the sim tests above ran on the trigger-only change (no pipeline caller), so no behaviour difference is expected; the manager's byte check is still the proof.

Byte check: NOT run (the manager runs it). By construction nothing reads the new keys or the trigger module, so the stand-in pipeline should be identical; the manager's check is the proof.

## 4. Needs a decision

1. **Build the fast check (M561 tier (b)) or leave the trigger unwired?** The trigger has no caller: today nothing re-runs a stance check. A wiring needs the fast check itself (which checks, leaning optimistic, its own settings). M561 leaves those to David, and N8 (M585) says to leave the stance twins until the fast tier is chosen. Options: (a) build the fast check and wire the trigger into the drive-in, (b) keep the trigger unwired until the fast tier is decided.
2. **The 10 s rate limit of tier (b).** M561 says the fast check re-runs at most 10 s apart. The Dec 14 brief does not mention it, so it is not in the trigger. Yes or no?
3. **The first check.** The trigger fires only after a check has been recorded with `ran()`. Who records the first check (the stance choice at src/stance_select.py:403)?
4. **Held objects.** Held objects never trigger (they take no evidence). The brief did not say; this is my choice, marked here.
5. **Values.** 0.20 and 0.010 m are the brief's values, PROVISIONAL. The same-viewpoint test reuses the Dec 8 redraw thresholds (10 deg, 0.3 m), also PROVISIONAL.
