# Detector kinds in the world (Dec 14 list item 5, rows M820 to M829)

Branch p2c2-kinds-world (from main dbbc47e). Built, PROVISIONAL. Not pushed. The byte check is the manager's and was NOT run here.

## What was built

| item | row | status |
|---|---|---|
| all known kinds: beaker, hotplate, stool, test-added objects (no chair: no scene has one) | M820 | built; chair kind NEEDS A DECISION |
| one box per object (labels per body; two objects of one kind = two boxes) | M821 | built |
| hotplate located by a silhouette fit from its catalogue box (base box 0.09 x 0.09 x 0.03 m) | M822 | built; method is the agent's |
| support planes: hotplate top (from the world), bench top, floor | M823 | built; beaker order and numbers unchanged |
| test-added objects fused as own entries (`<object id>_0`); stool logged only | M824 | built; stool NEEDS A DECISION |
| map fixtures (hotplate) logged only, never fused | M825 | built |
| hotplate noise = beaker values without glass term (3 px offset, 2 px wobble, miss 50 to 400 px) | M826 | built, PROVISIONAL |
| stool size (radius 0.22 m, half height 0.23 m) | M827 | PROVISIONAL, David to confirm |
| test-object size from scene geom (stand-in, upright) | M828 | catalogue NEEDS A DECISION |
| fusion unchanged; round-object sigma understates bias | M829 | recorded, not changed |

Design plan 18.13 and the 18.11 notes are consistent with the code. README perception paragraph corrected (stool logged only).

## Hotplate location error (before = mid-height ray, after = silhouette fit)

Source: `experiments/detector_kinds_world_study.py`, output `data/detector_kinds/world_summary.json` (git-ignored); scratch fits in `/home/vboxuser/scratch/p2c2/`.

| case | before (ray) | after (fit) |
|---|---|---|
| exact synthetic silhouette (flat_fit.py), median / max | 0.73 cm / 2.30 cm | 0.00 cm / 0.00 cm |
| real two-box hotplate, complete base box (union_fit.py), median / max | 0.78 cm / 1.70 cm | 0.00 cm / 0.23 cm |
| sim, 9 views, geometry only, median / max | 2.02 cm | 3.57 cm / 6.8 cm |
| sim, 9 views, noise on, median / max | 3.63 cm / 7.44 cm | 4.72 cm / 8.01 cm |
| sim, the one complete-silhouette view (d1.20_b+30), noise on | 2.65 cm | 1.78 cm |
| same view, geometry only | 1.93 cm | 0.37 cm |

Finding: the fit is exact on a complete silhouette, but in the sim the beaker hides part of the hotplate in 8 of 9 views (completeness split: 10 complete draws, 80 occluded). On occluded boxes the fit is worse than the ray. The hotplate is logged only, so nothing in the world model changes, but the logged located point is worse in most views. Occlusion handling NEEDS A DECISION (fit on unoccluded edges only; no record for occluded boxes; or model the beaker as an occluder).

Stool finding: its box centre is not its axis (legs splay; seat 0.22 m). Located errors 1 to 5 m in the debug view (fused sigma 1.5 cm). Hence logged only (M824).

## Beaker unchanged

Compared with old code (dbbc47e): 360 detection frames and 60 sightings identical (scratch `beaker_equiv.py`).

## Tests (run from the worktree)

| test | result |
|---|---|
| perception_detector_test | exit 0 |
| perception_locator_test | exit 0 |
| perception_fusion_test | exit 0 |
| perception_kinds_world_test (new, 31 checks) | exit 0, 31/31 |
| four_doors_guard_test | exit 0 (after moving two reads from source.py to camera_frames.py) |
| perception_switch_test (sim) | exit 0 |
| perception_no_peek_test (sim) | exit 0 |
| perception_kinds_test | exit 1, 9 of 31 FAIL, all from decided changes (not edited): known kinds list (2 checks), stool per_kind refused, hotplate sigma 3.61 vs 2.24 px, hotplate floor 3.0 vs 2.0 px, hotplate measured sd 3.63 vs 2.24 px, hotplate miss rate 0.136 vs 0.429 at 100 px, hotplate noise-off located error 9.3 mm vs 0 |
| perception_shared_source_test | NOT RUN YET: waiting for the shared memory budget (4 GB needed, 8 GB committed by other jobs) |
| perception_camera_log_test, grounding_test, support_test, scene_heights_test, nav_planner_map_test, safety_filter_structure_test | queued in tmux p2c2_tests after the shared-source test; summary in `data/logs/p2c2_tests_20261215_0331/summary.txt` |

Test added to `experiments/run_tests.sh`. Expectations of existing tests not changed.

## Needs a decision

1. Stool: part label for the seat, another model, or wider sigma (M824). Until then logged only.
2. Occluded hotplate boxes: fit on unoccluded edges, no record, or beaker as occluder (M822).
3. `perception_kinds_test` expectations for M820, M822, M826: update (David or manager; not edited here).
4. Chair kind: no scene has a chair body (M820).
5. Catalogue for test-added objects (M828).
6. Hotplate noise values are the beaker's, PROVISIONAL (M826).
7. Fused sigma understates systematic box-centre bias for round objects (M829; fusion is David's).
8. Stool duplicate of the truth loose entry in perception mode (M824).
