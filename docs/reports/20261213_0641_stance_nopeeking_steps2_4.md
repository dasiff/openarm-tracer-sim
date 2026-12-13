# Stance no-peeking, steps 2 to 4 (2026-12-13, 06:41 UTC)

Branch stance-nopeeking (worktree ot-stance-nopeeking, from step 1 at 00a829d). Plan: `docs/reports/20261211_1558_stance_nopeeking_plan.md` (branch shabbat-reports), rows S4, S5, S6, N2, N3.
Step 5 (N5) not done. No push. Behaviour meant to stay byte-identical; the manager's byte check (manual bench CSV, stance_select_pipeline_test, edge_sampling_test) was NOT run here (see "Not run").

## Results at a glance

| Step | Row | Commit | What changed | Compare result (stand-in, exact ==) |
|---|---|---|---|---|
| 2 | S6 | 34f17fd | stance_select.py step_target: `carry_z_ref` = `plate_top_z_world(world)` (was the sim copy's `plate_top_z`) | EQUAL in all 4 layouts (plate top 1.028 m, diff 0) |
| 2 | S5 | (not switched) | view points stay on the legacy `view_points` | NOT EQUAL: hotplate box 8 mm off; margin moves on a moved layout. Left as is. |
| 3 | S4 | f17aef5 (WIP), final commit below | `PathClearance.sync` takes the world's objects from the scratch; `FullCheck.sync` calls it; `apply_stance_selection` syncs before the sampler gate | EQUAL: body check (4 stances) and IK arm clearance (hand, arm, pairs) in all 4 layouts |
| 4 | N2 | 95d892a (WIP), final commit below | `FullCheck._place_hotplate`: hotplate body position from its world entry at each sync (geoms kept) | EQUAL: placed body equals the layout pose exactly (diff 0.000e+00) |
| 4 | N3 | 95d892a (WIP) | cache key hashes the hotplate entry (position, shape, catalogue geometry) and the beaker entry shape, in place of `model.body_pos[hotplate]` | Key repeatable; a 1 mm moved entry or a changed beaker shape changes the key; restoring them restores the key |

Compare run for steps 3 and 4 (final code, the run that counts): `data/logs/stance_nopeeking_compare_s4b_20261213_053846.log` (git-ignored). Result: **57 of 57 required comparisons exactly equal**; information rows listed below. Peak RSS 3.7 GB, exit 0. Earlier run for step 3 only: `data/logs/stance_nopeeking_compare_s4_20261213_053227.log` (36 of 73 "equal" there, the rest being the S5 rows and a strict beaker check that was then corrected; the S4 body and arm rows were already equal).

Layouts compared: the task layout; beaker and hotplate moved 15 cm in x; moved 10 cm in x and y; the task layout with a test post (`scene_post`, through `sampler_scene.posts_scene`).

## Step 2 (S6 switched, S5 not switched)

- **S6, switched.** `plate_top_z(ctx.model, ctx.data)` (a read of the sim copy) becomes `plate_top_z_world(world)`. `world` is the same world the sampler uses. In all layouts, legacy `plate_top_z`, `plate_top_z_world` and `WorldModel.plate_top_z()` are exactly equal. The import of `plate_top_z` in stance_select.py is gone; `task_points` still re-exports it.
- **S5, not switched.** `view_points_world` differs from the legacy `view_points` in the hotplate box: the catalogue box is 8 mm higher than the model's base box (see the shape table). Point max difference 8.000 mm in all layouts. The view margin at the staging stance is equal on the task layout and on the 10 cm layout, but on the 15 cm moved layout it moves from 0.21534 to 0.21074. The switch would change view verdicts. Needs David's choice of the hotplate box (see Needs a decision).

## Step 3 (S4: the body check and IK clearance read the same world)

- `PathClearance.__init__` records the qpos addresses of every joint whose body is not under base_link (`world_qadr`). `PathClearance.sync(q)` copies those values from the check's scratch state (`scratch_state`, the same scratch `StanceChecks` uses). The robot's joints and the base keep the values `place()` and `body_distance` set (both arms at home, fingers open), as before. This keeps the output identical: the robot's sensed joints are not the documented home pose, so copying them would have changed the body check.
- `FullCheck.sync` (full_check.py:381) calls `self.clear.sync(q)`.
- `apply_stance_selection` (stance_select.py:458) calls `fc.sync(world, sensed_q)` before the sampler's gate. The gate calls `fc.clear.body_distance` before any full check, so without this it would read the start state. In the stand-in this is the same state as before.
- Result: body check and IK clearance EQUAL in all four layouts (70 non-beaker world joints equal to 0.000e+00). The beaker's free joint moves to its layout position in the scratch (before: the model's origin). Its geoms are not in `PathClearance.world` (full_check.py excludes the beaker body), so this does not change any number. Recorded as an information row.

## M385 answer (test-added objects)

**Yes, they reach the full check's private model.** `experiments/sampler_scene.posts_scene` replaces `src.full_check.load_task` (sampler_scene.py:41, :49) with a version that adds the hook. `FullCheck.__init__` builds its own sim with `load_task` (full_check.py:305), so the `scene_post` body is in `fc.model` (compare row "M385 scene_post body is in the check's private model": EQUAL).

Routes beyond that:
- The world model writes `scene_` bodies as entries (world_model.py:455-456, `_scene_entry` at :406). These entries have no "body" or "quat" property, so `scratch_state` (scratch_state.py:116) does not place them; they keep the model pose. That is correct for static posts.
- `PathClearance` and `StanceChecks` see the post's geoms through the model (static body).
- Gap, not fixed: a test object with a free joint would be an entry but would not be placed in either scratch, so it stays at its scene-file pose in both. Nothing in the repo does this today.

## Step 4 (N2/N3: hotplate from the world entry; cache key from the entries)

- `FullCheck._place_hotplate(world)` (full_check.py:384) writes `m.body_pos[hp] = entry.position - site_pos[hotplate_top]` at each sync. It raises if the hotplate body is rotated or not on the world, which the model does not do. No entry: nothing written. Geoms kept.
- Placed pose: exactly the layout pose (diff 0.000e+00 m) in all layouts, including the 15 cm moves. A 1 mm move of the entry moves the body by 1 mm (sensitivity).
- Cache key (`_key`, full_check.py:435, called from `check` with the world): the model's hotplate `body_pos` is no longer hashed. Instead: the hotplate entry's position (rounded to 6 places), `shape` and `catalog_geometry`, and the beaker entry's `shape` and `catalog_geometry`. Results checked: the key is repeatable; a moved hotplate entry gives a different key (a miss, not a stale hit); a changed beaker shape gives a different key; restoring the entry or the shape restores the original key.
- **The key string changes in form** (new inputs hashed). The hotplate term is now the top-face centre, 0.068 m above the body origin (in the stand-in: entry z 1.028 m, body origin z 0.960 m), instead of the body origin. The cache key appears in the check logs (`cache_key`, full_check.py:746) and in each result (`key`, full_check.py:824). **If the byte check compares those logs or results, the key field will differ; the check outcomes (`ok`, `failed`, `reason`, heights) are unchanged.** See Needs a decision.
- Open read count: the old key's `model.body_pos` read is gone; the guard's known-open total for full_check.py goes from 11 to 10 (total 92 to 91).
- Not done under N2/N3: the world's catalogue shape for the hotplate and beaker is NOT changed to the exact model shape. That would change the safety filter's shapes (the filter reads `catalog_geometry`) and the ray test, and the choice between the filter's shape and the model's shape is David's (see the table). The stance path reads the model's own geoms, so the stand-in result is the same either way.
- Not done: S7 (`stance_checks.py:274-282`, the placed-beaker clearance reads the hotplate top and the beaker shape from the model) and S14 (`staging_source.py`, the staging watch). Both still read the model. S2 is done for the full check's copy; the StanceChecks copy is not.

## Shape difference table (read-only question)

Hand-derived from the model files (`models/objects/hotplate.xml`, `beaker.xml`, `src/beaker.py`, `src/safety_filter/config.py` OBJECT_CATALOG) and the catalogue function. Not a simulation run.

| Object | Exact model shape (what the stance checks use) | Filter and ray-test primitive (catalogue) | Max surface difference |
|---|---|---|---|
| Hotplate | Base box 180 x 180 x 60 mm, z 0 to 60 mm; top plate 150 x 150 x 8 mm, z 60 to 68 mm (site at 68 mm) | One box 180 x 180 x 60 mm, z 8 to 68 mm (entry at the top face) | **8 mm**: the catalogue bottom is 8 mm above the model's bottom; the catalogue top corners outside the plate are 8 mm above the base top |
| Beaker | Hollow: 48 thin wall segments, outer radius 35 mm, inner radius 33 mm, 100 mm tall; 2 mm bottom disc | Solid cylinder radius 35 mm, half height 50 mm | **33 mm** at the centre of the open mouth (the solid's top face; the wall is 33 mm from the axis). Outer wall: 0.07 mm (flat-segment polygon vs circle) |

Both numbers match the S5 point differences (hotplate 8 mm) and what the filter treats as solid (beaker interior).

## Guard

`experiments/four_doors_guard_test.py` passes (exit 0). The per-line labels for `src/full_check.py` were keyed to old line numbers; they were moved to the new lines (same labels and texts). Five new reads were labelled SCRATCH or NAME ONLY (the hotplate placement and the sync write). One read was removed by the key change, so the full_check open count is 10 (was 11).

## Not run

- The manager's byte check: manual bench CSV, `stance_select_pipeline_test`, `edge_sampling_test`. Not run here (the stance runs are heavy and the simulator budget was busy; my compare runs waited about an hour for memory). The expected differences: none in the check outcomes; the `cache_key` and `key` fields change (see above).
- `full_check_test`, `home_pose_test`, `scene_heights_test`, `stance_select_moved_test`, `mpvi_pipeline_test`: not run.
- Step 5 (N5): not started, as instructed.

## Records and status

- Decision rows M580 to M585 are in `docs/mpvi_decisions.md` (step 2 commit). M580 N1 (look-first), M582 N5, M583 N4, M584 N6 (k = 2, PROVISIONAL), M585 N8 are records, not built. M581 N2/N3 is built in part (the full check's private model and the cache key; not the catalogue shape).
- `docs/design_plan.md` section 18.8 has the status table (updated for S4, N2, N3 in the final commit).

## Needs a decision (David)

1. **Hotplate box (S5, and the catalogue used by the filter, ray test and S6).** Options: (a) keep the catalogue box as is (S5 stays legacy, 8 mm high); (b) change the catalogue to the base box z 0 to 60 mm (fixes the 8 mm; changes the filter's output and the plate top used by S6); (c) two boxes (base and plate) for the view and checks, one box for the filter. Nothing chosen.
2. **Beaker shape for the filter and ray test (N3).** Options: (a) keep the solid cylinder (conservative: 33 mm of mouth counted as solid); (b) the hollow ring for the stance checks only, the cylinder for the filter.
3. **Catalogue shape for known objects (N2/N3 as decided, not done).** Whether the world entries' `catalog_geometry` becomes the exact model shape: this changes the safety filter's output, so it waits for 1 and 2.
4. **Cache key (N3).** The key string changes in form, so any byte-compared log or result that contains `key` / `cache_key` will differ. Options: (a) accept, the check outcomes are unchanged; (b) hash the placed body position (bytes identical to the old key in the stand-in; it still comes from the entry) and add the entry shapes only where they change the answer.
5. **N7 (M266 superseded?)** Still open: confirm that the stance search reads the world model, not the simulator.
