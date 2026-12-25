# Task D: the hotplate learned from the camera: NOT BUILT (stop condition met), with the list of truth reads

Written for: David. Read-only task (Dec 25 loose ends, task D). No code was changed for D. Tree: main, after the Dec 25 commits A to C. Line numbers are of that tree.

## Plain-language summary

I stopped at D, as the brief says to when it needs behaviour that does not exist and would need a new choice. Three things in D have no existing machinery:

1. **"A step that needs an unseen hotplate looks with the camera, moving only the neck."** Today the look routine (`src/perception/look_routine.py`, `LookState.next_name`) aims the neck at an object that already has an entry in a fusion (it needs an estimate to aim at). Nothing aims the neck at an object nobody has seen yet. There is no neck-only scan (no list of pan and tilt angles to try, no dwell, no limit). Which angles to sweep, how many, and for how long are new numbers and a new routine. The grounding module's "search" is a stub that answers "not implemented" (`src/grounding.py` `make_search_stub`).
2. **"If still unseen: warn, skip the steps that depend on it, do the rest."** The skip hook exists (`orchestrator.skip_dependents`), but it is wired only to a failed pick and to a lost object. A grounding failure still stops the whole plan (`src/orchestrator.py` line 33: "not wired to the grounding yet: a grounding failure still stops the plan, see M944"). Turning the stop into a skip changes how an existing failure is handled, and the brief does not say which failures (hotplate only, or any unfound object).
3. **"Its position, top and facing must come from the camera."** Position (x, y) can come from the hotplate's kind fusion (already built, `PERCEPTION_CFG["hotplate_from_perception"]`, row M923, today only overwrites x and y of an existing truth entry). The top is the bench top plus the catalogue height (0.068 m after task B), so it needs no camera. Facing: the camera stand-in reports a box only; nothing estimates a box's yaw. The beaker's "facing" is always upright (`UPRIGHT_QUAT` in `src/perception/source.py`), which is right for a cylinder but not for the hotplate's square footprint. Using yaw 0 would be a guess of a number David has not given.

Also, deleting the hotplate entry before it is seen makes every reader of `world.get("hotplate")` fail with a KeyError; the beaker's own sighting code does one (`PerceptionSource._sighting`, `plate = world.get(HOTPLATE_ID)`), as do the stance search and full check (list below). Each would need its own "no hotplate" branch; that is a design change across about twenty files, not one.

What already exists and was NOT changed: the hotplate is a known kind, has its own fusion (`kind_fusions["hotplate"]`), its own look rules since M1043, and (task C, today) its own robot-moves rules.

## Every place a run reads the hotplate from simulator truth (lists only; stance selection and the demo generator are not changed)

### The world model's hotplate entry (the root: everything below reads this entry)
| File:line | Read |
|---|---|
| `src/world_model.py` 405, 493 to 510 | `SimGroundTruthSource` reads `data.site("hotplate_top").xpos`, `data.xmat` and `data.xquat` of the hotplate body each refresh and writes the entry (position, up axis, quaternion). This is the "sim_truth" source and also the fixtures part of the "perception" source |
| `src/world_model.py` 583 to 620 | the config source builds the entry from `TASK_CFG["hotplate_xy"]` and the scene heights |
| `src/perception/source.py` `_export_kinds`, `_overwrite_hotplate` | with `hotplate_from_perception` True the fused x and y replace the truth entry's; z, axis and quaternion stay truth |

### Stance selection (reads the entry above, or the model directly)
| File:line | Read |
|---|---|
| `src/stance_select.py` 40, 160, 213, 421, 480 to 491 | `plate_top_z_world(world)` from the hotplate entry's catalogue geometry; `missing_for_search` stops with "object not in the knowledge base: hotplate (the survey must run first)" in "world_model" mode; in "oracle" mode it builds `SimGroundTruthSource` (truth) |
| `src/task_beaker_hotplate.py` 137 | the stance-search cache key includes `task_cfg["hotplate_xy"]` |
| `src/task_beaker_hotplate.py` 247 to 249 | `view_points`: `data.body(HOTPLATE_BODY).xpos` and the geom `task_hotplate_base` size |
| `src/task_beaker_hotplate.py` 294, 295 | `view_points_world`: the entry's catalogue geometry (the world model route) |
| `src/stance_checks.py` 71, 323 | the occlusion meter and `beaker_on_hotplate_clearance` read the hotplate body and the geom `task_hotplate_top_plate` in the scene model |
| `src/stance_twins.py` 149 to 153 | reads the geom `task_hotplate_top_plate` |
| `src/task_points.py` 21, 34 to 48 | builds the 12 task points from `task_cfg["hotplate_xy"]` and the plate geom |
| `src/stance_score.py` 79 to 82, 211, 297, 409 to 457 | scores with `scene.hotplate`, a box given by the caller |
| `src/mink_arm.py` 37, 117; `src/nav_footprint.py` 17, 56; `src/home_clearance_map.py` 26, 31 | the planner's furniture list and the navigation maps use the hotplate body of the scene model by name |
| `src/full_check.py` 393 to 409, 451, 743 | the full check reads the hotplate entry and the body's `site_pos` offset |

### The demo generator and scene setup (simulator tools, not the robot's own reads)
| File:line | Read |
|---|---|
| `src/stance_finder.py` 12, 347 | `arm_for()`: "the arm rule of the demo generator (design plan section 5)"; it scores reach from the scene's hotplate and beaker positions |
| `src/layouts30_generate.py` | draws `hotplate_xy` for the 30 layouts |
| `src/episode_start.py` 33 to 70 | `place_hotplate`: writes the free joint's start pose from `TASK_CFG["hotplate_xy"]` (scene setup) |
| `src/cat_demo.py` 36 | reads `hotplate_xy` for the cat's place |
| `src/pour_scene.py` 133 | the second beaker's start height from the hotplate body's `xpos` z |

### Support height, success check and the oracle (scoring: allowed to read truth)
| File:line | Read |
|---|---|
| `src/oracle.py` 221 | success check: beaker base z against the `hotplate_top` site |
| `src/end_of_run_report.py` | the report's ORACLE column |
| `src/support.py` 62 to 69, 107 | place height on the hotplate = bench top + the entry's `height` (the entry: truth today) |
| `src/mpvi_modules.py` 311, 458, 480; `src/trajectory_dryrun.py` 222; `src/scratch_state.py` 22, 280 | carry, recovery and waypoint heights from the entry's top |
| `src/mpvi_modules.py` 452 | the scripted recovery rule reads the beaker/hotplate contact from the simulator ("sim ground truth", labelled so in the code); the scripted pick/place stand-in keeps this |

## Needs a decision (to build D)
1. The neck-only look for an unseen object: which pan and tilt angles, how many, the dwell at each, and where in the pipeline it runs (before the step's stance check? at grounding?).
2. Whether a grounding failure of an unseen object skips its dependent steps (all unfound objects, or the hotplate only), and the warning text.
3. The hotplate's facing: upright with yaw 0 (the beaker's way) or something else; the camera cannot measure the yaw.
4. Which readers of `world.get("hotplate")` get a "no hotplate" branch, and whether the stance search must stop (as M932 does today) or the step is skipped.
