# Part 2a: where missed-object detection, the look request and the look routine are limited to the beaker or skip a "fixed kind" (read-only, before the build)

Written for: David. Tree `/home/vboxuser/projects/openarm-tracer-sim`, main, hash 7fced22b (code unchanged since the hotplate free-joint build and the stand-in changes). Line numbers are of that hash.

## Where the hotplate is treated as fixed (row M922, withdrawn by M1024)
| # | File:line | What it does |
|---|---|---|
| 1 | `src/task_config.py:1237` `PERCEPTION_CFG["fixed_kinds"] = (HOTPLATE_ID,)` | the list of fixed kinds |
| 2 | `src/perception/source.py:902` (`fixed = set(self.cfg.get("fixed_kinds", ()))`) and `:906` (`spots = None if label in fixed else fr.visible_spots_fn`) in `_kinds_frame` | a fixed kind's fusion gets no spot test, so its "not found" look trigger (`src/perception/fusion.py:188-192`) never fires |
| 3 | `experiments/perception_kinds_test.py:70` | a check that pins `"hotplate" in CFG["fixed_kinds"]` (not to be edited by this brief) |

## Where detection of a missed object, the look request and the look routine run on the beaker only
All of these use `self.fusion`, the beaker's fusion. The other kinds have their own fusions in `self.kind_fusions` (`source.py:162`, updated at `:907`); `fusion.update` sets their `look_needed` flag, but nothing reads it.
| # | File:line | What it does |
|---|---|---|
| 4 | `src/perception/source.py:403-415` `_look_aim`: `self.looks.next_name(self.fusion, ...)` and `self.fusion.objects[name]` | picks and aims the next look among the beaker's objects only |
| 5 | `source.py:428-472` `_judge_look`: `self.fusion.objects`, `apply_look(self.fusion, ...)`; called at `:274` with the beaker's own sightings, before `_kinds_frame` (`:277`) | the clear-look judgement (still, moved, lost; M950) only for the beaker's objects |
| 6 | `source.py:488-493` `note_pick_failed`: `self.fusion.objects`, `self.fusion.request_look` | a failed pick asks for a look at a beaker object only |
| 7 | `source.py:495-497` `lost_labels`: `self.fusion.objects` | which labels are lost (the orchestrator skips later steps that name them; M953) |
| 8 | `source.py:499-506` `start_final_looks`: `self.fusion.objects` and `request_look` | the final looks at the plan's end |
| 9 | `source.py:510-516` `report_statuses`: beaker objects only, one key `beaker` | the end-of-run report's statuses (not part of this brief's three items; left as is) |
| 10 | `source.py:894-908` `_kinds_frame` | updates each kind fusion and drops the claimed map; its result is not given to any look judge |
| 11 | `src/perception/look_routine.py:182-196` `LookState.next_name(fusion, ...)` | generic: takes any fusion-like object with `.objects`, no beaker limit |

Not limited to the beaker (checked): `look_routine.py` (aim, zone, read), `look_result.py` (judge, apply), `fusion.py` (`update` look triggers, `request_look`), `robot_moves.footprint` (catalogue, any known kind). `PerceptionSource.moves` (accidental push, grasp, drop, release) tracks the beaker only: not in the three items of the brief, left as is.

## Where the hotplate's position, size or height does not come from the camera or the catalogue (for 2b and 2c)
| # | File:line | What it does |
|---|---|---|
| 12 | `src/world_model.py:496-503` and `:609-612` | the world model's `hotplate` entry (position, top height) is the simulator's truth or the config; `height` is `top - bench top` (0.068 m) |
| 13 | `src/task_config.py:1238` `hotplate_from_perception: False` | the fused hotplate estimate is only logged unless this is True (row M923) |
| 14 | `src/support.py:62-69, 107` `top_of` / `step_support` | the beaker's place height on the hotplate = bench top + the hotplate entry's `height` |
| 15 | `src/world_collision.py:46` | the hotplate's box height |

## What 2b will do and not do
Do: remove 1 and 2; run 4 to 8 and 10 on every fusion (the beaker's and every kind's); give every kind the spot test. The camera stand-in already counts every free-jointed body as occupied (`camera_frames.py` `_occupied_geoms`), and the hotplate has been free-jointed since the Dec 24 build, so a pixel on a present hotplate is not "clear" and a missed present hotplate is not read as empty.
Not do (listed under "Needs a decision" in the build report): 12 and 13, the world model's hotplate entry still comes from the simulator (the stance search, the place height and the grounding read it; switching it to the camera is the `hotplate_from_perception` switch of row M923, a decision for David); 9; the beaker-only `moves`.

## 2c: the hotplate's catalogue height
`OBJECT_CATALOG["hotplate"]` (`src/safety_filter/config.py:135-139`): box, half sizes (0.09, 0.09, 0.03), so `locator.known_height("hotplate")` = 2 x 0.03 = **0.06 m**. Source named in the entry: `models/objects/hotplate.xml geom task_hotplate_base: box half sizes 0.09 0.09 0.03 at z 0.03`. The beaker's catalogue entry is the same kind of source (`models/objects/beaker.xml geom task_beaker_glass`, radius 0.035, half height 0.05, height 0.10 m).
Caveat: the model file also has a top plate (box 0.15 x 0.15 x 0.008, on top of the base), so the hotplate's real top is 0.068 m above its bottom (site `hotplate_top`, z 0.068). The catalogue leaves the 8 mm plate out. Taking the catalogue height as asked makes the recorded height 0.06 instead of 0.068, and `support.py` then places a beaker on the hotplate 8 mm lower than the real top.
