# Camera stand-in reports every object in view (build and results; David, Dec 24, 15:47)

Written for: David (design decisions); the survey is in `docs/reports/20261224_2049_standin_output.md`.

## Plain-language summary
Before: the camera stand-in drew ONE box per kind of object, so two beakers in one picture would have become one wide box and one detection. Now: it reports one entry per object, each with its label, like a recognition net does (a box and a label per detection). Two beakers give two entries with the label "beaker", two detections, and the fusion keeps them as two objects.
With one object per kind (every scene today) nothing changes: 120 detection records from the real scene are identical before and after, and the five named tests give the same results, check for check.
The new check builds a scene with a second real beaker, runs the real chain, and passes. While building it I found that the segmentation render can crash when two objects sit next to each other (see Needs a decision 1).

## Changes (main)
| Step | Commit | What |
|---|---|---|
| 1 | 0572d0ac, (line-number fix) | survey report |
| 2 | 2ad62805 | `detector.py`: `ObjectBox`, `objects_from_segmentation`, `detect` takes a list or the old dict; steady offset and draw record per instance. `camera_frames.py`: `CameraFrame.objects`, several bodies per label, `geom_to_instance`; `boxes` dict kept (most pixels per label). `source.py`: passes `frame.objects` to the detector when the frame has it. |
| 4 | 5f1dde54 | `experiments/perception_two_beakers_test.py` (one check), registered in `run_tests.sh` |
| docs | next commit | rows M1039, M1040; design plan note (18.x "Not built" line); README; progress |

## Step 3: before and after (one test at a time, CAP_GB=4)
Before: `/home/vboxuser/scratch/si_before`, hash f607c1e4 (same code as 8fc566b8 plus the survey report). After: `/home/vboxuser/projects/openarm-tracer-sim`, hash 2ad62805. Logs `data/logs/si/`.

| Test | Before | After | Checks that changed |
|---|---|---|---|
| perception_spawn_wait_test | exit 0 (17) | exit 0 (17) | none |
| perception_look_result_test | exit 0 (31 PASS/ok lines) | exit 0 (31) | none |
| perception_fusion_test | exit 0 (30) | exit 0 (30) | none |
| forced_moved_hidden_test | exit 0 (8) | exit 0 (8) | none |
| forced_end_of_run_test | exit 0 (18) | exit 0 (18) | none |
The PASS/ok lines of all five are line-for-line identical before and after.
Also run (not asked): perception_detector_test exit 0 before and after; perception_kinds_test exit 1 in BOTH trees (`AttributeError: 'WorldObject' object has no attribute 'empty_count'`, line 397, already failing before this change; the design plan notes the old-rule tests fail).
Real-scene identity: 40 frames, detector run on real renders: 120 records, hash d1d6d6c20bf23438 before and after (`boxes` dict included).

## Step 4
`perception_two_beakers_test` (hash 2ad62805 plus the test): PASS. Entries [beaker/task_beaker 467 px, beaker/task_beaker_b 453 px]; 15 frames, 30 detections; fused beaker_0 and beaker_1 confirmed, errors 1.3 mm and 6.8 mm, seen together, none moved.
On the old code the test cannot run: `CameraFrames` takes one body per label (TypeError), so the old stand-in has no way to report two.

## Not built
- A confidence score (the net's); false alarms; duplicate boxes.
- No scene file has two same-kind objects; the second beaker exists only in the test.
- The experiment scripts that index `fr.boxes["beaker"]` were not changed (the dict is kept).

## Needs a decision
1. **The segmentation render can raise IndexError when two objects are neighbours.** The stand-in renders segmentation with anti-aliasing on; blended edge colours between two objects can decode to an id outside the renderer's table (`mujoco/rendering/classic/renderer.py:241`, table size = scene geoms + 1). Seen in a two-beaker scene at 10 cm spacing (id 311 against 306). The oracle's own render already turns anti-aliasing off for this reason (`camera_frames.py` _oracle_fields). In a run where a second object appears next to a known one this would stop the run. The test turns anti-aliasing off in its own model. Fixing it in the stand-in changes edge pixels, so boxes and px of today's scenes would change; not done.
2. `instance` (the scene body's name) is kept in the stand-in so each object has its own steady offset; the net has no object identity. OK to keep it internal?
3. A confidence score for each detection: no number to choose it from; not built.
4. The experiment scripts and `perception_kinds_test` still read the dict `CameraFrame.boxes` (one per label). Move them to `objects` when needed.
5. `perception_kinds_test` fails before and after (not caused by this change).
