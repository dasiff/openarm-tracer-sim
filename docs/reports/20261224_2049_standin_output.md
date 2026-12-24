# What the camera stand-in reports per frame (read-only survey; David, Dec 24, 15:47)

Written for: David (design decisions) and the next session that builds Step 2.

## Answer
**One entry per kind (per label), not one per object.** Two beakers in one frame would be reported as ONE merged box. Today this cannot show up in a run, because every scene has exactly one body per kind
(one `task_beaker`, one `task_hotplate`), but the code would merge them if the scene had two.

## Where the reduction to one-per-kind happens (file and line, tree `/home/vboxuser/projects/openarm-tracer-sim`, main, hash 8fc566b8)
1. `src/perception/camera_frames.py:121-126` builds `geom_to_object`, a map {geom id: label}. `object_bodies` is {label: ONE body name} (made in `src/perception/source.py:1106`: `{BEAKER: beaker_cfg["body"], **PERCEPTION_CFG["kind_bodies"]}`). The geoms of two same-kind bodies would get the same label.
2. `src/perception/camera_frames.py:223` calls `boxes_from_segmentation(seg, self.geom_to_object)`.
3. `src/perception/detector.py:65-86` (`boxes_from_segmentation`): it groups geoms by label (`geoms_of.setdefault(name, [])`), builds ONE mask per label (`np.isin(seg, gids)`), and returns ONE box per label: `{label: (u0, v0, u1, v1, px)}`. Pixels of two same-label objects would be OR-ed into one box that spans both.
4. `src/perception/detector.py:143` (`StandInDetector.detect`): `for label in sorted(boxes)`: one detection per key. Its per-object state is also keyed by label: the steady offset and its redraw record `_offsets[label]` and `_draw_ids[label]` (lines 125-126, 214-222), and the random stream `_rng_of(label)` (line 147). So the "steady offset, drawn once per object" is in fact once per label.

## Output form today
- `CameraFrame.boxes` (`camera_frames.py:51`, built at 223): a dict `{label: (u0, v0, u1, v1, px)}`: pixel box (u right, v down, u1 and v1 just past the last pixel) and the visible-pixel count. Source of the labels: the simulator's segmentation render (the only module that reads object truth, M473). No confidence.
- `Detection` (`detector.py:44-60`): `label`, `box` (after the errors), `center_uv`, `px`, `t_capture`, `t_ready`, `sigma_px`, `offset_sigma_px`, `edge_cov_px`, `edge_cov_floor_px`, and logging fields (`offset_draw_id`, `steady_offset_ref_px`, `box_scale_k`). No confidence, no identity.
- Misses (`miss_chance`, linear in px) drop a whole entry; there are no false alarms (`false_alarm_rate` must be 0).

## Consumers (what reads the frame's boxes or the detections)
| Consumer | File:line | Depends on one-per-kind? |
|---|---|---|
| Detector input | `src/perception/source.py:222` `detector.detect(frame.boxes, ...)` | Takes the dict; changes with the stand-in. |
| Perception chain: beaker detections | `source.py:224` and `239` (`beaker_frame = [d for d in frame_dets if d.label == BEAKER]`), loops `for d in beaker_frame` at 255-262 (held branch 247-252) | No. It already handles a LIST of same-label detections per frame. |
| Fusion (merge rule) | `src/perception/fusion.py:152-166` (`update(sightings, ...)`: each sighting is matched to the best same-label object), `fusion.py:195-199` (`seen_together`, M1031) | No. A frame with two same-label sightings gives two matches or two births; `seen_together` is built for exactly this (row M1031). |
| Look routine / look result | `source.py:_judge_look` (candidate loop uses `fusion.objects`, `seen_together`); `fusion.py:185-188` (`unknown_sighting` look trigger) | No. They read fused objects and sightings, not the boxes. |
| Other kinds | `source.py:888-912` (`_kinds_frame`): `for d in frame_dets` locates each non-beaker detection, then fuses `sightings[label]` as a list | No (a list per label already). |
| Sighting log | `source.py:347` `clean = fr.boxes.get(BEAKER)` (logging only: the clean box next to the noisy one) | Yes, one clean box per label; logging only. |
| Passive camera log | `source.py:1082` `_capture_record(fr)` | No (reads pose only). |
| Scene bodies map | `source.py:1106`, `perception/log.py:103` (`bodies`: {kind: one body name}, used for the ORACLE columns) | Yes, one body per kind (oracle log columns only). |
| `CameraFrame.boxes` readers outside src | `experiments/`: studies and checks read `fr.boxes["beaker"]` as the 5-tuple (detector_kinds_study, locator_uncertainty_study, locator_midheight_check, locator_ghost_dump, perception_bias_diagnosis, perception_image_check, ray_whatif_study, postplace_aa_check); `perception_detector_test.py:53-60` pins `boxes_from_segmentation` (a dict, geoms summed by label); `perception_kinds_test.py:309, 372` remove a label from a stub frame's `boxes` to hide it | Yes (the dict-by-label form). |
| Test stubs | `experiments/forced_scene.py:96-146` builds frames with its own `boxes` dict of namespaces and its own stub detector; `perception_kinds_test.KindFrames` builds a `CameraFrame` with a dict `boxes` | Yes, but they feed the dict form and do not use the real camera stand-in. |

## Stop condition
Not met. No consumer in `src/` needs one-entry-per-kind in a way that cannot change: the chain, the fusion, the merge rule and the look code already take a list of same-label detections, and the two src places that assume one box per label are the stand-in's own box builder and the detector's per-label state, plus two logging spots. The dict form is relied on by experiment scripts and two tests, which a build can keep working by leaving the dict where it is (see Step 2 plan).

## Step 2 plan (to be built; implementation choices, no numbers)
- New per-object list on the frame, `CameraFrame.objects`: one `ObjectBox(label, instance, box, px)` per visible object (instance = the scene body's name, internal, never given to the fusion). Two same-kind bodies give two entries with the same label.
- `CameraFrame.boxes` (dict) stays, built from the list as the largest-pixel box per label, so every reader of the dict keeps working.
- `object_bodies` accepts one body name or several per label; `geom_to_object` is kept; a new `geom_to_instance`.
- `StandInDetector.detect` takes the list (or the old dict: one entry per label as before); its steady offset and draw record are kept per instance; the random stream stays per label; the draw order is sorted by (label, instance), which equals today's order when each label has one object. With one object per label the output must be byte-identical.
- `source.py:222` passes `frame.objects` when the frame has it, else `frame.boxes`.

## What the recognition net gives that the stand-in will not
GroundingDINO returns per detection: a box (normalised centre-width-height), a confidence score (logit) and the matched text phrase; it can return several overlapping boxes for one object. The stand-in gives pixel corner boxes and a label, no confidence score (a miss is all-or-nothing by pixel count), no duplicate or overlapping boxes, no false alarms. The stand-in's extra fields (`px`, `sigma_px`, the edge covariance, logging fields) do not exist in the net and are the stand-in's error model.

## Needs a decision
1. The `instance` key (the scene body's name) lives in the stand-in only so that each object keeps its own steady offset; the net has no object identity. OK to keep it internal? (Built that way unless you say otherwise.)
2. Whether the net's confidence score should be added to the stand-in (not built; no number to choose it from).
