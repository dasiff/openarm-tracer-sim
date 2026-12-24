# Anti-aliasing off in the camera stand-in's segmentation render (David, Dec 24)

Written for: David.

## Plain-language summary
The stand-in's segmentation picture (which object each pixel belongs to) was drawn with edge smoothing on. Smoothing blends the id colours of neighbouring objects at their edges; the blended colours can decode to ids that belong to nothing, and for two objects next to each other one such id fell outside the renderer's table and stopped the render (IndexError, found in the two-beaker scene). Now that one render is made with smoothing off, the way the oracle's segmentation render already is. The scene's own setting is put back at once (checked: 4 before, 4 after), so no other render changes.
Effect on today's boxes: every box's pixel count goes UP (by 20 to 105 px) because the stray edge pixels are now counted as the object; box edges move by at most 1 px, with one exception (a 25 px move of one hotplate edge in one of eight extra views, where a stray pixel had stretched the box). Labels are unchanged. The seven named tests pass before and after with identical check lines.

## Step 1 and 3: the stand-in's output on the forty real frames
The forty frames are the ones of the Dec 24 stand-in build (default task scene, seed 3, t = 0.2 k, k = 0..39). The robot does not move in them, so the forty are ONE view repeated (1 distinct frame). To have more than one view I also recorded 8 other head views (pan and tilt shifted by 0.3, 0.15 or 0.1 rad); these are an addition, not part of the brief.
Files: `data/logs/aa/frames_before.json` (hash b3058fea) and `frames_after.json` (hash 0a4eb521); recorder `aa_record.py` (scratchpad).

| | boxes | with a changed pixel count | with a changed edge | largest edge change | largest pixel-count change | labels |
|---|---|---|---|---|---|---|
| 40 frames (one view, 2 objects each) | 80 | 80 | 40 (the hotplate's right and bottom edge, 1 px) | 1 px | +73 (hotplate 2274 to 2347); beaker 447 to 467 (+20) | same |
| 8 other views | 16 | 16 | 13 | 25 px (one hotplate top edge) | +105 (hotplate 3927 to 4018 is +91; 1711 to 1773 is +62; the largest is hotplate 2259 to 2364) | same |
Beaker: edges unchanged in the 40-frame view; px 447 to 467.

## Step 4: before and after (one at a time, CAP_GB=4, tree /home/vboxuser/projects/openarm-tracer-sim)
Before: hash b3058fea. After: hash 0a4eb521. Logs `data/logs/aa/`.
| Test | Before | After | Checks changed |
|---|---|---|---|
| perception_two_beakers_test | exit 0 (1) | exit 0 (1) | none (its own detail line is identical: the test sets anti-aliasing off itself) |
| perception_detector_test | exit 0 (32) | exit 0 (32) | none |
| perception_spawn_wait_test | exit 0 (17) | exit 0 (17) | none |
| perception_look_result_test | exit 0 (31) | exit 0 (31) | none |
| perception_fusion_test | exit 0 (30) | exit 0 (30) | none |
| forced_moved_hidden_test | exit 0 (8) | exit 0 (8) | none |
| forced_end_of_run_test | exit 0 (18) | exit 0 (18) | none |
The test's own anti-aliasing line was left as it is. Extra (scratch copy, not in the repo): the same test with that line removed also passes at 0a4eb521 (no IndexError), so the stand-in no longer needs it.

## Not done
- No scene or experiment other than the seven tests was rerun; baselines, reference runs and recordings that include the stand-in's boxes (perception log, sighting log, `data/cc_baseline`, pick-end runs) were not regenerated; their detections will differ by the pixel counts above. Not listed in STALE_RESULTS.md (not asked).
- The full suite was not run.

## Needs a decision
1. Detections in any saved run that used the stand-in (perception logs, the layouts runs) were made with smoothing on; their box edges differ by up to 1 px (25 px in a rare case) and pixel counts by up to about 100. Mark them STALE as for the hotplate change?
2. The pixel counts feed the miss chance (linear between miss_none_px and miss_full_px) and the box scale; a few percent more pixels shift these slightly. No number was changed.
