# Known kinds fused into the world model (night step 1b; rows M920 to M924)

Branch step1-b-known-kinds (worktree ot-night-1b), from overnight-locator-fix. Not pushed.

## Built
1. Hotplate errors = the beaker's four top-level values without the glass factor: 3 px, 2 px, 400 px, 50 px (M920, supersedes M721's 2, 1, 200, 25).
2. Known kinds list: UNCHANGED (beaker, hotplate). OBJECT_CATALOG holds beaker, hotplate and bench_top (a surface) only. The scene's loose bodies
   (fire_extinguisher, lab_stool, microscope, balance_scale, test_tube_rack, erlenmeyer_flask, graduated_cylinder, bunsen_burner, waste_bin, rolling_cart)
   have no catalogue kind, and the standard scene has no scene_ test bodies. None qualifies (M924, needs David: a perception-side height table, or
   OBJECT_CATALOG entries, which are the safety filter's and would change its geometry for those bodies).
3. Fusion: src/perception/source.py keeps one PerceptionFusion per non-beaker kind (kind_fusions); the beaker keeps self.fusion. A confirmed object of a
   catalogue kind other than beaker/hotplate becomes its own entry (kind object, found detector, id '<label>_<k>', catalogue height, shape, base point).
   Hotplate: PERCEPTION_CFG hotplate_from_perception (default False): True overwrites the 'hotplate' entry's x and y once confirmed (z, properties,
   phrases kept; catalog_geometry rebuilt; found detector). fixed_kinds (hotplate) are fused with no "seen empty" rule (M922).
   Kinds log: seven new columns at the end (fused x, y, z, sigma, status, sightings, error against the ORACLE).
4. Grounding: checked in perception_kinds_test check 8 with a stool entry present: 'the beaker', 'the glass beaker', 'the full beaker', 'the hotplate',
   'the hot plate', 'the stool' each resolve to the one right entry. Note (existing behaviour, not changed): 'the empty one' matches every entry without
   contents, furniture included.
5. Switch OFF is untouched: the new code is only reached from PerceptionSource. Beaker bit-identity: the beaker's fused state (hex floats, with and
   without a hotplate in view) is identical before and after the change on the test stub (run on the stashed old code and the new code, cmp identical).

## Tests (all exit 0 in the worktree)
perception_kinds_test (56 of 56 checks), perception_fusion_test, perception_detector_test, perception_locator_test, perception_switch_test,
perception_no_peek_test, perception_shared_source_test, perception_camera_log_test, grounding_test.

## ON run (real chain: render, detector, locator, fusion, world model)
experiments/perception_kinds_sweep.py: 9 views (3 distances x 3 bearings) x 7 s = 63 s of simulated time, the camera moves between views, objects stay.
Log data/logs/kinds_sweep_20261220_031327.log (exit 0, 54.5 s wall, peak RSS 2.69 GB); output data/kinds_sweep/20261220_031327/ (git-ignored).
Run twice in one process, hotplate_from_perception False then True. 316 frames, 308 beaker detections, 315 hotplate detections.
- Hotplate, single detections (kinds log): horizontal error against the ORACLE body: median 41.9 mm, p90 78.0 mm (315 rows).
- Hotplate, fused (confirmed after 3 sightings; 313 of 315 rows confirmed): final estimate error 14.7 mm, sigma 12.7 mm; over the rows the fused error has
  median 14.7 mm, p90 44.6 mm (early rows, before the views accumulate).
- Switch False: the 'hotplate' entry is found 'map', error 0.0 mm (truth fixture untouched). Switch True: found 'detector', xy error 14.7 mm, z unchanged.
- Beaker entry (fused, both runs identical): 0.82 mm from the truth.
- No extra entries appear in the scene (no catalogue-kind loose object): entries are the 10 truth furniture entries, beaker, bench, hotplate.
  The extra-entry path (stool) is exercised only by the pure test with a temporary catalogue entry.

## Not done / open
- No loose kind was added (M924). The extra-entry path has no real-scene run.
- A hotplate overwrite with the switch True is not run through the stance search or a pick and place; only the entry and its catalog geometry are checked.
- Only the bench plane is tried for the other kinds (an object on the hotplate would be located on the bench plane).
- The short run does not move the objects, so the "moved" rule for non-fixed kinds is untested on a real scene.
