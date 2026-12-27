# Plain-language cards for the provisional rows M1057 to M1067 (Part H)

Written for: David, to confirm or undo each judgment call quickly. Each card: what was chosen, why, what it changes, how to undo it, the alternative. Commits are on main unless it says "branch". "Undo" means `git revert <commit>` on main, written out in each card; nothing here has been pushed.

## M1057: the place destination needs the object's name (main, b3f218b1)
- **Chosen:** `set_place_destination(entry_id, object_id)` no longer assumes the beaker. Every caller must say which object is being placed.
- **Why:** a default of "beaker" would quietly give the destination to the wrong object once other objects can be placed. You asked for the default to go.
- **What it changes:** the orchestrator already passed the name, so runs are unchanged. One test call (`perception_release_slip_test`) got the argument "beaker"; it still passes (85 checks).
- **Undo:** `git revert b3f218b1` (the default comes back).
- **Alternative:** keep a default for old callers; or pass the name through a config value.

## M1058: the second depth-noise stream ("kinds") stays (main, no code change)
- **Chosen:** objects other than the beaker draw their depth noise from their own random generator, as built in M1056.
- **Why:** adding or removing another kind then never changes the beaker's numbers, which keeps old results repeatable.
- **What it changes:** nothing today. It is a record that the stream is kept.
- **Undo:** nothing to undo. To remove the stream you would edit `_kinds_depth_rng` in `src/perception/camera_frames.py`; every existing perception baseline would change.
- **Alternative:** one shared stream (simpler; beaker results then depend on which other kinds are in view).

## M1059: the depth-sighting helper call in the forced tests (main, 1a3769c6)
- **Chosen:** `forced_scene.py` calls the depth sighting with the world, as the depth locator now requires; the counting wrapper in `forced_finger_push_test` takes the extra argument. No check was changed.
- **Why:** the two tests crashed in their helper before they could check anything.
- **What it changes:** they now run and fail on their real checks: `forced_drop_held_test` 17 of 20 and `forced_finger_push_test` 7 of 9. Those failures were there before today (same at 02a65ddc). The wrapper edit was the manager's call; the brief named only `forced_scene.py`. Details per check: report `20261227_2300_failing_tests_c.md`.
- **Undo:** `git revert 1a3769c6` (the two tests crash again).
- **Alternative:** leave the wrapper alone and let the finger-push test crash (it would then hide its real failures).

## M1060: selftest rename map and the 6 GB list (main, 62573a0d)
- **Chosen:** `runner_limits_selftest` reads the old name `four_doors_guard_test` as `no_peeking_guard_test` through a one-line map; `nav_pipeline_follow_localizer_test` joins the suite's 6 GB list.
- **Why:** the dated audit report must not be edited; the localizer test was killed at the 4 GB default and passes at 6 GB (14 of 14 in both suites).
- **What it changes:** the selftest passes 56 of 56; the localizer test no longer dies in the suite.
- **Undo:** `git revert 62573a0d`.
- **Alternative:** edit the audit file's name; or give the test a lower memory use instead of a bigger cap.

## M1061: forced_failed_pick_test expects M944's behaviour (main, eed2e6ec; the commit message starts "WIP:")
- **Chosen:** after a failed pick the place is skipped, so checks 3 to 6 now expect "place skipped, no failure code, never ran, no line in the failure log".
- **Why:** the old expectations said the place runs after a failed pick, which contradicts M944. The test failed only for that reason on today's code. It passes 6 of 6 (peak 4.28 GB, needs 6 GB).
- **What it changes:** only this test's expected values. Behaviour is unchanged.
- **Undo:** `git revert eed2e6ec` (checks 3 to 6 fail again).
- **Alternative:** change M944 so the place still runs after a failed pick (a behaviour decision, not a test edit).

## M1062: a new scene-builder reference file (main, d0f8b632)
- **Chosen:** `scene_builder_same_test` compares against `scene_builder_reference_20261225_free_hotplate.json`; the old reference is kept.
- **Why:** the model differs from the Dec 15 reference only by the hotplate's free joint, its start position moving into the start state and its decided mass (2.124 to 2.000 kg). I counted the mass as part of "the free joint" because it was decided with it (M1034); your brief said "free joint and height", and no height differs.
- **What it changes:** the test passes 12 of 12 against the new file.
- **Undo:** `git revert d0f8b632` (the test fails again against the old file).
- **Alternative:** keep the old reference and mark the test stale; or reject the new mass.

## M1063: the hotplate comes from the camera (branch hotplate-camera, e7b8a28f and 253b12a8; NOT merged)
- **Chosen:** in a perception run the world model has no hotplate until three camera sightings confirm it; the entry then comes from the fused estimate (position from the camera, size from the catalogue). Flag `PERCEPTION_CFG["hotplate_from_camera"]`, default True on the branch.
- **Why:** you asked for the hotplate to be learned like the beaker, with no truth read in a run.
- **What it changes:** only perception runs on the branch. Two tests changed expectations (`perception_switch_test`, `perception_kinds_test`). The end-to-end run fails the place (M1067).
- **Undo:** do not merge; or set the flag to False (truth hotplate again, branch otherwise inert); or delete the branch later.
- **Alternative:** a placeholder from the catalogue before it is seen (rejected by your brief); fuse truth and camera.

## M1064: the neck-only search sweep (branch, e7b8a28f)
- **Chosen:** when a step needs an object that has no entry, the neck sweeps its allowed pan range in steps of half the horizontal field of view, at tilts that cover the bench, three frames per aim, using the head's own move time. The base never moves.
- **Why:** nothing existing could look around; your brief gave the step size. The tilt rule, the three frames and my reading of "settle time" (dwell plus travel) are my choices.
- **What it changes:** takes about 21 s in the smoke test (13 aims). Never ran in the seed 1 run (the hotplate was seen while driving).
- **Undo:** do not merge; or remove `begin_search` and the orchestrator's "searching" status.
- **Alternative:** a smaller sweep around the last known place; a sweep that also turns the base.

## M1065: an unfound object skips its steps (branch, e7b8a28f)
- **Chosen:** if an object is still not found after the search: warn, skip the step and the steps that name it, do the rest; the plan result is FAILURE "object not found".
- **Why:** your brief. The result code and wording are mine.
- **What it changes:** only when a perception source is present.
- **Undo:** do not merge; or remove `unfound` and `skip_dependents`' use in `src/orchestrator.py`.
- **Alternative:** stop the whole plan; ask for help; return SUCCESS for the steps that ran.

## M1066: the hotplate's facing is unknown (branch, e7b8a28f)
- **Chosen:** no knob detection; the entry has no orientation, so readers use an unrotated box.
- **Why:** the stand-in cannot see the knob and the brief says "otherwise unknown".
- **What it changes:** harmless while the hotplate is unrotated, as in all four task scenes. A rotated hotplate would be modelled wrongly. See report `20261227_2330_hotplate_facing_f.md`.
- **Undo:** n/a (a missing feature).
- **Alternative:** a knob detection; a catalogue facing; a mandatory facing before a place.

## M1067: the margin finding, open (documentation)
- **Chosen:** nothing. The branch's place fails because the safety filter's margin (3 x sd) around an estimated hotplate stalls the move over it; I did not choose a fix.
- **Why:** every fix is a new rule or number.
- **What it changes:** the recommendation not to merge the branch. The measurement is in `20261227_2100_margin_vs_uncertainty.md` with eight options.
- **Undo:** n/a.
- **Alternative:** the eight options of that report.
