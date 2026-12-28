# Part C: the four tests that fail in the suite, check by check (read-only)

Date 2026-12-27. Nothing was changed: no test, no source, no config. Failing logs: `data/logs/suite_shab_main_<test>.log` (the Shabbat full suite on main). The three
runs of `forced_drop_held_test`, `forced_finger_push_test` and `mpvi_monitor_test` are reproducible in seconds; `search_display_isolation_test` crashes before its first check.

Short answer: **all four failures are out-of-date tests, not bugs in the robot code.** Each test was written before a later decision changed the rule it checks. For each I
name the decision, the measured value, and the change I would propose (David decides; nothing has been edited).

## 1. forced_drop_held_test (17 of 20 checks pass)

What the test does: a scripted hand holds the beaker, then the hold is lost in three ways (the squeeze goes to zero, "pressure"; the fingers close past the held width,
"past_width"; the camera sees the beaker 10 cm away from the hand, "slip"). It checks what the perception chain does at the drop.

| Failing check | What it checks (plain words) | Decision it protects | Measured | Bug or out of date | Proposed change |
|---|---|---|---|---|---|
| pressure 4, past_width 4 (two checks) | After a drop the object's estimated place is the hand's last pad position (within 1 mm), not where the camera saw it | The drop rule: the dropped object is put where the hand let go (original drop rule, M946 and M947) | estimate [0.30 0, 0] against pad [0.32, 0, 0.05] (distance 0.054 m) | **Out of date.** Rows M996 and M1002 changed the rule: a dropped object goes to the pad plus the grasp offset (where in the hand the object was held), `src/perception/robot_moves.py:361-368`. The estimate [0.30, 0, 0] equals the beaker's seeded place EST, so the new rule gives the right answer. The commit message of 1c2c94aa already said these bare-pad assertions now fail and were not edited | Expect `pad + grasp offset` within 1 mm (the offset is read from the object's held state in the test) |
| slip 2 | The camera seeing the beaker 10 cm from the hand makes a drop event ("slip") | Slip detection (M947) | no drop event in 3 s | **Out of date.** Row M1004 (`slip_looks_n = 3`, `slip_gate_sigma = 3.0`, `robot_moves.py:348-358`): one disagreeing camera look is only logged; a slip needs 3 disagreeing looks in a row. The test script shows the beaker 10 cm away from a fixed stub camera, so I expect the looks to be one viewpoint (not measured), and the 3-in-a-row rule is then never met | Feed three looks from different viewpoints (or lower `slip_looks_n` to 1 inside the test). Choosing which is David's: the first tests the real rule |

Side effect: after slip 2 fails the test `continue`s, so the slip case's checks 3, 4, 5, 6a, 6b, 6c and 7 (seven checks) never run. The "20" total therefore under-counts what the test would check
when it passes (27). Fixing slip 2 will bring those seven back; they have not been run since M1004, so they may show further differences.

## 2. forced_finger_push_test (7 of 9)

What it does: a closed finger presses the beaker 4 cm sideways; checks the push rules (M945 depth locator, M946 accidental push).

| Failing check | What it checks | Decision it protects | Measured | Bug or out of date | Proposed change |
|---|---|---|---|---|---|
| 4 | While the beaker is unsettled it is located by the depth locator, and the located points are within 1.5 cm of the new spot | M945: an unsettled object is located from the depth image, not the bench plane | the depth locator was called 6 times but returned nothing every time (0 located points, max error nan) | **Out of date (scene mismatch).** Row M993 (Dec 21, after the test was written on Dec 20) turned `known_occluders` on by default. With it on, `_depth_sighting` uses only box pixels that no known occluder covers. In this stub scene the occluder mask covers all 230400 of 230400 pixels (the stub camera is not placed where the lab map has the bench, so the lab-map fixtures fill the view), so 0 clear pixels, fewer than `depth_min_clear_px` = 50, and the locator returns None. With `known_occluders` set to False for the test only, check 4 passes (checked with a throwaway override, nothing saved) | Set `known_occluders` False in the test's source config (the test checks the depth locator, not the occluder prediction), or give the stub a camera that matches the lab map. This is a test-scene choice for David |
| 6b | After the beaker settles, the sd is smaller than during the push ("the resting sightings re-seed it") | M946 settle rule | sd 0.0200 at settle and 0.0200 during the push | **Out of date.** Row M993 changed `fusion.reseed` (`src/perception/fusion.py:257-276`): resting sightings are fused into the current estimate instead of replacing it, and a sighting from a viewpoint already used is not fused again. The stub camera never moves, so every resting sighting is the same viewpoint and adds nothing: sd stays 0.02. It still fails with `known_occluders` off (8 of 9) | Expect "sd not larger than during the push", or move the stub camera between resting sightings so the new rule has new viewpoints to fuse |

## 3. mpvi_monitor_test (14 of 15)

| Failing check | What it checks | Decision it protects | Measured | Bug or out of date | Proposed change |
|---|---|---|---|---|---|
| "a drop during the pick fails the step with the drop's reason ... and the plan advances to the place, which finishes the plan" | A drop during the pick fails the step (not retried) and the plan then runs the place and finishes | M424 (a failed step is marked failed and the plan advances) and the drop monitor's decision (M044) | attempts list `[(1, 'failed', 'the object was dropped: the finger openi')]`: the failed step is logged, with the drop reason, the monitor decided, one pick attempt, no recover call; the place step is **skipped**, not run | **Out of date.** Row M944 (2026-12-20, commit 3df6129c) supersedes the M424 note: after a failed pick every later step that names the same object, including the place, is skipped, and the arm goes home. The test still expects the place to run (`[(0,'failed'), (1,'done')]`) | Expect the place step skipped: attempts `[(0,'failed')]`, status `["failed","skipped"]`, plan finished. The drop's reason, no retry and the monitor entry (the next check) already pass |

## 4. search_display_isolation_test (crashes before any check)

What it does: replays one moment of an old stance-search staging run (`data/demo_record/rerun_staging_20261211_0250`, recorded Dec 11) and checks that the on-screen display
(ghost, panel, clock) does not change what the policy cameras see, the model or the state (M321).

Failure: `TypeError: state size should equal mj_stateSize(m, sig)` at `mujoco.mj_setState(...)`, line 54, followed by an EGL error while cleaning up. Cause: the recording holds a
state for a scene with `nq` 105; the scene now has `nq` 112 since the hotplate became a free body (M1038). This is exactly the "recordings and their replays" row of
`docs/STALE_RESULTS.md`: a recording from before the hotplate build no longer fits the model. **Out of date (stale input), not a display bug.** The display rule it protects (M321) has no test running now.

Proposed change (David decides): regenerate a staging recording on the current scene and point `RUN` at it, or have the test build its moment from a fresh short run instead of a saved recording (then it cannot go stale again). Until then this test fails for a reason that says nothing about the display.

## What I did not do
No edits to tests, config or code. No new run of the full suite. The throwaway override in section 2 was run in a scratch process and left nothing on disk.
