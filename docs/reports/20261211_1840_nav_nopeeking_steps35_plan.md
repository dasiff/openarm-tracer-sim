# Navigation no-peeking steps 3 to 5 (Job 11): plan and interim choices

Date: 2026-12-11 18:40 UTC. Branch nav-nopeeking-35 (from nav-nopeeking 931e3e2). Read-only plan; the build follows step by step.
Decisions applied: N2, N3, N7, N8 (David, Dec 11; plan report docs/reports/20261211_1304_navigation_nopeeking_plan.md section 6).

## Step 3 (N2): route planner map from the lab map plus the world model's furniture

- Today: `src/staging_source.py:489-491` (nav_build) builds the planner obstacles with `obstacles_from_model(model, scene_now())`, the convex hull of every collidable geom at its live pose (`src/nav_footprint.py:55-93`), loose furniture included.
- Change: `planner_obstacles(fixture_map, world)`: the 23 fixtures of `data/safety_filter/lab_map.json` (`src/fixture_map.py`) plus the world model's furniture outlines. Same dict shape as before. New key `NAV_CFG["planner_cylinder_sides"]` = 16 (PROVISIONAL: sagitta 1.9 % of the radius).
- Loose furniture still comes from the world model, which is sim truth until perception (stage 7).
- The lidar near-field stop (part of N2) is NOT in this step list and is not built.
- Checks: a grid comparison against the old obstacles (scene, queued), pinned follow tests must still pass, follow-off pipelines byte-identical.

## Step 4 (N7): route follower on the estimate; turns in place only until confident

- Today: `src/staging_source.py:475-476` refuses follow-on with the localizer; the follower (`src/nav_follower.py:97-99`) already reads `obs["base_pose"]`.
- Change: remove the refusal; reset the route controller at the START handover and after relocation (read-only finding: `staging_source.py:846` resets only the drive controller on resume, so the follower may keep a stale route after a relocation; to be confirmed in the build); keep the start turn and the relocation turn in place; DRIVE only after handover.
- Confidence: the self-orientation `confident` state (5 cm and 2 degrees at 95 %) gates the handover; belt keys `drive_confident_pos_sd_m` = 0.03, `drive_confident_heading_sd_rad` = 0.02 (PROVISIONAL, unmeasured).
- Conflict found: the self-orientation procedure drives forward before confidence (creep up to 1.0 m when the circle is not clear, `self_orientation.py:615`; 0.5 m retry after a failed full turn, `:633`). N7 says "no forward driving until the estimate is confident", so the run manager applies N7 as written: these forward moves are removed and such a start stops and reports. The stage 5 study (28 of 30 starts) depended on them; the effect is measured and listed under Needs a decision.

## Step 5 (N3): simulated tilt sensor for the lean check

- Today: `src/staging_source.py:585-589` reads the lean from `world.base_pose().quat`; in localizer mode the quaternion is level, so the check is off.
- Change: `src/tilt_sensor.py` (true lean through the robot sensors door plus bias and noise). `TILT_SPECS`: sd 0.1 deg, bias 0 (PROVISIONAL), every control tick. Used in localizer mode only, so the truth-pinned logs stay byte-identical.

## N8: localizer versions of the key follow tests

- New `experiments/nav_follow_localizer_test.py` and `experiments/nav_pipeline_follow_localizer_test.py`; the pinned tests stay. Pass criteria: the same checks plus the arrival error against the 2 cm and 1 degree line (PROVISIONAL).

## Needs a decision (David)

1. N7 and the self-orientation creep and retry: applied as written (removed); restore them as an explicit exception?
2. Belt values 0.03 m and 0.02 rad, and the action when the belt fails at handover (built: stop and report).
3. Tilt sensor in localizer mode only; sd 0.1 deg, bias 0.
4. Planner cylinders: 16 sides.
5. N2 lidar near-field stop: needs its own step and margin.
6. Loose furniture stays sim truth through the world model until perception.
7. Pass criteria of the localizer test versions.
