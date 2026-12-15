# 3b pick miss: split and where the target comes from (David's read-only check, Dec 15)

Branch p3b-pickmiss (from p3b-route-shape). Logging-only wrapper experiments/pick_miss_split_run.py; no src/ change.
Status at writing: the logging run is queued for simulator budget (CAP_GB=6, alone). Numbers are added when it finishes.

## 1. Where the pick's targets come from (code, read-only)

Short answer: the grasp targets are computed for the robot's CURRENT ESTIMATED base pose and the beaker's estimated position, at the moment
the pick starts. Not for the planned staging pose.

- src/mpvi_modules.py:287-297 plan_pick(obj), called once when the pick step starts (src/mpvi_modules.py:368):
  - line 289: b = world.object_pose(obj)["position"]  (the beaker estimate from the world model)
  - line 295: f = forward()  (the robot's heading now)
  - line 297: W = pick_waypoints(b[:2], hg, ..., atan2(f), k, cfg)  (OVER, standoff, IN = [b_x, b_y, hg], lift, back)
- src/mpvi_modules.py:246-248 forward(): yaw = world.base_pose().yaw  (the world model's base = the localizer's estimate on this branch)
- src/mpvi_modules.py:256-259 pick_approach(): also uses forward() (the approach direction).
- The arm's kinematics use the same base: src/mpvi_modules.py:214-216 sense() refreshes the scratch with the sensed joints; src/scratch_state.py:84
  base = self.world.base_pose() (the estimate). So the IK solves the arm's joints so that (estimated base) + (joints) reaches the target,
  and the arm's "waypoint reached" test (src/mpvi_modules.py ~601) measures the pad in that same estimated frame.
- The planned staging pose only enters through the stance check (src/stance_select.py:209-214 pick_path specs, expanded by
  src/task_points.py:114 expand_pick_points for each approach angle k). That is the check's plan; the executed pick does not read it.
  The approach angle k is the one the check passed; the directions themselves are recomputed from the estimate (line 295).

Consequence: everything the arm does is in the estimated frame. The arm cannot see the base's true error. If the estimate is off by e,
the physical pad lands about e away from the beaker (translation part; the rotation part is small at 0.46 m reach).

## 2. Option D (recompute the grasp target at the hand-off from the current estimate), reassessed

- Already the case: the target is computed from the estimate when the pick starts (line 289, 295). A recompute at the hand-off changes
  nothing unless the estimate moves between the pick's start and the IN move.
- It cannot correct a base estimate error: the arm solves in the estimated frame, so it places the pad where the estimate says, and the
  physical miss stays.
- It helps only if the localizer's estimate changes during the pick (a late update). Size: unknown until the run shows the estimate's change
  between the pick's start and the CLOSE (the logging run records every localizer tick).
- Pros: small code change; no motion change. Cons: does not reach the cause; can move the target by the estimate's jumps (the 3h logs show
  jumps of 0.7-0.96 m in layouts 9 and 11, so a recompute could also move the arm the wrong way).

## 3. What the logging run will split (plan)

Miss at CLOSE (true pad vs true beaker) = (a) base estimate error at the grab (est minus true base, this is what the arm cannot see) +
(b) arm tracking error in the estimated frame (pad in the estimated frame vs the IN target) + (c) beaker estimate error (beaker estimate minus
true beaker, from object_pose calls). Base arrival error vs its own target = true base minus the goal stance (the staging's goal,
x 1.0314, y 1.1156, heading -123.0 deg). Estimates come from the localizer's rows, truths from episode_log.csv, the pad from the FK helper
(experiments/route_follow_grasp_fk.py, as used in the 3b diagnosis).

## Numbers

(to add after the run)
