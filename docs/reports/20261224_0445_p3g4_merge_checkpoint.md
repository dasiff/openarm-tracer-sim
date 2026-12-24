# Checkpoint E1: does the branch's stepped turn apply to the normal remembered-start turn? (read-only)

Written for: David. **Result: yes. The merge (parts E2 to E5) was NOT done, as the brief says.**

## Plain-language summary

The branch `p3g4-lost-sweep` (tip e6f6a8dc) makes the robot turn in place in steps of 5 degrees with a 0.5 s stop and a camera check at each stop. I read the branch's code and main's code to see whether that only happens in the whole-map search and the relocation, or also in the normal start, where the robot remembers its last parked pose.

The stepping is switched on by one condition: a camera is given to the self-orientation procedure (`self.depth is not None`). It is not tied to the whole-map search. The remembered-start turn goes through the same function as every other turn (`_begin_turn` to `_start_turn` to `_want("turn")`). On main, every normal run builds that camera: the switch `camera_position_check` is on by default, and the localizer runtime passes the camera to the procedure with the remembered pose. So the normal start, as well as the search and the relocation, turns in 5 degree steps with stops. I am sure of the code path. I am less sure of the size of the effect on a normal start: the branch's timing numbers (59.3 s against 23.8 s median to handover) come from its 30 lost-start study, not from a remembered start run.

Nothing was merged, and the guard approvals (E3), the rename (E4) and the before and after tests (E5) were skipped, as the brief requires when the answer is yes. The branch is untouched.

## Evidence (file and line)

Branch `p3g4-lost-sweep` (e6f6a8dc), `src/self_orientation.py`:

- Line 540 (main file; the branch has the same line): `self.depth = None if camera is None else DepthChecker(...)`. The stepping is conditioned on `self.depth`.
- `on_tick`, state "idle" (branch lines 641 to 651): the remembered pose skips only `_whole_map_start()` (line 644, `self.remembered_pose is None`); then `self._circle_clear()` and, when clear, `self._begin_turn()` (line 651). The same call serves the whole-map start and the remembered start.
- `_begin_turn` (branch lines 747 to 751) calls `self._start_turn()`; `_start_turn` (line 753) sets `look_first` and calls `self._want("turn")`; `_want` (line 760): with a camera it enters the "look" state for `look_dwell_s` (0.5 s) before the turn.
- `on_tick` line 678: `if self.depth is not None and self._step_done(): self._want(self.state)`; `_step_done` (line 770) is true after `look_turn_step_deg` (5 degrees, `robot_specs.py` SELF_ORIENTATION_SPECS) of turn. So each 5 degrees, a stop.
- Remembered-start specific code in the branch, lines 727 and 813: the turn stops at confidence and the pose is handed over; at line 813 the camera confirmation (`_camera_confirm`) for `nxt in ("turn", "end")` with a remembered pose hands over directly. This code is inside the stepped machinery, so the remembered start is meant to run through it.

Main, `src/self_orientation.py`: `_begin_turn` (lines 719 to 723) sets `self.state = "turn"` directly: no stops. That is the behaviour the branch replaces.

How a normal run gets the camera on main:

- `src/robot_specs.py:287`: `"camera_position_check": True` ("ON BY DEFAULT", NAV-75).
- `src/localizer_setup.py:104 to 108`: `make_localizer_runtime` builds `SimDepthCamera` when that switch is on and passes `camera=camera` with `remembered_start(...)` to `LocalizerRuntime`.
- `src/localizer_runtime.py:83`: `SelfOrientation(lidar, maps, model, seed=..., remembered_pose=self.remembered_pose, camera=self.camera)`. Line 185: the relocation builds it with `remembered_pose=None` and the same camera.
- `src/episode_runner.py:104`: normal runs register `make_localizer_runtime(model, data, seed=...)`.

## What the branch measured (not a remembered start)

Branch report `docs/reports/20261215_0827_nav76_upper_body_sweep.md`, section 3 (30 lost starts, the self-orientation study): median time to confidence 11.35 s to 21.56 s; median time to handover 23.8 s to 59.3 s; "about 2.5 times the main run's". I did not run a remembered start with the branch.

## Decision for David

Whether the stepped turn (0.5 s stops, 5 degree steps) is wanted for the normal start, or only for the lost start. If only for the lost start, the branch needs a change (for example, step only when `remembered_pose is None`); that is a design choice and was not made. Until then the branch stays unmerged.

## Technical block

- Branch tip e6f6a8dc, merge base dbbc47e5, 11 commits ahead of main, 8 files (docs, `src/depth_check.py`, `src/robot_specs.py`, `src/self_orientation.py`, `experiments/start25_retry_diagnosis.py`).
- Main at the time of reading: e16327d3. No file of the branch or of `src/` was changed. No test run for E (E5 skipped).
