# Final message: surface exemption build (queued build task, row M1068)

Written for: David. This is the final chat message of the task, saved before it was sent. Full detail: `docs/reports/20261228_0700_surface_exemption.md`.

## Summary in plain words

I built your rule on the branch `hotplate-camera`. While the robot picks up or places an object, the surface the object rests on (or goes onto) no longer has a safety margin for the wrist, hand, fingers and held object of that hand. A lower surface is also exempt only if the things between it and the object are thinner than 10 mm plus three times their combined position uncertainty, and the search never goes past the bench. Your two examples came out as you described: a 5 mm plate on a table gives plate and table exempt; the 68 mm hotplate on the bench gives the hotplate exempt and the bench not. Inside an exempt surface's danger zone the wrist and hand are limited to 0.04 m/s (the speed the landing routine already uses; both of its landing speeds are 0.04). The forearm, the elbow and everything beside the stack keep the full margin. The filter learns the object, the step type and the destination from the plan step, what rests on what from the world model, and the bench from the lab map; it never reads step names from the scripted stand-in and never reads the simulator. When a link or a thickness is missing, it stops there and writes a note.

The result is mixed, and I do not recommend merging `hotplate-camera`. Seed 1, which failed before (place 100.71 mm off), now succeeds (18.65 mm off; main gets 9.44 mm). But seeds 2 and 3 both fail at the pick, while main passes all three seeds. I ran each on the branch with the rule switched off to see whose fault it is. Seed 2 fails the same way with the rule off: the hotplate lies beside the beaker, your rule does not exempt things beside the stack, and its camera uncertainty gives it a 63 mm margin that stops the hand. Seed 3 passes with the rule off and fails with it on: the forearm is pressed against the bench's margin while the hand goes down, and with the hand's bench pairs removed the filter's push solver runs out of rounds and holds the arm still. So the build fixes one seed, breaks one and leaves one broken. I changed nothing to try to fix them, as you asked.

The full suite on the branch gives 126 of 136 passing, with the same 10 failures as main and as the branch before this build, and one new passing test (the whole-task camera test from part A). The two read-only questions are answered in the report: the held-beaker offset is the beaker sliding down between the finger pads (the filter fixes it in the hand once, at the grasp, and never updates it), and the 22 mm bias is the geometry of the object's outline box (the box centre lies lower in the image than the object's true centre; the locator only corrects that for round objects).

## Technical block

**Branch and commits** (branch `hotplate-camera`, worktree `~/projects/ot-hotplate-camera`; not merged, not pushed; `deps/` symlink noise not committed): merge of main 7784dc13; code 6b5e750c ("WIP" in its message: the code is complete, the message was written before tests); progress d4094c36, 3686cef4; docs 9405122a (row M1068, design plan status, README), 704a4432 (file name fix). On main: report 34872f01 (with 90895749 and the first report commit eb80fb6e), progress 0b362c8e, this message (next commit).

**Files changed in the code commit** (16 files, +558/−41): new `src/safety_filter/exempt_stack.py`, `surface_exemption.py`; changed `touch.py` (one pair-rule line), `braking.py` (zone limit, cache keys), `shapes.py`, `world.py`, `tick.py`, `config.py`, `safety_filter_plugin.py`, `mpvi_modules.py`, `commands.py`, `control_loop.py`, `task_config.py` (switch `SAFETY_FILTER_PLUGIN_CFG["surface_exemption"]`, default True, PROVISIONAL). No file under `experiments/` changed.

**Speed used:** 0.04 m/s = `min(PICK_PLACE_CFG["slow_speed_m_s"]=0.04, ["place_creep_m_s"]=0.04)` (transit `speed_m_s` 0.12 not used), applied as the arm's tool-point speed target through the braking layer's S-curve, min'd with the look-ahead ceiling. Not applied to the gripper's own open/close motion.

**Tests**
| test | result |
|---|---|
| existing safety_filter_*_test, 34 files, none changed | 29 exit 0; spec and sequential_push killed (143) at the 4 GB cap, exit 0 at 6 GB (peak 2.74 GB); step_limit, braking_rest_latch, guard_landing exit 1 "default switch is on", identical on main |
| throwaway stack scene (`~/scratch/m5/stack_scene.py`, outside the repo) | 41 of 41 PASS |
| part A whole-task camera test (`pipeline_perception_success_test`) | PASS, 18.65 mm, 14 min |
| full suite, tag `build_dec28` (4 h 07 min) | 126 of 136; the 10 failures are identical to main and to the branch before: forced_drop_held, forced_finger_push, gripper_force, mpvi_monitor, no_peeking_guard, reach_map_restamp, safety_filter braking_rest_latch / guard_landing / step_limit, search_display_isolation |

**Seeds** (`pipeline_pick_place_run.py --seed N --perception`, 6 GB cap, 12 to 17 min each, peak 4.66 GB)
| seed | branch with the rule | branch, rule off | main |
|---|---|---|---|
| 1 | SUCCESS 18.65 mm (rerun bit-identical) | FAILURE 100.71 mm (Dec 25) | SUCCESS 9.44 mm |
| 2 | FAILURE: pick STALL at IN, 6.1 mm short | FAILURE: pick STALL at IN, 23.0 mm short | SUCCESS 3.76 mm |
| 3 | FAILURE: pick STALL at DOWN, 41.2 mm short | SUCCESS 30.17 mm | SUCCESS 4.14 mm |

**Seed 1 detail (true distances from a throwaway observer outside the repo; mm)**: stack for the place: hotplate exempt, bench not (68 mm between, limit 10 + 3 × 15.3 = 55.9 mm); pick: bench exempt.
| part | pick: bench | place: hotplate | place: bench |
|---|---|---|---|
| wrist (exempt) | 23.1 | 49.4 | 112 |
| hand (exempt) | 23.6 | 48.4 | 113 |
| fingers (exempt) | 21.3 | 46.0 | 111 |
| held beaker (exempt) | −0.3 (resting on it) | −0.5 (set down) | 67.3 |
| forearm link 6 (not exempt) | 17.2 | 88.6 | 103 |
| forearm link 5 (not exempt) | 15.4 | 92.7 | 104 |
Top speed in the zones: wrist 0.030, hand 0.035 (inside the hotplate zone), held beaker 0.058 leaving the bench and 0.070 entering the hotplate zone (S-curve slowing, about 0.9 s), fingers 0.175 (gripper opening, not limited). Contacts: no arm part touched either surface; beaker on the bench max 2.64 N (resting, then lift-off at 70.64 s); beaker on the hotplate from 81.52 s, peak 10.6 N on one contact point at 82.18 s while the fingers open, 0.5 N at rest.

**Read-only answers** (report sections 7a, 7b; nothing changed): (a) `HeldTracker._attach` fixes the held pose in the hand frame once (`touch.py:409-418`); the real beaker slides down in the pads about 2 mm per second from the lift on (+0.1 mm at the grasp, +13.8 mm at the landing, run B). (b) With the exact camera (believed = true pose), the ideal outline box of the true hotplate gives −18.5 mm along the line of sight, the catalogue box −14.3 mm, the stand-in's box −20.7 mm, the fused estimate −22.2 mm; the locator is exact for the true centre pixel; the round-object correction exists only for cylinders.

**Reports and logs:** `docs/reports/20261228_0700_surface_exemption.md`; this message `docs/reports/20261228_1030_final_message_surface_exemption.md`; logs in the worktree `data/logs/dec28/` (`build_seed*`, `base_seed*_off`, `main_seed*`, `build_partA`, `sf_*`, `bias_b`), suite `data/logs/suite_build_dec28_summary.txt`; per-run `<run>.exempt.json` in `data/safety_filter/plugin_runs/`; throwaway scripts `~/scratch/m5/` (`stack_scene.py`, `seed_obs.py`, `obs_an.py`, `exempt_off.py`, `bias_b.py`).

**Not done:** merge or push (not allowed); a repo test file for the stack logic (the 41 checks are in the throwaway; say if you want `experiments/surface_exemption_test.py`); a per-part split of the plugin's top-speed number (it reports 0.83 m/s, one tick of finger motion at 68.69 s); a landing-force baseline on main.

**Noticed, not changed:** `SURFACE_ZONE_SPEED_M_S = None` in `config.py` is a placeholder (the number comes from `PICK_PLACE_CFG` at start-up); departure from CLAUDE.md: no Haiku subagents were used in this task (as disclosed earlier); the two exit-143 kills of spec and sequential_push at the 4 GB cap had no cause I could find.

**Needs a decision (David):**
1. Merge of `hotplate-camera`: I recommend not (1 of 3 seeds pass with the build, 3 of 3 on main).
2. Seed 2: the hotplate beside the beaker keeps its camera margin (63 mm here) in the pick; your rule does not cover neighbours. Options: leave, a different margin for an estimated allowed-contact surface beside the object, a smaller sd, a different sd rule.
3. Seed 3: the rule changes the push solver's path at a spot where the forearm is on the bench margin. Options: a read-only study of the solver at that spot, put link 6 or link 5 in a different class, or accept.
4. "Wrist" = link 7 only (my reading), and the zone speed limit does not slow the gripper's own opening and closing (0.175 m/s measured). Confirm both.
5. The held-beaker slide (+14 mm at landing): leave, add a downward allowance (a new number), or re-estimate the held offset during the carry.
6. The box outline bias (−18.5 mm geometric): model the outline exactly for box objects, aim at the bottom edge (needs the unknown yaw), or add it to the claimed sd.
7. Whether to add the stack-logic checks as a repo test.
