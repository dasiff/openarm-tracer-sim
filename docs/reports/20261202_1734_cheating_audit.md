# "Are we cheating?" audit: simulator state read by code meant for the real robot

Date: 2026-12-02, 17:34 (local). Read-only audit. No code, config or tests were changed, nothing was run (no tests, sims or scripts), nothing was committed or pushed, and this file is not staged.

## 0. Method and limits

- Scope: every module under `src/` (about 150 files), plus the scripts the control loop and episode runner import at runtime.
- Search: grep over `src/` for the sim-state patterns in the brief (qpos, qvel, xpos, xmat, geom_xpos, site_xpos, contact, ncon, qfrc_*, actuator_force, sensordata, body_mass, mj_ray, mj_multiRay, mj_collision, mj_forward, mj_name2id, copies of MjData, segmentation renders, and name-based helpers such as `true_`, `oracle`, `privileged`, `cheat`, `ground`). The broad pattern matches **656 lines** in `src/`. Those lines include comments, docstrings and logging, so they are not classified one by one.
- Followed every helper that receives a MjModel or MjData into its callers (orchestrator, manipulation module, stance checks, full check, trial run, safety filter, control loop, staging, grounding, mock policy).
- Entries below are **grouped reads**: one entry = one kind of read in one function, with its file:line sites. There are 55 entries in total. Where I did not open a file, the module list says so.
- Labels quoted are the code's own text. "Suggestion" marks a possible real-robot source; nothing here is a decided design.

## 1. Module list (STEP 1)

Abbreviations: **R** = RUNTIME (would run on the robot), **S** = SCRIPTED ROUTINE (test stand-in for the VLA), **X** = SIM-ONLY. "grep-clean" = the sim-API grep found no hit in that file. "not opened" = I did not read it beyond its name and grep result.

### 1a. RUNTIME (R)

| File(s) | Why it is runtime | Sim reads? |
|---|---|---|
| `control_loop.py` | Shared loop: observations, command arbitration, bridge limits, holding, weighing, sag, safety-filter call | Yes: observation (187-215), base pose (1111), base yaw (1289), effort (1157, 1302). Also calls `mj_step` (its own stepping is SIM). See A1-A4, D6 |
| `bridge_clamp.py`, `bridge_override.py`, `bridge_shrink.py` | Command bridge limits | grep-clean |
| `commands.py`, `chunk_player.py`, `rate_limit.py`, `logger.py`, `alert_sound.py`, `keyboard_source.py`, `teleop_source.py`, `vla_instruction.py` | Command types, operator inputs, text, alerts | grep-clean (teleop_source: 7 hits, placeholder fake source only; not opened in detail) |
| `safety_filter/` (package, 13 files) | Filter core. Imports MuJoCo only for its own robot-only model FK (`robot_model.py:36-38`, `shapes.py`, `arm_fk.py`, `arm_conversion.py`). Takes objects and base pose as inputs | Package itself: no world read. See D7, C5, C6 |
| `safety_filter_plugin.py` | Glue: builds the filter's inputs from the live sim each tick | Yes: D7, C2, C5 |
| `stance_checks.py` | Home clearance, placed-beaker clearance, view margin, occlusion | Yes: D8, D9 |
| `full_check.py` | Full stance check (IK path, clearance, view, occlusion) | Yes: D8, D9, C9 |
| `stance_select.py` | Stance selection, reach-to-object mapping, path-in and carry checks | Yes: C4, U1, U2 |
| `stance_finder.py` | Quick search (finds stance candidates) | Yes, fixture geometry only (bench slab, pedestal, link0): U1 |
| `home_clearance_map.py` | Furniture clearance precomputed for the quick search | Yes, fixture geometry: U1 |
| `reach_map.py`, `reach_model.py`, `stance_sampling.py`, `stance_passes.py`, `edge_sampling.py`, `usable_edges.py` | Reach maps, sampler, edge usability | `reach_map.py` grep-clean; `reach_model.py` takes object xy from its caller; `stance_passes.py:92-93` sets qpos and calls `mj_forward` (own FK); `usable_edges.py:44-50` reads furniture geoms (U1) |
| `bench_stance.py` | Stance region from camera silhouettes (cached) | Yes: silhouettes from sim renders of the robot and the scene, `bench_stance.py:74-86`, `149-193`. Part of D9 |
| `eagle_view.py` | Image-margin check of the fixed eagle camera | Kinematics only from the model camera pose |
| `trajectory_dryrun.py` | Trial run of a stance | Yes: D10, D8 |
| `nav_footprint.py`, `nav_grid.py`, `nav_planner.py`, `nav_smooth.py`, `nav_follower.py` | Navigation footprint, grid, A*, smoothing, route follower | `nav_footprint.py` yes (C8); `nav_follower.py:99,159-160` yes (D6, D11); grid/planner/smooth not opened in detail (no grep hit) |
| `staging_source.py` | Base approach and arm staging (command source) | Yes: D6, D8, D11, U1 |
| `base_control.py` | Twist to base velocity | Yes, base yaw from qpos quaternion: D6. Writes free-joint qvel (sim actuation): A11 |
| `arm_kinematics.py`, `mink_arm.py` | Arm FK and IK solvers | grep-clean or model FK only (A9) |
| `arm_collision.py`, `elbow_guard.py`, `geo_kin_self_collision_filter.py` | Arm self-collision and elbow guard | Yes, robot's own geoms and scratch copies of qpos: A10. `arm_collision.py:67-78` also reads bench geoms (U1) |
| `gripper_geometry.py` | Pad and tool frame from the robot's own geoms | Yes, own geoms: A8 |
| `gravity_ff.py` | Gravity feedforward | Yes: `model.body_mass` of arm bodies, COM, qpos: A5 |
| `weight_estimate.py`, `lift_weigh.py`, `held_mass_ramp.py`, `held_load_valid.py` | Held-mass weighing, landing cue, validity gate | Yes, `weight_estimate.py:117-131` reads `actuator_force`: A6. `lift_weigh.py`: no sim hit. `held_mass_ramp.py`: no sim read in code (`data.time` appears in a docstring only) |
| `sag_layer.py`, `sag_nudge.py`, `release_relax.py` | Sag correction, motor lag, release relaxation | Yes: model gains and damping, pad FK, qpos: A7 |
| `holding.py` | Holding verdict (squeeze and finger position) | Inputs passed from control loop: A14 |
| `open_catch.py` | Open catch while holding, stall detection | Yes, finger qpos and qvel: A14 |
| `grasp_rules.py`, `move_rules.py`, `approach_angle.py` | Grasp and move rules, approach angle choice | grep-clean |
| `task_points.py` | Pick and place task points | `task_points.py:44-46` plate top from scene geom: U1 |
| `task_beaker_hotplate.py` | Scene heights, reset, `check_success` | Mixed. Heights (U1), reset places beaker at config xy (D10), `check_success` is used by the oracle (D1) and the episode (D13). Classed as SIM-ONLY in 1c, with those entries |
| `world_model.py` | Knowledge base of objects and fixtures; `SimGroundTruthSource` is the sim source | Yes: C1, D4 |
| `world_collision.py` | Grasp-pose collision vs world boxes | Object boxes from the world model (C1); bench boxes from sim geoms (`world_collision.py:114-141`, U1) |
| `mpvi_modules.py` | World builder, oracle checker, scripted manipulation, recovery | Mixed. See 1c (SCRIPTED) for the routine. The world builder (`:70-88`), oracle (`:678-721`), recovery (`:417-462`) are RUNTIME-level. See D1, D3, C2, C3 |
| `mpvi_pipeline.py` | Pipeline assembly; default checker `"oracle"` | Yes: passes the oracle as deciding checker (D1) |
| `mpvi_monitors.py` | Drop monitor (decides), carry-slice monitor (log only) | Drop monitor: finger opening (A15). Oracle held verdict logged only (B2). Carry monitor: B4 |
| `orchestrator.py` | Plan executor: step outcome, retry, operator, stop | Yes: D2 |
| `grounding.py` | Phrase to world-entry matching; pick and place start checks | Yes: D5 |
| `mpvi_planner.py`, `mpvi_prompts.py`, `mpvi_schemas.py`, `mpvi_postprocess.py`, `mpvi_plan.py`, `llm_gemini.py`, `rate_limit.py` | Gemini plan call, prompts, schemas, keyword checks, hand-written plan | No sim reads. Planner sends **text only** (`mpvi_planner.py:29-30`) |
| `mpvi_vlm.py` | VLM checker: sends a rendered camera frame and the completion text | Frame via `obs["render"]` (A12). Oracle verdict computed beside it (D1) |
| `policy_source.py` | Policy adapter (obs from control loop) | Obs passed through; no direct sim reads (`policy_source.py:81-99`) |
| `lidar.py` | Simulated lidar (ray scans of the sim) | Yes, `mj_multiRay` (`lidar.py:165-174`). Not wired into runtime: C10 |
| `localization_map.py` | Localization map built from the scene file | Built from scene file, not running sim (`localization_map.py:1-20`). Not wired: U4 |
| `furniture_map.py` | Layered floor occupancy from scene geoms (path-in, blocked cells) | Yes, fixture geoms: U1, U2 |
| `world.py` (in safety_filter/) | Lab-map source and world adapter | Yes: C5 (adapter), U3 (lab map) |
| `object_detector.py` (in safety_filter/) | Object identity for held objects | Yes: C6 |
| `robot_specs.py`, `task_config.py` | Robot constants and config | Constants only; several PLACEHOLDER values (see section 7, item 10) |
| `robot_helpers.py` | `arm_ids` (runtime); `make_contact_monitor` (used only by episode runner) | `arm_ids`: no sim read. Contact monitor: B1 |
| `sequential_policy.py`, `task_policy.py`, `support.py`, `base_contacts.py`, `approach_angle.py` | Policy and support helpers | Not opened in detail (`task_policy.py`, `support.py`, `base_contacts.py`, `sequential_policy.py`): see U6 |
| `cameras.py` | Adds camera bodies to model and renders | Model building (X), render source for A12 |
| `pedestal.py`, `battery.py` | Placeholder pedestal actuator and battery mount, added at load | X (model building). Pedestal joint reads: A13 |
| `beaker.py`, `pour_scene.py` | Beaker model, pouring scene | X (model building; `pour_scene.py` not opened) |

### 1b. SCRIPTED ROUTINE (S): the scripted pick-and-place (test stand-in for the VLA)

| File | Role | Sim reads? |
|---|---|---|
| `mpvi_modules.py`: `make_scripted_manipulation` (`:197-676`), `make_scripted_navigation` (`:90-122`) | Scripted pick and place: plans from object poses, drives the arm, recovers | Yes: C3, D3, D8, D6 (see section 6) |
| `mock_policy.py` | Mock VLA: same plan, served as a "policy" with a labelled cheat input | Yes: C7, D12, A16 (see section 6 and 7 item 8) |
| `task_beaker_hotplate.py` (`BEAKER_ON_HOTPLATE_PLAN` routing) | Test task | See 1a |

### 1c. SIM-ONLY (X): simulator, scene building, tests, logs, viewers

| File(s) | Why | Sim reads? |
|---|---|---|
| `simulator.py`, `replay.py`, `run_record.py`, `search_timeline.py`, `stance_search_logging.py`, `stance_failure_log.py`, `signal_trace.py`, `elbow_clearance_log.py`, `cat_demo.py`, `episode_runner.py` (judging, timeouts, success), `task_beaker_hotplate.py` (scene and `check_success`) | Simulator wrapper, record and replay, logs, demo | Yes, but for logging or the episode judge. See B5-B8 and D13 |
| `glfw_viewer.py`, `viewer_composite.py`, `viewer_layout.py`, `face.py` ("Visual only", `face.py:1`), `ghost_robot.py` | Viewers and display | Yes, display only: B9 |
| `pedestal.py`, `battery.py`, `pour_scene.py`, `beaker.py`, `cameras.py`, `base_contacts.py` | Scene and model building | X |
| `lidar.py` | Simulates a sensor | Listed under R above; treated as C10 |

### 1d. Not opened in detail (name and grep only)

`bridge_*.py`, `commands.py`, `grasp_rules.py`, `move_rules.py`, `approach_angle.py`, `release_relax.py`, `held_load_valid.py`, `rate_limit.py`, `logger.py`, `alert_sound.py`, `keyboard_source.py`, `nav_grid.py`, `nav_planner.py`, `nav_smooth.py`, `stance_sampling.py`, `edge_sampling.py`, `support.py`, `task_policy.py`, `sequential_policy.py`, `base_contacts.py`, `pour_scene.py`, `beaker.py`, `battery.py`, `pedestal.py`. Most are grep-clean. Where the grep found hits in these files, I list the hit in section 8 (U6).

---

## 2. Category D: unlabeled cheating (sorted by how much robot behaviour depends on it, most serious first)

"Acts?" says whether the robot's behaviour changes because of the read. "Label" is the code's own label, if any.

| ID | Where (file:line, function) | What is read | What it is used for | Component (RUNTIME) | Acts? | Realism gap | Real-robot source | Label |
|---|---|---|---|---|---|---|---|---|
| D1 | `mpvi_modules.py:678-721` `make_oracle_checker` (pick test `:700-711`, `world.object_pose` at `:704`; place test `:712` `check_success`). Default checker: `mpvi_pipeline.py:31, 47, 83-84` (`checker="oracle"`). Verdict decides: `orchestrator.py:348-359`; failure to `fail(kind="check")` at `:166-185` | Beaker pose and height (sim truth via world), beaker-to-pad distance, beaker footprint, height and upright test on the plate, finger travel (A) | The completion check for each pick (held) and each place (on plate and open). A failed check goes to `fail()` → retry, operator or stop | MPVI pipeline / orchestrator | **Yes**: pass/fail decides retry | Exact pose, no perception error, no identity error, no timing | None in code. Intended: VLM checker (`mpvi_vlm.py`) decides; oracle to be log-only (design text in `mpvi_vlm.py:10`). Suggestion: VLM plus perceived pose | Oracle docstring: "reads the simulator's true state (the VLM checker replaces it…)" (`mpvi_modules.py:679`). Not a stand-in label; the default still uses it |
| D2 | `orchestrator.py:104-131` `no_retry_reason` | `world.refresh` (`:121`), `world.get(obj)` (`:122`), `held_by` from sim contacts (`:124`), entry axis from sim body orientation → "knocked over" (`:126-131`) | Decides whether a failed step is retried. "Already in hand" and "not in hand" checks, and knocked-over blocks retry | Orchestrator | **Yes**: blocks or allows retry | Contacts and exact tilt | Finger position and effort for hold (`holding.py`); tilt from perception (none yet) | None (`orchestrator.py:105` docstring: "never the oracle", but reads truth) |
| D3 | `mpvi_modules.py:408-415` `beaker_on_place_surface`; `:417-462` `recover`: `world.object_pose` (`:434-437`), `world.held_by(side)` (`:455`), decision `on_surface` (`:456-462`) | Beaker bottom height (sim truth via world), plate top (from scene geom), sim contacts | Recovery: if beaker is on the plate, open gripper first; back-out point from true beaker position | Recovery of the scripted manipulation module (RUNTIME path) | **Yes**: decides whether the gripper opens | Exact pose and contacts | Measured hand height and finger effort; perceived beaker height (none yet) | Comment: "on the real arm the same test uses the perceived beaker height" (`:409-411`). The labelled future is not built |
| D4 | `world_model.py:285-303` `SimGroundTruthSource.held_by` (sim `data.contact` between finger collision geoms and beaker geoms); `world_model.py:182-191` `WorldModel.held_by`; `:321` beaker "held_by" property | Sim contacts: which hand's both finger geoms touch the beaker | Holding state for orchestrator (D2), recovery (D3), grounding (D5), mock start (D12), world entry | World model → orchestrator, recovery, grounding | **Yes** (through D2, D3, D5, D12) | Contacts are not measurable on hardware; exact | Finger position and motor effort (`holding.py` rule, A14). Suggestion: use the holding verdict, not contacts | None. The world-model label covers object pose, not contacts (`world_model.py:258-262`) |
| D5 | `grounding.py:195-206` (`world.held_by(side)` at `:197`, `:204`) | Sim contacts | Pick refused if object already held; place refused if the object is not in the hand. Plan stops (grounding failure: not retried) | Grounding | **Yes**: stops the plan | As D4 | As D4 | None |
| D6 | `control_loop.py:1111` obs `base_pose=(qpos[0], qpos[1], base_yaw(data))`; `control_loop.py:1289` twist rotated by `base_yaw(data)`; `base_control.py:34-44` yaw from `data.qpos[3:7]`; consumers: `staging_source.py:186, 302, 350, 641, 667-680, 909`; `nav_follower.py:99` | The robot's true base pose and heading from the free joint | Base drive, staging approach (pose error, arrival check, re-approach), route following, arm-pad frame (A8 inherits it) | Navigation / base driving / staging | **Yes**: drives motion and arrival decisions | Exact pose. No wheel odometry, no slip, no latency, no drift. The base is a free body with velocities written straight into it (`base_control.py`) | None built. Localization is not wired (see section 7 item 4). Suggestion: wheel odometry plus localization | "ground-truth base pose" (`staging_source.py:36`) is a description, not a stand-in label; no replacement plan in code |
| D7 | `safety_filter_plugin.py:252-256` `inputs_fn`: `base_xyz=data.qpos[0:3]`, `base_quat=data.qpos[3:7]` (make_sim_plugin) | True base pose | Places every robot shape in the world for every filter check | Safety filter | **Yes**: filter decisions (HOLD, braking) | Exact pose, no odometry error | Localization or odometry (none wired) | None |
| D8 | `stance_checks.py:184-187` (`self.d.qpos[:] = data.qpos`, `self.q_scene`), `:213-217` (base placed at stance; beaker from `q_scene`); `full_check.py:319-324` `sync` (copies the live sim qpos, including the beaker free joint); `full_check.py:614-619` `_snapshot` (`mj_copyData`); `mpvi_modules.py:229-241` (home and commanded pad copies of `data.qpos`), `:245-249` `forward` (`data.xmat[base]`); `staging_source.py:771` (`sc.qpos[:] = data.qpos`); `trajectory_dryrun.py:49` (`d2.qpos[:] = d.qpos`) | Whole live state: true base pose and true beaker pose | Starting state of every stance check, full check, staging clearance, trial run and pad pose | Stance sampler (full check, stance checks), trial run, staging, MPVI pad pose | **Yes**: the answer of a check decides the stance | Exact (see D9, D6) | Localization and perceived beaker pose (none wired) | None. Full check docstring says the sim is "only read" (`full_check.py:15`), but the answer depends on its exact object pose |
| D9 | Occlusion: `stance_checks.py:58-152` `OcclusionMeter` (segmentation render `:109`; body-id pixel counts `:113-126`), `occlusion()` `:300-313`, `requirements()` `:315`; Clearance: `home_clearance()` `:229-254` (`world_geoms` at `:200` include the beaker's geoms from the model); `beaker_on_hotplate_clearance()` `:255-281` (beaker placed from plate `geom_xpos` `:267-273`); bench silhouettes `bench_stance.py:74-86, 149-193`; `full_check.py` step 3 | Exact sim segmentation of beaker and hotplate; exact geoms of arms, beaker, hotplate, bench; sim renders of robot silhouette | Stance requirements: home clearance, placed-beaker clearance, view margin, occlusion (≤20 % of hotplate, 0 % of beaker). Used by stance selection and full check | Stance sampler (full check, stance requirements, bench stance region) | **Yes**: a stance is accepted or rejected | Exact shapes and poses, no uncertainty inflation, no camera noise, no lighting. Self-occlusion is exact (robot rendered from its own joints) | Predicted occlusion from the perceived world model with inflated uncertainty (design, not built); self-occlusion from joint angles and URDF (no render needed). Arrival check on the real image: none | None |
| D10 | `trajectory_dryrun.py:214` `bx, by = beaker_xy` (from config, `task_config.py:53`, M078); `:249` `hp = d.site("hotplate_top").xpos` (sim) | Config beaker position (planned, not measured); live hotplate site position | Trial run of a stance: pick and place sequence assumed at the exact configured beaker spot; place target from sim hotplate | Trial run (stance verification) | **Yes**: the trial run accepts or rejects the stance | Exact known placement. The sim resets the beaker to that xy exactly (`task_beaker_hotplate.py:136-141`). A real beaker is not there exactly | Perceived beaker pose and hotplate from map (none wired) | None |
| D11 | `staging_source.py:476-480` `clearance_at`; `:486-505` `world_geoms` from model (incl. bench, furniture; free bodies excluded); `:512-528` `clearances` (`d_.geom_xpos`); `:760-786` `path_clearance`; `nav_follower.py:159-160` speed scaled near obstacles | Live sim geoms of fixtures, and the base pose via the copied qpos (D6, D8) | Slows the base near obstacles; checks arm clearance along the staging path | Staging / navigation | **Yes**: speed and path checks | Exact fixture geometry; base pose exact | Map (surveyed), perceived obstacles (none wired) | None |
| D12 | `mock_policy.py:297-303`: `other_joint_qpos = data.qpos.copy()` (`:298`), passed as cheat (`:303`); `mock_policy.py:260` and `:90-100` (`holding=world.held_by(...)` sets the initial gripper target) | True base pose (inside the non-arm qpos); sim contacts | Mock VLA kinematics and initial grip command | Policy / VLA observation (mock) | **Yes** for the mock's commands | Exact base pose; contact-based holding not measurable | Base odometry; finger effort and position | Docstring label: "cheats (labelled, standing in for vision; the mock uses ONLY these)" (`mock_policy.py:14`). Labelled as a cheat, but for base pose and contacts it is not a perception stand-in, and no replacement is given |
| D13 | `episode_runner.py:225-245`: `task["check_success"]` each tick after handoff (`:230-233`), `success_time`, `loop["stop"]("success")` after linger | True beaker-on-plate check | Ends the run (outcome SUCCESS, stops the loop after `success_linger_s`) | Episode runner (sim harness; its stop acts on the loop) | Ends the run (no retry). Low severity | As D1 | Operator stop | None |

**Notes on D**
- Severity order: D1, D2, D3, D4 and D5 change whether a step is retried or the plan stops. D6, D7, D8 and D9 change motion and stance acceptance. D10 changes stance acceptance. D11 changes speed. D12 changes the mock VLA's commands. D13 ends the run.
- D4 appears in D2, D3, D5 and D12. The held-by read is one function used by four consumers; it is counted once.

---

## 3. Category C: labeled perception stand-ins

| ID | Where | What is read | Label (quoted) | Noisy version it needs |
|---|---|---|---|---|
| C1 | `world_model.py:258-331` `SimGroundTruthSource.__call__` (beaker pose and up axis `:316-321` from sites and xmat; hotplate top `:316, 325`; bench outline `:327-329` from `geom_xpos`) | True object poses and fixture outline | `world_model.py:258-262`: "Replaced by perception later (design plan 13): same entries, found = 'detector'." | Position and orientation noise, detection misses, identity confusion, latency, found/lost status |
| C2 | `mpvi_modules.py:70-88` `make_sim_world_model`; `safety_filter_plugin.py:228` | Builds C1 | `mpvi_modules.py:3`: "filled from the simulator's ground truth (perception later)"; `safety_filter_plugin.py:228`: "the stand-in the pick and place uses (ground truth objects)" | As C1 |
| C3 | `mpvi_modules.py:270-305` `plan_pick` (`:272`, height `:276`), `plan_place` (`:292-295`); `:608` `z_at_close` (write only, B3); recovery back-out `:434-437` | Beaker and hotplate poses via C1; the scripted waypoints are built from them | Covered by C1's label. The routine itself is described as "the scripted manipulation for the VLA" (`mpvi_pipeline.py:10`) | As C1, plus the grasp height and approach from perception |
| C4 | `stance_select.py:94-96` (world with C1), `:443-444`; `_sampler_objects` `:362-400` (world entries, usable edges); `reach_model.py:177-201` (object xy from caller) | Object positions for the stance sampler | Via C1 | As C1 |
| C5 | `safety_filter/world.py:102-123` `WorldModelAdapter`; `safety_filter_plugin.py:228, 253` (`world_model.refresh(data.time)` every tick) | Live object list each filter call | `world.py:102-103`: "TEMPORARY (M290): objects from a world model that holds ground truth from the simulator." | As C1 |
| C6 | `safety_filter/object_detector.py:67-87` `SimObjectDetector`; `safety_filter/config.py:61-64` | Nearest ground-truth object to the pads | `config.py:62-64`: "the ground-truth stand-in until perception exists"; `object_detector.py:5`: "The sim class is never named outside this module" | Pad-space detector from sensed finger state and the perceived object |
| C7 | `mock_policy.py:302-303` `poses` from `world.object_pose` | True object poses in the mock VLA's observation | `mock_policy.py:14`: "labelled, standing in for vision" | Perceived object poses with noise and misses |
| C8 | `nav_footprint.py:55-59` `obstacles_from_model`; `world_model.py:325-329` (hotplate, bench entries, `found = "map"`) | Fixture geoms from the sim model | `nav_footprint.py:58-59`: "The ground-truth stand-in for the map (found = 'map') until the world model's own obstacle entries are fed by a sensor." | Surveyed map, then sensor-fed obstacles |
| C9 | `full_check.py:58-60` `add_object_slots`; `full_check.py:319-324` (object slots filled from unknown-object outlines) | Unknown objects on the table (outline and height from the caller) | `full_check.py:60`: "stand-ins for unknown objects, parked below the floor and invisible until used" | Perceived outlines with inflated uncertainty. The slots themselves are fine |
| C10 | `lidar.py:155-187` (`scan`, `mj_multiRay` at `:174`); `robot_specs.py:212-222` | Simulated lidar returns from the sim geoms | `robot_specs.py:213-214`: "Every value below is a PLACEHOLDER (PROVISIONAL, row M328) until then. The beams are cast in Python by src/lidar.py" (range, rate and noise are all placeholders) | Real lidar driver: its own noise and range model. **Not wired into any runtime code** (see section 7 item 4) |

---

## 4. Category A: OK on hardware (realism gap filled in)

| ID | Where | What is read | Use | Realism gap (sim version vs real) | Real-robot source |
|---|---|---|---|---|---|
| A1 | `control_loop.py:187-215` `observation` (`joint_angles`), `:750` (command error), `:1157` (finger), `:1160` (valid qpos); `mpvi_modules.py:584-600` (close and open travel); `open_catch.py:107`; `mock_policy.py:50-59` (`adapter_state`, 16-value state) | Arm and finger joint positions (`qpos`) | Observation, tracking error, stall detection, mock state | Exact. No encoder quantisation, no read lag, no backlash, no sensor noise | Joint encoders |
| A2 | `control_loop.py:208` (obs `joint_velocities`), `:798` (settle), `mpvi_modules.py:475` (`settled`), `:180-190` `settle_check`; `open_catch.py:107` | Joint velocities (`qvel`) | Settle, stall, still detection | Exact velocity; a real velocity comes from differentiated encoders (noisy, quantised) | Encoder differentiation, or motor velocity |
| A3 | `control_loop.py:201-212` (obs `joint_torques` = `data.actuator_force`); `:1157` (`hold_det.update(actuator_force, qpos)`); `:1302` (arm torque log); `weight_estimate.py:117-131` `live_held_weight` (`applied = data.actuator_force[...]`, line `:130`); `episode_runner.py:224` (log) | Applied actuator force (N·m or N), the PD output in the sim | Holding squeeze test, held-mass weighing, logs | The sim value is the PD output exactly. A real motor effort is a current-based estimate with friction, gear loss and noise. Held-mass weighing (A6) inherits this | Motor current or torque estimate |
| A4 | `mpvi_modules.py:332` (`data.ctrl`); `sag_layer.py:149` (`data.ctrl` minus offset); `control_loop.py:580-604` `applied()` | Own commanded targets | Commands, sag reference | None on hardware (own commands). The sim applies them exactly; the sag layer models the gap | Own commands |
| A5 | `gravity_ff.py:60-68` (arm and hand body masses from `model.body_mass`, COM via `mj_jacBodyCom`); `:106-134` `torques` (pose from `data.qpos`, `:16`) | Arm link masses and COM from the model (URDF), pose | Gravity feedforward | The sim uses **the same masses the model has**. No mass or COM error, no friction, no cable load, no motor inertia. The held object's mass is a measured ramp (`held_mass_ramp`), not sim truth (`gravity_ff.py:14-15`) | URDF masses (identified), plus weighing |
| A6 | `weight_estimate.py:117-131`; `control_loop.py:1165` (`live_held_weight` into `lift_weigh`); `mpvi_modules.py:351-407` `landing_update` (hand height from `pad_point` FK, live load) | Live load from effort, hand height from FK | Held-mass weighing, landing cue (place DOWN) | As A3 and A5. The plate height used in the cue comes from the scene model (U1) | Effort estimate, FK, map height |
| A7 | `sag_layer.py:59-75` `motor_lag_times` (`actuator_gainprm` `:69`, `actuator_biasprm` `:70`, `dof_damping` `:71`); `:89-92` pad pose FK (`data.xpos`, `data.xmat`); `sag_nudge.py:44` (`data.qpos`) | Model gains, damping, pad FK | Sag correction, motor lag | Gains are PLACEHOLDERS (`robot_specs.py:172`). Damping is the sim's value, not measured. No real motor response | Identified gains and lag |
| A8 | `gripper_geometry.py:24-74` (own finger and hand geoms, tcp frame); `control_loop.py:671-673` `pad_point` (tcp FK) | Robot's own link geometry and pose | Pad point for landing and sag | URDF geometry exact; the world frame of `pad_point` depends on the sim base pose (D6) | URDF and FK |
| A9 | `arm_kinematics.py`, `mink_arm.py` (solvers on model); `reach_map.py` (grep-clean); `reach_model.py` (object xy from caller); `stance_passes.py:92-93` (set qpos, `mj_forward`) | Own kinematics | IK, reach maps | Exact FK and IK. No joint-offset calibration error | URDF and calibration |
| A10 | `arm_collision.py` (own geoms, `:67-78` also bench geoms, U1); `elbow_guard.py:61-63` (scratch qpos copies); `geo_kin_self_collision_filter.py`; `safety_filter/robot_model.py:36-38` (robot-only model from the robot file), `shapes.py`, `arm_fk.py`, `arm_conversion.py` | Robot's own geoms and FK | Self-collision and robot-to-fixture checks | Collision shapes are approximations of the real links (hulls, boxes). No sensor error. Not a sim read of objects | URDF geometry |
| A11 | `base_control.py` (`apply_base_velocity` writes free-joint `qvel`); `control_loop.py:1289` (twist rotated by base yaw, D6 for yaw) | Commanded base twist | Base drive | The sim base is a free body: no wheels, no traction, no slip, no motor lag. The real drive is wheel-based. The command itself is fine | Wheel controller and odometry |
| A12 | `mpvi_vlm.py:68-72` (`obs["render"]`, else policy frame); `control_loop.py:1003-1024` `render`; `cameras.py` (camera bodies) | RGB render of a fixed camera | VLM completion image | Exact render: no sensor noise, lighting, lens or motion blur, and the scene includes exact object appearance. The image format is the same kind a real camera gives | Real camera frames |
| A13 | `control_loop.py:1112` (`pedestal_height=qpos[ped]`), `:1376` (log) | Pedestal joint position | Pedestal state for stance and logs | The pedestal is a PLACEHOLDER actuator (`pedestal.py`; `robot_specs.py:48-63`). Joint reading is fine; the hardware is not confirmed | Pedestal encoder |
| A14 | `holding.py:6-7` (rule: squeeze and finger position; "PROVISIONAL and sim-only" in `holding.py:6-7` and `task_config.py:707-709`); `open_catch.py:27-107` `stall_done`; `mpvi_modules.py:584-600` | Finger effort and position; finger velocity | Holding verdict, open catch, stall detection | The signals are the robot's own, but the thresholds are guesses (the label says PROVISIONAL and sim-only). No real effort noise | Finger effort and position |
| A15 | `mpvi_monitors.py:29-75` drop monitor (finger travel and commanded width, `:46-60`); decides when `drop_monitor_decides` (`task_config.py:481`) | Finger opening, commanded width | Drop detection (decides: fails step) | Thresholds guessed; no effort-based drop detection (`mpvi_monitors.py:9`: "An effort (current) drop is NOT modelled") | Finger position and effort |
| A16 | `mock_policy.py:303` `clock` = sim time | Sim clock | Mock VLA cheat input | The robot has its own clock; labelled as a cheat (`mock_policy.py:14`) but it is not truth. Exact | Robot clock |

---

## 5. Category B: privileged but fine (summary per file)

Each is a log, a display, or a judge whose result does not change robot behaviour, except where noted.

| ID | File:line | What | Note |
|---|---|---|---|
| B1 | `episode_runner.py:163, 208-211`; `robot_helpers.py:69-106` (`make_contact_monitor`) | Robot contacts per phase, logged | Log only. Contacts are not an input to the robot |
| B2 | `mpvi_monitors.py:60-62` | Oracle "held" verdict logged beside a drop (`oracle_held`) | Log only; the drop decision uses finger opening (A15) |
| B3 | `mpvi_modules.py:608` `z_at_close` | Beaker height at close, written to `S["ctx"]` | No reader found in `src/` |
| B4 | `mpvi_monitors.py:77-150` `make_carry_slice_monitor` | Carry-slice measurement from sim state | `mpvi_monitors.py:15`: "a log for the tests, never an input of the robot" |
| B5 | `stance_failure_log.py:62` (logs `qfrc_bias`, `qacc`, `actuator_force`, `cinert`, `M`, `qLD` etc.); `full_check.py:637-650` (object positions and full sim state into the run log); `stance_search_logging.py`, `search_timeline.py` | Logs of stance checks | Log only (the one `qfrc_*` mention in `src/` is in this log list) |
| B6 | `signal_trace.py:14, 53-54` | `sim_only_*` contact forces and beaker-bench contacts | Label: "the holding rule must not use them" (`signal_trace.py:14`). Grep confirms no runtime use |
| B7 | `elbow_clearance_log.py:33-58` | Arm and bench contacts logged | Log only |
| B8 | `run_record.py:52-55, 71-80` (saves full qpos, qvel, act, ctrl per tick); `replay.py` | Full sim state for replay | SIM-ONLY tooling. Not a robot input |
| B9 | `glfw_viewer.py`, `viewer_composite.py`, `viewer_layout.py`, `face.py` (`:1` "Visual only"), `ghost_robot.py`; `mock_policy.py:279-291` (`record`, query statistics) | Display and query counts | Display or log only |

---

## 6. Scripted routine (S): its reads

Same columns as above (only the reads that matter for the VLA handover).

| Read | Where | Category | Note |
|---|---|---|---|
| Object poses for pick and place plans (beaker, hotplate) | `mpvi_modules.py:270-305` (`plan_pick`, `plan_place`) via `world.object_pose` | C3 (via C1) | The waypoints the arm executes are computed from true object poses. The VLA must replace this with perceived poses |
| Recovery back-out from true beaker pose and sim contacts | `mpvi_modules.py:417-462` | D3 | Recovery decides what the gripper does |
| Forward direction from base orientation (`data.xmat[base]`) | `mpvi_modules.py:245-249` | D8 (base pose) | The routine's "forward" depends on the true base heading |
| Home and commanded pad poses from copied full qpos | `mpvi_modules.py:229-241` | D8 | Includes base pose. The pad world frame needs odometry |
| Arm joint and finger readings, settle and stall | `mpvi_modules.py:584-600`, `:180-190`, `:475` | A1, A2, A14 | Own sensors |
| Commanded targets (`data.ctrl`, `arm.q_cmd`) | `mpvi_modules.py:332` | A4 | Own commands |
| Plate height (`plate_top_z`) | `mpvi_modules.py:415`, `task_beaker_hotplate.py:81` | U1 | Map value from scene |
| Oracle completion checks | `mpvi_modules.py:678-721` (in the pipeline, not the routine) | D1 | Decides retry |
| Mock VLA observation | `mock_policy.py:297-303` | C7, D12, A16 | See section 7 item 8 |

---

## 7. Known-suspect verdicts (STEP 4)

**1. Object geometry used by stance choice (reach maps, quick search, full check, trial run).**
Category: **D** (mixed; C for labeled parts). Reach maps take object xy from their caller (`reach_model.py:177-201`); the caller gets it from the labeled world (C4, `stance_select.py:94-96`). Quick search (`stance_finder.py`, `home_clearance_map.py`) uses fixture geometry only (U1). Full check copies the live sim pose (`full_check.py:319-324`, D8) and checks occlusion and clearance with exact sim geometry (D9). Trial run uses the configured beaker xy (`trajectory_dryrun.py:214`, D10) and the live hotplate site (`:249`).

**2. Object geometry used by the occlusion check; self-occlusion; re-check on arrival.**
Category: **D** (D9). The check is `OcclusionMeter` (`stance_checks.py:58-152`): it renders the eagle camera with segmentation (`:109`), counts pixels of the beaker and hotplate bodies (`:113-126`) and compares against a render with the robot removed (`:91-107`). Object shapes and poses are exact (sim). **Self-occlusion is included**: the robot is in the render and the reference removes only the robot, so the robot's own arm counts (`stance_checks.py:14-18` module docstring: "the robot hides none of the beaker's pixels"). **No arrival check exists**: nothing re-checks visibility with a real camera image after the arm arrives. The only image-based check at run time is the VLM completion check (`mpvi_vlm.py`), which does not check occlusion.
*Gap to the intended real-robot design*: Parts that match: occlusion is computed before motion (predicted), and self-occlusion depends on the robot's own pose. Parts that do not match: no perceived world model; no inflation for position uncertainty (object shapes are exact); the self-occlusion is an image render, not a model computed from joint angles and URDF; no arrival verification.

**3. Safety filter world map.**
Category: **C** for objects, **C-map / U3** for fixtures, **D** for the base pose. Objects: `make_sim_world_model` (C2) is refreshed **every tick** (`safety_filter_plugin.py:253`, `world_model.refresh(data.time)`), so beaker and hotplate positions are live sim reads each tick (labelled TEMPORARY, `safety_filter/world.py:102-103`). Fixtures: loaded **once at start-up** from `data/safety_filter/lab_map.json` (`LabMapSource`, `safety_filter/world.py:61-80`, called in `make_sim_plugin`), which was built from the scene geoms by `tools/survey_lab_map.py:72-126` (U3). Object identity: `SimObjectDetector` (C6). Base pose: from `data.qpos` each tick (D7).

**4. Base position: is it read from qpos, and is localization wired?**
Category: **D** (D6, D7, D8). Yes, the runtime reads the base pose from qpos in these places: `control_loop.py:1111` (obs `base_pose` for all sources), `control_loop.py:1289` (base yaw for twist), `base_control.py:34-44` (yaw from quaternion), `safety_filter_plugin.py:254` (filter), `mpvi_modules.py:245-249` (forward from `xmat`), staging and route following via `base_pose` (`staging_source.py`, `nav_follower.py:99`). No odometry source exists in `src/` (grep for "odometr" finds nothing; the "slip" matches are the MuJoCo gripper no-slip solver setting, `simulator.py:117`).
**Localization module: standalone.** `src/localization_map.py` and `src/lidar.py` are imported only by each other and by `experiments/` (lidar_test, localization_map_test, localization_map_picture, lidar_slice_picture). Nothing in `control_loop.py`, `episode_runner.py`, `nav_*.py`, `stance_*.py`, `trajectory_dryrun.py` or `staging_source.py` imports them. There is **no particle filter** and **no synthetic odometry with injected error** in `src/`; those terms appear only in comments and config (`robot_specs.py:225-230`, `task_config.py`).

**5. Gravity model and effort readings for held-mass weighing and the place landing cue.**
Category: **A** with realism gap (A3, A5, A6). Quantities read:
- Effort: `data.actuator_force` (`weight_estimate.py:130`, arm joint actuators). Not `qfrc_actuator`, not `qfrc_bias`, not `sensordata`. Runtime code does not read `qfrc_*` or `sensordata` at all (grep: the only `qfrc` mention in `src/` is the stance log list, `stance_failure_log.py:62`).
- Gravity model: `model.body_mass` and COM of arm links and hands (`gravity_ff.py:60-68`), and `model.opt.gravity` via the model. The gravity model **uses the simulator's own masses** (the same arm description numbers), so the model error is zero in sim. The held object's mass is measured by the ramp (`held_mass_ramp.py`, `gravity_ff.py:14-15`), not the beaker's sim mass.
- Landing cue: `live_held_weight` (`control_loop.py:1165`) and hand height from FK (`mpvi_modules.py:351-407`). The plate height is from the scene model (`plate_top_z`, U1).
- `weight_estimate.py:122` states: "Nothing here reads an object's mass or a simulation contact force." That holds (verified in code).

**6. Grip sensing: any sim contacts used to decide grasp, slip or stop?**
Category: **D**. Yes. `SimGroundTruthSource.held_by` (`world_model.py:285-303`) reads sim contacts between finger geoms and the beaker. It decides: whether a pick is refused because the object is already held or a place because the object is not in the hand (`grounding.py:197, 204`, D5); whether the orchestrator allows a retry (`orchestrator.py:124`, D2); whether recovery opens the gripper first (`mpvi_modules.py:455`, D3); the mock's initial grip command (`mock_policy.py:260`, D12). **Grip detection using finger position and effort** exists separately (`holding.py`, `open_catch.py`, drop monitor: A14, A15), and the drop monitor explicitly avoids effort (`mpvi_monitors.py:9`). The contact-based path is the one the decisions use.

**7. Success checks: which ones, and does the robot act on them?**
- (a) `check_success` (`task_beaker_hotplate.py:269`), used as the oracle's place test (`mpvi_modules.py:712`): **acts** (D1, pass or fail decides retry).
- (b) Oracle pick test (`mpvi_modules.py:700-711`, uses sim beaker pose and finger travel): **acts** (D1).
- (c) `check_success` in the episode runner (`episode_runner.py:225-245`): ends the run (D13). Low severity.
- (d) Drop monitor oracle verdict (`mpvi_monitors.py:60-62`): log only (B2). Its decision is finger-based (A15).
- (e) Carry-slice monitor (`mpvi_monitors.py:77-150`): log only (B4).
- (f) `knocked over` (tilt from sim body orientation, `orchestrator.py:126-131`): **acts** (blocks retry, D2).
- (g) `beaker_on_place_surface` (`mpvi_modules.py:408-415`): **acts** (recovery opens gripper first, D3).
- (h) Stance requirements (home clearance, placed-beaker clearance, view margin, occlusion; `stance_checks.py:315`): **acts** (accept or reject stance, D8, D9).
- (i) VLM checker (`mpvi_vlm.py`): acts only when `checker="vlm"`; the default is the oracle (`mpvi_pipeline.py:31`).
- (j) Orchestrator's documented behaviour (`orchestrator.py:15-17`): "a failed check stops the plan". The code path for a failed check is `fail(kind="check")` (`orchestrator.py:355-359`, then `:166-185`), which **retries** while `retry_max` allows, then asks the operator or stops. **The docstring and the code disagree** on the default path. Recorded in section 8 (U6).

**8. Policy and VLA observations and demo records.**
The mock VLA's observation (`mock_policy.py:138-143` takes `state`, `prompt`, `cheats`; built in `make_mock_source.step` at `:293-306`):

| Field | Source | Category |
|---|---|---|
| `state` (16): left 7 joints, left gripper, right 7 joints, right gripper | `adapter_state` (`mock_policy.py:50-59`) from `qpos` and finger travel | A1 |
| `prompt` | Plan text | (no sim read) |
| `cheats.clock` | Sim time (`:303`) | A16 (labeled cheat, but the robot has a clock) |
| `cheats.plan_memory` | The mock's own plan, built from the scripted plan (C3) | C (derived from labeled object poses) |
| `cheats.object_poses` | `world.object_pose` for the object (`:302`) | C7 (labeled "standing in for vision") |
| `cheats.other_joint_qpos` | `data.qpos` copy: includes **base pose** (`:298`) | D12 (base part is D; pedestal and non-arm joints are A13) |
| Initial grip command (not in obs) | `world.held_by` (`:260`, `:90-100`) | D12 (contacts) |
| Output `actions` | Mock chunk | (command) |

**Demo records.** No VLA demo-record writer exists in `src/` (grep: no writer; `cat_demo.py` is a filter demo video). The recorders that exist store full sim state (`run_record.py`, B8) or query counts (`mock_policy.py:279-291`, B9). When the VLA's demo format is built, it must not carry `object_poses`, `other_joint_qpos` (base part), `plan_memory` derived from truth, or `held_by` contact flags.

**9. MPVI pipeline: what goes to Gemini, and how are pixel points turned into 3D?**
- **Planner (Gemini):** text only. `make_llm_planner` sends `PLANNER_PROMPT` with `task_description=instruction` (`mpvi_planner.py:29-30`). No image, no object names beyond the instruction text, no object positions.
- **VLM checker (Gemini, only if `checker="vlm"`):** one rendered camera frame from the sim (`mpvi_vlm.py:68-72`, `obs["render"]`) plus `description` and `completion_criteria` text (`mpvi_vlm.py:93`). The oracle verdict is not sent. The frame is a sim render (A12), so it contains true appearance but no object identities or positions.
- **Pixel points to 3D:** **none exists.** Gemini is never asked for pixel points. There is no known-surface back-projection with the eagle camera and no sim depth or geometry for this. Object 3D positions come from C1 (sim world model).
- **Grounding:** phrases matched to world entries (`grounding.py:53-70`), which are labeled sim entries (C1).

**10. Anything else.**
- **Orchestrator docstring vs code** on a failed check (see 7j, U6).
- **Config values standing in for measurements:** beaker xy (`task_config.py:53`, M078) is used by the trial run and by the sim reset (D10). Beaker content (`liquid_mass`), height and outer diameter come from `BEAKER_CFG` into the world model (`world_model.py:321`; U5). The base stopping error is a labelled stand-in parameter (`task_config.py:222`: "Stand-in for the base's stopping error (the real value is a hardware question, design plan §11)"). A labelled stand-in, but not a read.
- **PLACEHOLDER hardware values** (labelled and not a cheat): pedestal, battery mount, eagle camera mount and body, lidar specs, arm gains (`robot_specs.py:48-63, 96-115, 172, 187-222`), and tuning values in `safety_filter/config.py` ("PLACEHOLDER — tuned by test"). These are stand-ins for hardware numbers, not perception.
- **Safety filter package** claim (`safety_filter_plugin.py:4`: "The filter itself never reads world data from the simulator") holds for the package: it imports MuJoCo only for its own robot-only model. The glue in `safety_filter_plugin.py` does read the sim (D7, C2, C5).
- **Visual-only face and ghost:** not a robot input (B9).
- **Localization-map build from the scene file** (`localization_map.py:1-20`) is not a runtime sim read; it is a build-time map (U4).

---

## 8. Could not classify

| ID | Where | Why it is unclear | What I would need to know |
|---|---|---|---|
| U1 | Fixture and bench geometry read from the sim model: `stance_finder.py:128-130` (bench slab), `stance_select.py:100-101, 450-454, 552-553` (bench `geom_xpos`/`geom_size`), `home_clearance_map.py:47-68`, `furniture_map.py:142-189` (`from_model`), `usable_edges.py:44-50`, `world_collision.py:114-141` (`bench_boxes`), `staging_source.py:486-505`, `task_points.py:44-46` (plate top), `task_beaker_hotplate.py:67, 81` (`bench_top_z` from model, `plate_top_z` from data), `mpvi_modules.py:408-415` (landing plate height) | Exact sim geometry of fixed furniture and the hotplate; no label says "map" or "stand-in" in most of these | Is a surveyed lab map a permitted prior (not a cheat), or must each fixture read be labelled as a map stand-in? If permitted, what survey accuracy applies? |
| U2 | `stance_select.py:92` and `:524`: `FurnitureMap.from_model(model, MjData(model))` uses the default (scene-file) pose, not live | Loose furniture (stool, cart, bin) is at its scene-file pose, not settled. Real positions differ | Whether loose furniture is in scope for the map, and how it is surveyed |
| U3 | `tools/survey_lab_map.py:72-126` builds `data/safety_filter/lab_map.json` from sim geoms; loaded by `safety_filter/world.py:61-80` (`LabMapSource`) once at start-up | Same question as U1; the file is a sim-derived map with a fingerprint check | Whether the lab map is a surveyed map (then label it) or a sim export |
| U4 | `localization_map.py:1-20, 338-420` (built from the scene file) | Build from scene geoms; not wired into runtime (section 7 item 4) | Same as U1, plus when the localization module is to be wired |
| U5 | `world_model.py:321` (beaker `contents`, `height`, `shape` from `BEAKER_CFG` and `BEAKER_SHAPE`) | Known object model from config; the robot would need the beaker's real content (liquid or empty), height and size | Whether the beaker model is a known object model (allowed) or a perceived property |
| U6 | `orchestrator.py:111-112` (`error_kind` `"clearance"` or `"contact"` aborts are not retried); and `orchestrator.py:15-17` vs `:355-359` (failed check: docstring says "stops the plan", code retries) | The producers of `error_kind` "clearance" or "contact" were not traced. The check-failure path disagrees with its own docstring | Whether clearance and contact aborts use sim contacts (not traced); which behaviour is intended for a failed check (retry or stop) |
| U7 | Files not opened in detail (section 1d) | Grep found no sim hit in most; `pour_scene.py`, `beaker.py`, `battery.py`, `pedestal.py`, `cameras.py` and `simulator.py` are scene or model building (X) | Nothing for the classification; listed for completeness |

---

## 9. Counts

Counts are of entries (grouped reads), not raw grep lines. 55 entries in total.

| Category | Entries | Note |
|---|---|---|
| A (OK on hardware) | 16 | A1 to A16 |
| B (privileged but fine) | 9 | B1 to B9 (logs, display, judge with no robot effect) |
| C (labeled perception stand-in) | 10 | C1 to C10 |
| D (unlabeled cheating) | 13 | D1 to D13 (D13 is low severity: ends the run) |
| Could not classify | 7 | U1 to U7 |

**Per RUNTIME component** (entry IDs; a read used by two components is listed under its primary one):

| Component | D | C | A | B | U |
|---|---|---|---|---|---|
| Shared control loop (obs, command, sag, holding, weighing) | D6 (obs base pose) | — | A1, A2, A3, A4, A13 | B1 | U7 |
| Orchestrator and MPVI pipeline (retry, checks) | D1, D2 | C2 | A15 | B2 | U6 |
| Recovery (in the manipulation module) | D3 | C3 | A1, A2, A14 | B3 | — |
| World model (consumers: grounding, orchestrator, recovery) | D4, D5 | C1, C8 | — | — | U5 |
| Grounding | D5 | — | — | — | — |
| Navigation, base driving, staging | D6, D11 | C8 | A11 | — | U1 (staging geoms) |
| Safety filter | D7 | C5, C6 | A10 (robot-only FK) | B6 | U3 |
| Stance sampler: reach maps, quick search, full check, path-in | D8, D9 | C4, C9 | A9 | B5 | U1, U2 |
| Trial run | D8, D10 | — | — | — | — |
| Occlusion | D9 | — | A12 | — | — |
| Held-mass weighing and landing cue | — | — | A3, A5, A6 | — | U1 |
| Gripper stop checks, stall, holding, drop | — | — | A14, A15 | — | — |
| Sag layer, gravity feedforward, gripper geometry | — | — | A5, A7, A8 | — | — |
| Policy / VLA observation (mock) | D12, D13 (episode) | C7, C3 (plan_memory) | A1, A16 | B9 | — |
| Localization (not wired) | — | C10 | — | — | U4 |
| Episode runner (sim harness) | D13 | — | A3 (log) | B1, B4 | — |
| Logs, display, record (SIM-ONLY) | — | — | — | B5, B7, B8, B9 | — |

Totals per RUNTIME component, counting each entry once under its primary component: the table above is the authoritative breakdown.

---

## 10. Observation and demo fields (for the VLA handover)

See section 7 item 8. Summary of what the observation carries today:
- Robot-own (A): arm joints, finger travel, commands, clock.
- Labeled stand-in (C): object poses for vision, plan memory derived from them.
- Unlabeled cheat (D): true base pose inside the non-arm joints, contact-based holding flag.

---

## 11. What the audit did not finish

- Not opened in detail: the files in section 1d (most are grep-clean).
- No full classification of all 656 grep lines; the classification follows the call paths from the sim-state holders listed above.
- The orchestrator's `error_kind` producers (U6) and `task_policy.py`/`support.py` were not traced.
- No test or simulation was run, so no behaviour was observed; all statements come from reading the code.
- The project's crash rule asks for reports to be committed; this one is not committed, as the brief asks.
