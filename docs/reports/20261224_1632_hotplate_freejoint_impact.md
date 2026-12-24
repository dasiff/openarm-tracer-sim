# Hotplate as a free-jointed object: what depends on it being fixed (read-only)

Written for: David, to confirm before the model change is built. Read-only task (Part 3 of the Dec 24 second brief): no code, model, test or baseline was changed; this report is the only new file.

## Plain-language summary

Today the hotplate is a "static body": it has no joint, so the simulator treats it as part of the world, like the bench. Its place is not a simulated state; the code writes it into the model's constant table of body positions (`body_pos`) when the scene loads (`src/episode_start.py:47-48`), and many places read that table, the body's geoms or the `hotplate_top` site directly. Making it a free-jointed body, like the beaker (`models/objects/beaker.xml:23`, joint `task_beaker_free`), changes five things at once:

1. **Where the place is stored.** A free body's place lives in the simulator's state (`qpos`, seven numbers) and the model's `body_pos` is no longer used for it. Every place that moves or places the hotplate by `body_pos` (section A1) would have to write `qpos` instead, the way `apply_task_poses` already does for the beaker.
2. **Every state vector gets 7 numbers longer, and the beaker's address shifts.** The scene file includes the hotplate before the beaker (`models/scenes/chemistry_lab_beaker_hotplate.xml:358-359`), so the beaker's `qpos` address moves by 7. Code that looks the joint up by name is safe; code that uses fixed offsets, or "the first free joint", or `nq`, needs a check (section A3). Stored recordings (`run_record`, `replay`) record `nq` and a model hash, so old recordings and the byte-identical baselines cannot be compared after the change.
3. **The hotplate can now move and fall.** It would settle on the bench, an arm or the base could push it, and a placed beaker's weight acts on it. Mass and inertia would come from the geoms' default density (`hotplate.xml` gives none), friction is 1.0 on both geoms. How heavy it should be, and whether it should be held in place by friction only, is a design choice (decision 2).
4. **Several modules treat it as furniture that never moves** and cache or precompute with that assumption: the home-clearance and navigation maps (they exclude it by body name and treat the rest as static), the stance and reach maps, the stance-search cache key (`src/task_beaker_hotplate.py:137`), the safety filter's fixture entry, the world model's `fixture` kind and the perception stand-in's `fixed_kinds` (M922, now withdrawn by M1024).
5. **It makes M1024 simpler.** The camera stand-in marks every free-jointed body's pixels as occupied (`src/perception/camera_frames.py:63-68`), so a free-jointed hotplate would automatically be "occupied" and stop reading as a clear spot. The `spots = None` rule would not be needed.

Nothing was run for this report (code reading and grep only). Whether the manual bench and other baselines stay byte-identical after the change cannot be known without building it; extra contacts and one more body usually change the last decimals, so I would expect the references to need regenerating (the Dec 10 and Dec 24 manual references, `data/cc_baseline`, the Dec 15 pick-end run).

## A. Source, model and scene places (simulation)

### A1. Writes the hotplate's place or reads its fixed body, geoms or site (would change)
| File:line | What it does |
|---|---|
| `models/objects/hotplate.xml:14-19` | the body `task_hotplate`, no joint; geoms `task_hotplate_base` (box 0.09 x 0.09 x 0.03) and `task_hotplate_top_plate`; site `hotplate_top` at z 0.068; no density, no mass |
| `models/objects/hotplate.xml:3, 9-10` | comments say "fixed to the bench (no joint)" and the position is set at load (they would need updating) |
| `models/scenes/chemistry_lab_beaker_hotplate.xml:358-359`; `chemistry_lab_beaker_hotplate_cat.xml:6` | the include order: hotplate before beaker (decides the `qpos` order) |
| `src/episode_start.py:19, 40-48` | `apply_task_poses` writes `model.body_pos[hotplate] = [x, y, bench top]`; for a free body this must become a `qpos` write plus zero velocity (as the beaker's, lines 49-52) |
| `src/task_beaker_hotplate.py:73-88` | `plate_top_z(model, data)` (deprecated) reads the geom `task_hotplate_top_plate` position and size |
| `src/task_beaker_hotplate.py:137` | the cache key of the stance search includes `tuple(task_cfg["hotplate_xy"])`: a moved hotplate is not part of any key |
| `src/task_beaker_hotplate.py:247-249` | the world-model fixture box is built from `data.body(HOTPLATE_BODY).xpos` and the `task_hotplate_base` geom (reads the live pose: still right for a free body) |
| `src/task_beaker_hotplate.py:294-295` | the hotplate box comes from `catalog_geometry` of the world entry |
| `src/world_model.py:405, 493-497` | `SimGroundTruthSource` reads `data.site("hotplate_top").xpos` and the body's z axis each refresh and writes the entry as kind `fixture` (a live read, so a free body would follow the simulator; the kind `fixture` and the constant `HOTPLATE_SHAPE` (47) would not) |
| `src/world_model.py:583-605` | the config source builds the hotplate entry from `hotplate_xy` and `plate_top` (a constant) |
| `src/world_model.py:277-279` | `plate_top_z()` reads the entry's z |
| `src/full_check.py:393-409, 451, 743` | the full check reads the hotplate entry and the body's `site_pos` offset (body frame, "at the body origin") |
| `src/stance_twins.py:149-153` | reads the geom `task_hotplate_top_plate`; copies `qpos` and addresses the beaker joint by name |
| `src/stance_checks.py:71, 323` | the occlusion targets list the hotplate body; line 323 reads the plate geom |
| `src/task_points.py:21, 34-48` | the staging points are built from `hotplate_xy` and the plate geom |
| `src/pour_scene.py:133` | the second beaker's start height from the hotplate body's `xpos` z |
| `src/oracle.py:221` | the success check: beaker base z against the `hotplate_top` site z |
| `src/task_config.py:71, 531-535` | `hotplate_xy` (0.80, 0.66); the success check's site and geom names |
| `src/cat_demo.py:36` | the demo reads `hotplate_xy` |
| `src/trajectory_dryrun.py:222-223` | the plan waypoints use the world entry's top |
| `src/scratch_state.py:22, 280-291` | the scratch state's hotplate box from the world entry (position and axis; a tilted hotplate is already supported) |
| `src/stance_select.py:213, 421`; `src/mpvi_modules.py:311, 458, 480` | plate top from the world model (`plate_top_z`) for carry height, recovery and pick waypoints |

### A2. Treats the hotplate as furniture that never moves
| File:line | Assumption |
|---|---|
| `src/nav_footprint.py:17, 56` | obstacles are built from the model's static geoms, with `BEAKER_BODY` and `HOTPLATE_BODY` excluded by name (the hotplate is then added separately from the world model) |
| `src/home_clearance_map.py:26, 31` | the same exclusion in the home-clearance map; the maps are cached under `data/` and keyed without the hotplate's place |
| `src/mink_arm.py:37, 117` | the arm planner's furniture list is `(BENCH_BODY, HOTPLATE_BODY)` |
| `src/safety_filter/config.py:137-138` | the hotplate is a fixture (`graspable False`, `allowed_contact True`, `entry_at_top True`), box from `hotplate.xml` |
| `src/world_model.py:496` and `src/task_config.py:1233-1236, 591` | entry kind `fixture`; `known_kinds`, `kind_bodies`, `fixed_kinds`; stance requirement lists |
| `src/perception/source.py:77-78, 659-660, 735-760, 799-800, 850, 1001-1006` | the footprint test and "known height" of the hotplate are read from the world entry (a constant `HOTPLATE_SHAPE`) |
| `src/perception/camera_frames.py:63-68` | the spot test marks only free-jointed bodies and the robot as occupied (the reason a missed hotplate reads as empty) |
| `src/end_of_run_report.py:22-27` | `TASK_OBJECTS = (beaker, hotplate)` |

### A3. Free-joint and state-vector assumptions (would need a check even if they do not name the hotplate)
| File:line | Assumption |
|---|---|
| `src/replay.py:180-184` | the free joints are found in tree order: `free[0]` is the base, `free[1:]` are objects (the hotplate would become the first object, before the beaker) |
| `src/run_record.py:53-55, 295` | records `nq`, `nv` and a model hash; old recordings do not fit |
| `src/mpvi_modules.py:581` | logging only: takes the first free joint as the base (still the robot's) |
| `src/base_control.py:31`; `src/staging_source.py:534`; `src/scratch_state.py:44-47` | pick out free joints by type; each would see a new one |
| `src/episode_start.py:82-83`; `src/gravity_ff.py:101`; `src/ghost_robot.py:73`; `src/arm_collision.py:87`; `src/viewer_composite.py:189` | hard-coded `qpos[0:7]` or `[0:3]` for the robot base (the robot's body comes first in the model, so these stay right) |
| `src/oracle.py:122` | the beaker's joint by name (safe) |

## B. Experiments and tests (lines found by pattern, listed by file and line)

Method: `grep -rn -i hotplate experiments tests tools scripts` over `.py` and `.sh`, each line put in one group by the first pattern it matches (B1 to B5). A file can appear in several groups. Whether a given line is hard-coded on "the hotplate is fixed" or only reads its place is for the build step to sort; the line is listed because it reads the hotplate's position, its fixed body or its geoms.

### B1. Experiments and tests that read, set or exclude the hotplate's fixed body or its geoms by name (`task_hotplate`, `task_hotplate_base`, `task_hotplate_top_plate`, `HOTPLATE_BODY`) (58 lines)

- `experiments/arm_collision_test.py:68`: check(f"{sd}: the scene (bench, hotplate, beaker, floor) is switched off", not (names_on & {"bench", "task_hotplate", "task_beaker", "world"
- `experiments/arms_hotplate_check.py:75`: hp = model.body("task_hotplate").id
- `experiments/arms_stall_trace.py:147`: furniture_geoms = [g for g in col if bn(g) in ("bench", "task_hotplate")]
- `experiments/base_clearance_diagnosis.py:102`: planner_excluded = {"task_beaker", "task_hotplate"}
- `experiments/beaker_hollow_test.py:128`: hp = d.geom_xpos[m.geom("task_hotplate_top_plate").id]
- `experiments/beaker_hollow_test.py:129`: htop = hp[2] + m.geom_size[m.geom("task_hotplate_top_plate").id][2]
- `experiments/beaker_hollow_test.py:131`: cs = [c for c in contacts_of(m, d, b, lambda n: n == "task_hotplate")]
- `experiments/beaker_hotplate_eagle_views.py:74`: for k, g in (("hotplate_top", "task_hotplate_top_plate"), ("beaker", "task_beaker_glass")):
- `experiments/beaker_hotplate_layout_search.py:158`: beaker, hot = model.body("task_beaker").id, model.body("task_hotplate").id
- `experiments/beaker_hotplate_layout_search.py:162`: beaker_g=model.geom("task_beaker_glass").id, plate_g=model.geom("task_hotplate_top_plate").id,
- `experiments/beaker_hotplate_layout_search.py:163`: hotbase_g=model.geom("task_hotplate_base").id, hot_body=hot, static_other=static_other,
- `experiments/beaker_hotplate_layout_search.py:222`: self.hot_half_y = float(model.geom_size[model.geom("task_hotplate_base").id][1])
- `experiments/beaker_hotplate_layout_search.py:223`: self.hot_half_x = float(model.geom_size[model.geom("task_hotplate_base").id][0])
- `experiments/drop_trace.py:46`: SURFACES = ["bench", "task_hotplate", "pedestal_top", "pedestal_base"]
- `experiments/episode_test_sources.py:363`: groups = {"bench": [g for g in col if body(g) == "bench"], "hotplate+beaker": [g for g in col if body(g) in ("task_hotplate", "task_beaker")
- `experiments/exact_check_profile.py:80`: (the stance search's task config). The record saves it (object_positions.hotplate_body_pos), so it is set here before the state is restored.
- `experiments/exact_check_profile.py:83`: fc.model.body_pos[fc.model.body("task_hotplate").id] = np.asarray(rec["object_positions"]["hotplate_body_pos"], float)
- `experiments/full_check_test.py:265`: fur = [g for g in range(m.ngeom) if (m.geom_contype[g] or m.geom_conaffinity[g]) and not under(int(m.geom_bodyid[g])) and m.body(int(m.geom_
- `experiments/gravity_ff_test.py:93`: for name in ("task_beaker", "task_hotplate", "battery"):
- `experiments/grip_failure_weight_model.py:112`: plate = descendants(model, "task_hotplate")
- `experiments/held_beaker_contacts.py:53`: plate = descendants(model, "task_hotplate")
- `experiments/layouts30_generate.py:57`: hp = m.geom("task_hotplate_top_plate").id
- `experiments/layouts30_generate.py:59`: self.hotplate_half = float(m.geom_size[m.geom("task_hotplate_base").id][0])
- `experiments/look_coverage.py:117`: self.hot_body = m.body("task_hotplate").id
- `experiments/look_coverage.py:181`: elif name(t) == "task_hotplate":
- `experiments/moved_place_split_diag.py:73`: plate = [g for g in col if body(g) == "task_hotplate"]
- `experiments/no_peeking_guard_test.py:17`: * a name lookup whose argument is one of the lab objects' body-name constants (OBJECT_NAME_CONSTANTS: BEAKER_BODY, HOTPLATE_BODY, BENCH_BODY
- `experiments/no_peeking_guard_test.py:213`: ('FullCheck._log_computed', '"object_positions": {"beaker_free_joint_q": start["q_scene"][beaker_free:beaker_free + 7], "hotplate_body_pos":
- `experiments/no_peeking_guard_test.py:214`: ('FullCheck._log_computed', 'hp = self.model.body(HOTPLATE_BODY).id', 'model.body(HOTPLATE_BODY)', 'ORACLE', 'Name lookup used only to write
- `experiments/no_peeking_guard_test.py:215`: ('FullCheck._place_hotplate', 'hp = m.body(HOTPLATE_BODY).id', 'm.body(HOTPLATE_BODY)', 'NAME ONLY', 'object name used only as identity (dec
- `experiments/no_peeking_guard_test.py:371`: ('apply_pour_poses', 'top = float(data.xpos[model.body(HOTPLATE_BODY).id][2])', 'data.xpos', 'SIMULATOR TOOLS', 'apply_pour_poses places the
- `experiments/no_peeking_guard_test.py:372`: ('apply_pour_poses', 'top = float(data.xpos[model.body(HOTPLATE_BODY).id][2])', 'model.body(HOTPLATE_BODY)', 'SIMULATOR TOOLS', 'The hotplat
- `experiments/no_peeking_guard_test.py:638`: OBJECT_NAME_CONSTANTS = {"BEAKER_BODY", "HOTPLATE_BODY", "BENCH_BODY"}
- `experiments/pedestal_sweep_measure.py:83`: furniture=[g for g in col if bname(g) in ("bench", "task_hotplate")],
- `experiments/perception_kinds_test.py:62`: check("the hotplate has a scene body", CFG["kind_bodies"].get("hotplate") == "task_hotplate", str(CFG["kind_bodies"]))
- `experiments/perception_kinds_test.py:284`: lg = log.make_kinds_log(None, _FakeData({"task_hotplate": PLATE_POS.copy()}), path)
- `experiments/reach_inverse_scene.py:53`: plate = m.geom("task_hotplate_top_plate")
- `experiments/safety_filter_link7_beaker_check.py:51`: g_cap = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "task_hotplate_base")
- `experiments/safety_filter_link7_beaker_check.py:52`: g_cyl = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "task_hotplate_top_plate")
- `experiments/safety_filter_pick_place_check.py:208`: real_hot = [geom_id(m, "task_hotplate_base"), geom_id(m, "task_hotplate_top_plate")]
- `experiments/safety_filter_torso_share.py:76`: ga, gb = gid(m, "task_hotplate_base"), gid(m, "task_hotplate_top_plate")
- `experiments/safety_filter_touch_test.py:163`: g = [e for e in hp.iter("geom") if e.get("name") == "task_hotplate_base"][0]
- `experiments/scene_stall_probe.py:131`: furn = [g for g in col if bn(g) in ("bench", "task_hotplate")]
- `experiments/segfix_counts_study.py:163`: obj_xy = {n: [round(float(x), 4) for x in d_full.xpos[m_full.body(n).id][:2]] for n in ("task_beaker", "task_hotplate")}
- `experiments/stance_check_profile.py:142`: m.body_pos[m.body("task_hotplate").id] = [ctx.hotplate_xy[0], ctx.hotplate_xy[1], ctx.top]
- `experiments/stance_from_map.py:185`: m.body_pos[m.body("task_hotplate").id] = [ctx.hotplate_xy[0], ctx.hotplate_xy[1], ctx.top]
- `experiments/stance_from_map.py:310`: m.body_pos[m.body("task_hotplate").id] = [ctx.hotplate_xy[0], ctx.hotplate_xy[1], ctx.top]
- `experiments/stance_nopeeking_compare.py:125`: hp = fc.model.body("task_hotplate").id
- `experiments/stance_nopeeking_compare.py:163`: hp = fc.model.body("task_hotplate").id
- `experiments/stance_score_vs_exact.py:419`: n = norm_reason("touches openarm_left_link4_collision vs task_hotplate_top at -0.8 mm (limit 0.0 mm)")
- `experiments/stance_score_vs_exact.py:421`: check("normalise: a different link gives a different text", n != norm_reason("touches openarm_left_link3_collision vs task_hotplate_top at -
- `experiments/stance_select_moved_test.py:56`: hp = fc.model.body_pos[fc.model.body("task_hotplate").id][:2]
- `experiments/stance_selection_timing.py:73`: m.body_pos[m.body("task_hotplate").id] = [ctx.hotplate_xy[0], ctx.hotplate_xy[1], ctx.top]
- `experiments/stance_sensitivity.py:78`: m.body_pos[m.body("task_hotplate").id] = [ctx.hotplate_xy[0], ctx.hotplate_xy[1], ctx.top]
- `experiments/stance_sensitivity.py:84`: self.furn = np.array([col[g] and names[g] in ("bench", "task_hotplate") and not (open_bench and m.geom(g).name.startswith("bench_frame")) fo
- `experiments/stance_two_points.py:84`: plate = m.geom("task_hotplate_top_plate")
- `experiments/stereo_accuracy_study.py:172`: print(f"beaker body at {np.round(chk.d.xpos[m.body('task_beaker').id], 3).tolist()} m, hotplate at {np.round(chk.d.xpos[m.body('task_hotplat
- `experiments/transit_hide_trace.py:71`: for name, body in (("beaker", "task_beaker"), ("hotplate", "task_hotplate")):

### B2. Experiments and tests that use the hotplate's configured position (`hotplate_xy`) or a hotplate centre (112 lines)

- `experiments/arms_hotplate_check.py:87`: res["max_abs_diff_between_hotplate_positions"] = float(np.max(np.abs(out_default - out_held_x)))
- `experiments/beaker_hotplate_eagle_views.py:127`: mid = 0.5 * (np.array(TASK_CFG["beaker_xy"]) + np.array(TASK_CFG["hotplate_xy"]))
- `experiments/beaker_hotplate_layout_search.py:169`: def set_scene(ctx, base_xy, yaw, ped_q, q_arm, finger_q, beaker_origin, hotplate_xy):
- `experiments/beaker_hotplate_layout_search.py:179`: m.body_pos[ctx.hot_body] = [hotplate_xy[0], hotplate_xy[1], ctx.top]
- `experiments/beaker_hotplate_layout_search.py:227`: def task_points(g, beaker_xy, hotplate_xy, yaw):
- `experiments/beaker_hotplate_layout_search.py:229`: bxy, hxy = np.asarray(beaker_xy), np.asarray(hotplate_xy)
- `experiments/beaker_hotplate_layout_search.py:265`: pts = task_points(g, layout["beaker_xy"], layout["hotplate_xy"], yaw)
- `experiments/beaker_hotplate_layout_search.py:291`: set_scene(ctx, base_xy, yaw, ped_q, qs[i], finger_q, beaker_origin, layout["hotplate_xy"])
- `experiments/beaker_hotplate_layout_search.py:344`: set_scene(ctx, base_xy, yaw, ped_q, q, SEARCH_CFG["finger_open"], np.array([bxy[0], bxy[1], g.top + 0.002]), layout["hotplate_xy"])
- `experiments/beaker_hotplate_layout_search.py:373`: set_scene(ctx, bxy, yw, f["pedestal_q"], via, SEARCH_CFG["finger_open"], np.array([layout["beaker_xy"][0], layout["beaker_xy"][1], g.top + 0
- `experiments/beaker_hotplate_layout_search.py:510`: layout = dict(beaker_xy=(f["px"], g.pair_y), hotplate_xy=(f["px"] - f["spacing"], g.pair_y))
- `experiments/beaker_hotplate_layout_search.py:600`: log(f"beaker ({layout['beaker_xy'][0]:.3f}, {layout['beaker_xy'][1]:.3f}); hotplate ({layout['hotplate_xy'][0]:.3f}, {layout['hotplate_xy'][
- `experiments/beaker_hotplate_layout_search.py:623`: log(f'    "beaker_xy": ({layout["beaker_xy"][0]:.4f}, {layout["beaker_xy"][1]:.4f}),\n    "hotplate_xy": ({layout["hotplate_xy"][0]:.4f}, {l
- `experiments/beaker_hotplate_staging_search.py:287`: TASK_CFG["hotplate_xy"] = (args.hotplate_x, TASK_CFG["hotplate_xy"][1])
- `experiments/beaker_hotplate_staging_search.py:309`: bxy, hxy = np.array(TASK_CFG["beaker_xy"]), np.array(TASK_CFG["hotplate_xy"])
- `experiments/bounce_handoff_metrics.py:329`: f"TASK_CFG hotplate_xy is {TASK_CFG['hotplate_xy']} m, the unshifted default: the run used demo_video's MOVED layout, shift -0.15 m).")
- `experiments/commit_rule_measure.py:751`: layout_cfg = G.sw.layout_cfg(tuple(lj["beaker_xy"]), tuple(lj["hotplate_xy"]))
- `experiments/demo_video.py:47`: MOVED = {**TASK_CFG, "beaker_xy": (TASK_CFG["beaker_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["beaker_xy"][1]), "hotplate_xy": (TASK_C
- `experiments/demo_video.py:170`: facts = {"instruction": args.instruction, "layout": {"beaker_xy": MOVED["beaker_xy"], "hotplate_xy": MOVED["hotplate_xy"]}, "llm_mode": "cac
- `experiments/drop_trace.py:199`: "hotplate_xy": (TASK_CFG["hotplate_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["hotplate_xy"][1])}
- `experiments/furniture_tally.py:101`: b_xy, h_xy = L["beaker_xy"], L["hotplate_xy"]
- `experiments/heading_planner_timing.py:62`: cfg["hotplate_xy"] = (float(layout["hotplate_xy"][0]), float(layout["hotplate_xy"][1]))
- `experiments/landing_cue_test.py:53`: hx, hy = TASK_CFG["hotplate_xy"]
- `experiments/layouts30_episode.py:63`: cfg["hotplate_xy"] = (float(lay["hotplate_xy"][0]), float(lay["hotplate_xy"][1]))
- `experiments/layouts30_episode.py:64`: rec["layout_xy"] = {"beaker": lay["beaker_xy"], "hotplate": lay["hotplate_xy"], "edge_gap_m": lay["edge_gap_m"], "range": lay["range"]}
- `experiments/layouts30_episode.py:65`: rec["beaker_hotplate_xy"] = {"beaker": list(cfg["beaker_xy"]), "hotplate": list(cfg["hotplate_xy"])}
- `experiments/layouts30_generate.py:278`: return {"G_max_m": float(best[0]), "beaker_xy_m": best[1], "hotplate_xy_m": best[2], "gmax_grid_m": step,
- `experiments/layouts30_generate.py:326`: layouts.append({"range": k, "index_in_range": j, "gap_drawn_m": gap, "beaker_xy": [bx, by], "hotplate_xy": [hx, hy],
- `experiments/layouts30_generate.py:356`: hx = np.array([l["hotplate_xy"][0] for l in layouts]); hy = np.array([l["hotplate_xy"][1] for l in layouts])
- `experiments/layouts30_generate.py:375`: log(f"G_max {gm['G_max_m']:.3f} m, beaker {gm['beaker_xy_m']}, hotplate {gm['hotplate_xy_m']} ({time.time() - t0:.0f} s)")
- `experiments/layouts30_generate.py:407`: hx, hy = lay["hotplate_xy"]
- `experiments/layouts30_pedestal.py:261`: cfg["hotplate_xy"] = (float(lay["hotplate_xy"][0]), float(lay["hotplate_xy"][1]))
- `experiments/layouts30_test.py:63`: g = L.edge_gap(*lay["beaker_xy"], *lay["hotplate_xy"], geo)
- `experiments/look_coverage.py:12`: and the hotplate at the layout's beaker_xy and hotplate_xy on the bench top. The spawn is TASK_CFG spawn_xy / spawn_yaw (the same pose for e
- `experiments/look_coverage.py:201`: def place(self, base_xy_yaw_deg, pedestal, beaker_xy, hotplate_xy):
- `experiments/look_coverage.py:214`: m.body_pos[self.hot_body] = [hotplate_xy[0], hotplate_xy[1], self.bench_top]
- `experiments/look_coverage.py:374`: def object_centres(scene, beaker_xy, hotplate_xy, hot_top):
- `experiments/look_coverage.py:376`: hc = np.array([hotplate_xy[0], hotplate_xy[1], 0.5 * (scene.bench_top + hot_top)])
- `experiments/look_coverage.py:380`: def run_pose(scene, base, pedestal, beaker_xy, hotplate_xy, hot_top):
- `experiments/look_coverage.py:382`: scene.place(base, pedestal, beaker_xy, hotplate_xy)
- `experiments/look_coverage.py:387`: bc, hc = object_centres(scene, beaker_xy, hotplate_xy, hot_top)
- `experiments/look_coverage.py:417`: ok = np.allclose(lxy.get("beaker", [0, 0]), layout["beaker_xy"], atol=1e-6) and np.allclose(lxy.get("hotplate", [0, 0]), layout["hotplate_xy
- `experiments/look_coverage.py:482`: b_xy, h_xy = L["beaker_xy"], L["hotplate_xy"]
- `experiments/look_coverage.py:537`: layout=i, layout_check_ok=check, beaker_xy=b_xy, hotplate_xy=h_xy, range=L.get("range"), n_candidates=n_c,
- `experiments/missed_stance_check.py:41`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/perception_image_check.py:274`: hot_xy=np.array(TASK_CFG["hotplate_xy"], float))
- `experiments/perception_image_check.py:315`: self.hot_xy = np.array(TASK_CFG["hotplate_xy"], float)
- `experiments/place_diagnosis_cad.py:54`: beaker_xy = tuple(head["beaker_hotplate_xy"]["beaker"])
- `experiments/place_diagnosis_cad.py:55`: hot_xy = tuple(head["beaker_hotplate_xy"]["hotplate"])
- `experiments/place_proxy_study.py:123`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/place_tracking_main.py:283`: hp_xy = np.array(TASK_CFG["hotplate_xy"], float)
- `experiments/place_tracking_main.py:306`: scene = ST.scene_for(list(TASK_CFG["beaker_xy"]), list(TASK_CFG["hotplate_xy"]))
- `experiments/reach_inverse_scene.py:36`: "hotplate_xy": (TASK_CFG["hotplate_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["hotplate_xy"][1])},
- `experiments/reach_inverse_scene.py:57`: {"name": "hotplate", "xy": [float(v) for v in cfg["hotplate_xy"]], "z": float(plate_top + 0.002 + frac * BEAKER_CFG["height"])},
- `experiments/reach_inverse_scene.py:71`: out = {"scene": a.scene, "layout": {"beaker_xy": objects[0]["xy"], "hotplate_xy": objects[1]["xy"]}, "arm": ARM, "sweep": {"headings_deg": [
- `experiments/reach_model_plot.py:40`: pts = {"beaker (grasp)": (*TASK_CFG["beaker_xy"], surface + pad), "hotplate (place)": (*TASK_CFG["hotplate_xy"], surface + task_heights()["p
- `experiments/safety_filter_pick_place_check.py:110`: hx, hy = TASK_CFG["hotplate_xy"]
- `experiments/safety_filter_pick_scene.py:55`: hx, hy = TASK_CFG["hotplate_xy"]
- `experiments/safety_filter_rule_check.py:47`: common = dict(ped=ped, hot=[TASK_CFG["hotplate_xy"][0], TASK_CFG["hotplate_xy"][1], ctx["top"]],
- `experiments/scene_stall_probe.py:80`: _TC["hotplate_xy"] = (a.hotplate_x, _TC["hotplate_xy"][1])
- `experiments/scene_stall_probe.py:82`: _dv.MOVED["hotplate_xy"] = (a.hotplate_x, _dv.MOVED["hotplate_xy"][1])
- `experiments/score_miss_diagnosis.py:529`: env = SC.build({"beaker_xy": lxy["beaker"], "hotplate_xy": lxy["hotplate"]})
- `experiments/scratch_dryrun_setdown_diag.py:30`: "hotplate_xy": (TASK_CFG["hotplate_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["hotplate_xy"][1])}
- `experiments/segfix_counts_study.py:58`: beaker_xy, hp_xy = np.array(TASK_CFG["beaker_xy"], float), np.array(TASK_CFG["hotplate_xy"], float)
- `experiments/segfix_counts_study.py:297`: cfg["hotplate_xy"] = tuple(lays[li]["hotplate_xy"])
- `experiments/stance_calc.py:30`: env = G.make_env(G.sw.layout_cfg(tuple(lj["beaker_xy"]), tuple(lj["hotplate_xy"])))
- `experiments/stance_check_profile.py:144`: apply_task_poses(m, data, {**TASK_CFG, "beaker_xy": tuple(ctx.beaker_xy), "hotplate_xy": tuple(ctx.hotplate_xy)})
- `experiments/stance_from_map.py:187`: apply_task_poses(m, data, {**TASK_CFG_FOR_SELECT, "beaker_xy": tuple(ctx.beaker_xy), "hotplate_xy": tuple(ctx.hotplate_xy)})
- `experiments/stance_from_map.py:249`: result = {"case": name, "scene": {"beaker_xy": ctx.beaker_xy.tolist(), "hotplate_xy": ctx.hotplate_xy.tolist(), "bench_open": R.open, "grasp
- `experiments/stance_from_map.py:307`: log(f"=== case {name}: bench {'open' if R.open else 'solid'}, beaker {ctx.beaker_xy.round(3).tolist()} hotplate {ctx.hotplate_xy.round(3).to
- `experiments/stance_from_map.py:315`: result = {"case": name, "spec": CASES[name], "beaker_xy": ctx.beaker_xy.tolist(), "hotplate_xy": ctx.hotplate_xy.tolist(), "arm_layer": "col
- `experiments/stance_nopeeking_compare.py:64`: moved["hotplate_xy"] = (base["hotplate_xy"][0] - 0.15, base["hotplate_xy"][1])
- `experiments/stance_nopeeking_compare.py:68`: other["hotplate_xy"] = (base["hotplate_xy"][0] - 0.10, base["hotplate_xy"][1] - 0.10)
- `experiments/stance_nopeeking_compare.py:158`: print(f"layout {name}: beaker {cfg['beaker_xy']}, hotplate {cfg['hotplate_xy']}", flush=True)
- `experiments/stance_optimizer.py:110`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_optimizer.py:199`: return {"layout": lj["layout"], "side": lj["side"], "skipped": lj.get("skipped"), "beaker_xy": lj["beaker_xy"], "hotplate_xy": lj["hotplate_
- `experiments/stance_optimizer.py:270`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_optimizer_relpos.py:35`: hxy = np.asarray(lj["hotplate_xy"], float)
- `experiments/stance_optimizer_relpos.py:36`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_optimizer_relpos.py:58`: lj = {"layout": sc["layout"], "beaker_xy": sc["beaker_xy"], "hotplate_xy": sc["hotplate_xy"]}
- `experiments/stance_optimizer_warm.py:116`: "hotplate_xy": [sc["hotplate_xy"][0] + sh[0], sc["hotplate_xy"][1] + sh[1]]}
- `experiments/stance_optimizer_warm.py:117`: scene = ST.scene_for(sc["beaker_xy"], sc["hotplate_xy"], shift=shift)
- `experiments/stance_score_followup2.py:172`: scenes[lid] = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_score_setc.py:479`: cache[lid] = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_score_setc.py:553`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_score_setc.py:569`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_score_study.py:75`: bxy, hxy = lay["beaker_xy"], lay["hotplate_xy"]
- `experiments/stance_score_study.py:378`: json.loads((GRID / f"layout_{k:03d}.json").read_text())["hotplate_xy"])
- `experiments/stance_score_v2.py:183`: scenes[lid] = (ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"]), S.world_corridors(ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])))
- `experiments/stance_score_v2.py:201`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_score_vs_exact.py:356`: env["env"] = SC.build({"beaker_xy": lxy["beaker"], "hotplate_xy": lxy["hotplate"]})
- `experiments/stance_select_moved_test.py:39`: MOVED = {**TASK_CFG, "beaker_xy": (TASK_CFG["beaker_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["beaker_xy"][1]), "hotplate_xy": (TASK_C
- `experiments/stance_select_moved_test.py:52`: print(f"moved layout: beaker {MOVED['beaker_xy']}, hotplate {MOVED['hotplate_xy']} (TASK_CFG: {TASK_CFG['beaker_xy']}, {TASK_CFG['hotplate_x
- `experiments/stance_select_moved_test.py:57`: check("the beaker and the hotplate of the full check's scene are at the moved positions", np.allclose(bq, MOVED["beaker_xy"], atol=1e-6) and
- `experiments/stance_select_moved_test.py:114`: tmp.write_text(json.dumps({"layout": {"beaker_xy": MOVED["beaker_xy"], "hotplate_xy": MOVED["hotplate_xy"]}, "selection": rep, "select_secon
- `experiments/stance_selection_timing.py:75`: apply_task_poses(m, data, {**TASK_CFG, "beaker_xy": tuple(ctx.beaker_xy), "hotplate_xy": tuple(ctx.hotplate_xy)})
- `experiments/stance_sensitivity.py:232`: ctx.hotplate_xy = np.array([ctx.hotplate_xy[0], y])
- `experiments/stance_sensitivity.py:238`: + [("setdown", f, np.array([*ctx.hotplate_xy, z])) for f, z in zip(self.fracs, zs)]
- `experiments/stance_sensitivity.py:239`: + [("above", f, np.array([*ctx.hotplate_xy, z + 0.10])) for f, z in zip(self.fracs, zs)])
- `experiments/stance_sensitivity.py:505`: log(f"case {args.case} {CASES[args.case]}: {R.npts} points, beaker {ctx.beaker_xy.round(3).tolist()} hotplate {ctx.hotplate_xy.round(3).toli
- `experiments/stance_start_independence_check.py:52`: MOVED = {**TASK_CFG, "beaker_xy": (TASK_CFG["beaker_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["beaker_xy"][1]), "hotplate_xy": (TASK_C
- `experiments/stance_start_independence_check.py:212`: print(f"seed {seed}; moved layout: beaker {MOVED['beaker_xy']}, hotplate {MOVED['hotplate_xy']}; output {out_root}", flush=True)
- `experiments/stance_start_independence_check.py:248`: doc = {"verdict": verdict, "seed": seed, "layout": {"beaker_xy": MOVED["beaker_xy"], "hotplate_xy": MOVED["hotplate_xy"]},
- `experiments/stance_twins_validate.py:105`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_two_points.py:91`: self.hotplate_xy = self.beaker_xy - np.array([LAYOUTS[layout], 0.0])
- `experiments/stance_two_points.py:96`: + [("setdown", f, np.array([*self.hotplate_xy, z])) for f, z in zip(FRACS, zs)]
- `experiments/stance_two_points.py:97`: + [("above", f, np.array([*self.hotplate_xy, z + 0.10])) for f, z in zip(FRACS, zs)])
- `experiments/stance_two_points.py:268`: log(f"layout {tag}: beaker {ctx.beaker_xy.tolist()}, hotplate {ctx.hotplate_xy.tolist()} ({100 * np.linalg.norm(ctx.beaker_xy - ctx.hotplate
- `experiments/stance_view_model.py:52`: scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
- `experiments/stance_view_model.py:53`: env = G.make_env(G.sw.layout_cfg(tuple(lj["beaker_xy"]), tuple(lj["hotplate_xy"])))
- `experiments/transit_clearance_test.py:127`: beaker_xy, hp_xy = np.array(TASK_CFG["beaker_xy"], float), np.array(TASK_CFG["hotplate_xy"], float)
- `experiments/viewpoint_plan_report.py:78`: hx, hy = lay["hotplate_xy"]

### B3. Experiments and tests that use the hotplate's top height or footprint (`hotplate_top`, `plate_top_z`, `plate_top`, `HOTPLATE_SHAPE`, `plate_z`) (117 lines)

- `experiments/beaker_hotplate_eagle_views.py:142`: print(f"{label:16s} {r['hotplate_top']:15.2f} {r['beaker']:10.2f}   top {r['hotplate_top_bbox']}  beaker {r['beaker_bbox']}")
- `experiments/beaker_hotplate_layout_search.py:221`: self.plate_top = self.top + float(model.site_pos[model.site("hotplate_top").id][2])
- `experiments/beaker_hotplate_layout_search.py:233`: "above_plate": np.r_[hxy, g.plate_top + SEARCH_CFG["place_clear_above_plate"]],
- `experiments/beaker_hotplate_layout_search.py:234`: "setdown": np.r_[hxy, g.plate_top + C["setdown_clearance"] + 0.5 * g.beaker_h],
- `experiments/beaker_hotplate_layout_search.py:421`: log(f"base rest z {z_rest:.4f}; bench top {g.top:.3f}; plate top {g.plate_top:.3f}; beaker {2 * g.beaker_r * 1000:.0f} x {g.beaker_h * 1000:
- `experiments/beaker_hotplate_staging_search.py:27`: place    10 cm above hotplate_top
- `experiments/beaker_hotplate_staging_search.py:308`: plate_top_z = top + float(model.site_pos[model.site("hotplate_top").id][2])
- `experiments/beaker_hotplate_staging_search.py:312`: "place": np.r_[hxy, plate_top_z + C["place_clear_above_plate"]],
- `experiments/beaker_hotplate_staging_search.py:316`: f"beaker {2 * beaker_r * 1000:.0f} mm x {beaker_h * 1000:.0f} mm; hotplate_top z {plate_top_z:.3f}")
- `experiments/beaker_hotplate_success_test.py:46`: top_site = data.site("hotplate_top").xpos.copy()
- `experiments/bounce_handoff_metrics.py:326`: sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, SUCCESS_CFG["hotplate_site"])
- `experiments/episode_test_sources.py:45`: The beaker is placed with its origin (its bottom centre) 2 mm above the "hotplate_top" site, upright, with zero velocity.
- `experiments/episode_test_sources.py:77`: top = data.site("hotplate_top").xpos
- `experiments/furniture_tally.py:83`: hot_top = float(geometry["hotplate_top_z_m"])
- `experiments/grip_failure_weight_model.py:117`: plate_top = float(data.site("hotplate_top").xpos[2])
- `experiments/grip_failure_weight_model.py:230`: "bottom_clear_mm": 1000 * float(bpos[2] - plate_top), "beaker_pad_mm": 1000 * float(np.linalg.norm(p - bpos))}
- `experiments/layouts30_generate.py:58`: self.hotplate_top_z = float(d.geom_xpos[hp][2] + m.geom_size[hp][2])
- `experiments/layouts30_generate.py:159`: base = geo.bench_top_z if kind == "beaker" else geo.hotplate_top_z
- `experiments/layouts30_generate.py:164`: base = geo.bench_top_z if kind == "beaker" else geo.hotplate_top_z
- `experiments/layouts30_generate.py:368`: f"hotplate top z {geo.hotplate_top_z:.3f}, beaker radius {geo.beaker_radius:.3f}, maps {len(maps)} bins")
- `experiments/layouts30_generate.py:382`: "hotplate_top_z_m": geo.hotplate_top_z, "beaker_radius_m": geo.beaker_radius, "beaker_height_m": geo.beaker_height},
- `experiments/look_coverage.py:464`: hot_top = float(geometry["hotplate_top_z_m"])
- `experiments/mpvi_monitor_test.py:96`: top_site = data.site("hotplate_top").xpos.copy()
- `experiments/no_peeking_guard_test.py:118`: 'src/task_beaker_hotplate.py': (10, 'stance/nav (legacy plate_top_z, view_points: DEPRECATED, callers in stance/nav): cheating read(s) left 
- `experiments/no_peeking_guard_test.py:209`: ('scene_heights_from_model', 'return {"bench_top": bench_top_z(model), "plate_top": plate_top_z(model, data), "beaker_z": float(data.site("b
- `experiments/no_peeking_guard_test.py:218`: ('FullCheck._place_hotplate', 'offset = np.asarray(m.site_pos[m.site("hotplate_top").id], float)', "m.site('hotplate_top')", 'NAME ONLY', 's
- `experiments/no_peeking_guard_test.py:219`: ('FullCheck._place_hotplate', 'offset = np.asarray(m.site_pos[m.site("hotplate_top").id], float)', 'm.site_pos', 'SCRATCH', "The hotplate's 
- `experiments/perception_disagreement_log_test.py:101`: def plate_top_z(self):
- `experiments/perception_kinds_sweep.py:59`: truth_hp = np.array(data.site("hotplate_top").xpos, float)
- `experiments/perception_known_occluders_test.py:123`: plate_world.plate_top_z = world.plate_top_z
- `experiments/perception_postplace_test.py:189`: """What the chain reads from the world: a hotplate whose footprint is centred at plate_xy with its top at plate_z, the bench top at
- `experiments/perception_postplace_test.py:191`: def __init__(self, plate_xy, plate_z, beaker_props=None):
- `experiments/perception_postplace_test.py:192`: self.plate_xy, self.plate_z, self.beaker_props = plate_xy, plate_z, beaker_props
- `experiments/perception_postplace_test.py:203`: def plate_top_z(self):
- `experiments/perception_postplace_test.py:204`: return self.plate_z
- `experiments/perception_postplace_test.py:223`: plate_z6 = dl.BENCH_Z + 0.07                                # a plate 7 cm above the bench
- `experiments/perception_postplace_test.py:225`: cam, R = pose6(plate_z6, plate_z6 + 0.9, 0.3)               # (a) a beaker standing on the plate, the world says so
- `experiments/perception_postplace_test.py:227`: s = src._sighting(World6((0.0, 0.0), plate_z6, {"supported_by": "hotplate"}), dl.detection(box6(cam, R, plate_z6)), dl.frame(cam, R))
- `experiments/perception_postplace_test.py:229`: check("6(a) its settled height is the plate top (1e-6)", s is not None and abs(float(s.pos[2]) - plate_z6) < 1e-6,
- `experiments/perception_postplace_test.py:250`: t_cross = (plate_z6 + 0.5 * dl.H_BEAKER - zc3) / (mid[2] - zc3)
- `experiments/perception_postplace_test.py:253`: s = src._sighting(World6((float(cross[0]), float(cross[1])), plate_z6, {"supported_by": "bench"}), dl.detection(box_c), dl.frame(cam, R))
- `experiments/perception_postplace_test.py:265`: s = src._sighting(World6((float(cross[0]), float(cross[1])), plate_z6, {}), dl.detection(box_c), dl.frame(cam, R))
- `experiments/perception_postplace_test.py:304`: """What _settle_release and _export read and write: get, upsert, remove, plate_top_z and entries (none here). The upserted entries are kept 
- `experiments/perception_postplace_test.py:305`: def __init__(self, plate_xy, plate_z):
- `experiments/perception_postplace_test.py:306`: self.plate_xy, self.plate_z, self.store = plate_xy, plate_z, {}
- `experiments/perception_postplace_test.py:323`: def plate_top_z(self):
- `experiments/perception_postplace_test.py:324`: return self.plate_z
- `experiments/perception_release_slip_test.py:345`: """What the chain reads from the world for the support rules: a hotplate whose footprint is centred at plate_xy with its top at plate_z, the
- `experiments/perception_release_slip_test.py:348`: def __init__(self, plate_xy, plate_z, beaker_props=None):
- `experiments/perception_release_slip_test.py:349`: self.plate_xy, self.plate_z, self.beaker_props = plate_xy, plate_z, beaker_props
- `experiments/perception_release_slip_test.py:360`: def plate_top_z(self):
- `experiments/perception_release_slip_test.py:361`: return self.plate_z
- `experiments/perception_release_slip_test.py:427`: plate_z = dl.BENCH_Z + 0.07
- `experiments/perception_release_slip_test.py:432`: t_cross = (plate_z + 0.5 * dl.H_BEAKER - zc) / (mid[2] - zc)
- `experiments/perception_release_slip_test.py:434`: world_hot = World6((float(cross[0]), float(cross[1])), plate_z, {"supported_by": "hotplate"})
- `experiments/perception_release_slip_test.py:448`: check("A5(c) settled: the height is the plate top (1e-6)", s is not None and abs(float(s.pos[2]) - plate_z) < 1e-6,
- `experiments/perception_unsettled_depth_test.py:43`: from src.world_model import HOTPLATE_SHAPE  # noqa: E402
- `experiments/perception_unsettled_depth_test.py:50`: PLATE_Z = BENCH_Z + 0.05             # m: the hotplate top (synthetic); the plate is far from the object, so its footprint is missed
- `experiments/perception_unsettled_depth_test.py:129`: self.ents = {"hotplate": SimpleNamespace(position=np.array([-0.60, 0.60, PLATE_Z])),
- `experiments/perception_unsettled_depth_test.py:135`: def plate_top_z(self):
- `experiments/perception_unsettled_depth_test.py:136`: return PLATE_Z
- `experiments/perception_unsettled_depth_test.py:182`: plate_z = world.plate_top_z()
- `experiments/perception_unsettled_depth_test.py:189`: surface_z = plate_z
- `experiments/perception_unsettled_depth_test.py:190`: hit = locate(det.center_uv, det.sigma_px, *cam, plate_z, h, r, coef)
- `experiments/perception_unsettled_depth_test.py:191`: if hit is None or not (abs(float(hit[0][0]) - float(plate.position[0])) <= float(HOTPLATE_SHAPE["half"][0])
- `experiments/perception_unsettled_depth_test.py:192`: and abs(float(hit[0][1]) - float(plate.position[1])) <= float(HOTPLATE_SHAPE["half"][0])):
- `experiments/perception_visible_features_test.py:104`: def plate_top_z(self):
- `experiments/pipeline_pick_place_run.py:57`: out[oid] = sim.data.site("hotplate_top").xpos
- `experiments/pipeline_pick_place_run.py:184`: plate = d.site("hotplate_top").xpos
- `experiments/place_tracking_main.py:127`: plate_top = place_th[-1] - cfg["setdown_gap_m"] - grasp_off
- `experiments/place_tracking_main.py:128`: geometry = {"place_target_height_m": place_th[-1], "grasp_offset_m": round(grasp_off, 4), "implied_plate_top_m": round(plate_top, 4), "landi
- `experiments/place_tracking_main.py:130`: off_z = L["target_z"] - plate_top - cfg["setdown_gap_m"]
- `experiments/place_tracking_main.py:134`: % (plate_top, grasp_off, [g["pad_minus_beaker_z_at_plan_m"] for g in geometry["landings"]], [g["grip_shift_mm"] for g in geometry["landings"
- `experiments/place_tracking_main.py:281`: hp_z = float(task_heights(TASK_CFG, BEAKER_CFG)["plate_top"])        # the hotplate entry's z in the world model (plan_place's hp[2])
- `experiments/place_tracking_main.py:301`: "theta_deg": round(math.degrees(th), 2), "check_landing_xy_residual_mm": round(resid_mm, 2), "plate_top_z_m": hp_z, "log_place_target_height
- `experiments/ray_whatif_study.py:68`: plate_z = float(world.plate_top_z())
- `experiments/ray_whatif_study.py:71`: hit = locate(uv, 0.0, *cam, plate_z + lift_m)
- `experiments/reach_inverse_scene.py:54`: plate_top = float(d.geom_xpos[plate.id][2] + m.geom_size[plate.id][2])
- `experiments/safety_filter_braking_episode.py:35`: from src.task_beaker_hotplate import load_task, plate_top_z_world  # noqa: E402
- `experiments/safety_filter_braking_episode.py:58`: def __init__(self, plate_top, enabled=True):
- `experiments/safety_filter_braking_episode.py:59`: self.plate_top, self.enabled = plate_top, enabled
- `experiments/safety_filter_braking_episode.py:145`: shelf = Wall(plate_top_z_world(make_sim_world_model(sim.model, sim.data)), enabled=not args.no_shelf)
- `experiments/safety_filter_braking_episode.py:156`: info = {"run": run, "speed_source": args.speed_source, "outcome": s["outcome"], "wall_s": wall, "plate_top_z": shelf.plate_top,
- `experiments/safety_filter_pick_place_check.py:40`: from src.task_beaker_hotplate import apply_task_poses, bench_top_z, load_task, plate_top_z_world  # noqa: E402
- `experiments/safety_filter_pick_place_check.py:107`: plate_top = plate_top_z_world(make_sim_world_model(m, d))         # task aa62 harness leftovers, Part 1: from the world model
- `experiments/safety_filter_pick_place_check.py:113`: z_carry_ref = plate_top
- `experiments/safety_filter_pick_place_check.py:116`: z_place = plate_top + PICK_PLACE_CFG["setdown_gap_m"] + f_mid * h
- `experiments/safety_filter_pick_place_check.py:228`: bottom_now = plate_top + PICK_PLACE_CFG["setdown_gap_m"]
- `experiments/safety_filter_pick_scene.py:20`: from src.task_beaker_hotplate import apply_task_poses, bench_top_z, load_task, plate_top_z_world  # noqa: E402
- `experiments/safety_filter_pick_scene.py:52`: plate_top = plate_top_z_world(make_sim_world_model(m, d))         # task aa62 harness leftovers, Part 1: from the world model
- `experiments/safety_filter_pick_scene.py:58`: z_carry = max(plate_top + PICK_PLACE_CFG["grasp_height_frac"] * h + PICK_PLACE_CFG["carry_gap_m"],
- `experiments/safety_filter_pick_scene.py:60`: z_place = plate_top + PICK_PLACE_CFG["setdown_gap_m"] + f_mid * h
- `experiments/safety_filter_pick_scene.py:136`: "top": top, "plate_top": plate_top, "h": h, "bx": bx, "by": by, "hx": hx, "hy": hy,
- `experiments/safety_filter_pick_scene.py:149`: return (ctx["hx"], ctx["hy"]), ctx["plate_top"] + PICK_PLACE_CFG["setdown_gap_m"], False
- `experiments/safety_filter_rule_check.py:48`: plate_top=ctx["plate_top"], bench_top=ctx["top"], h=ctx["h"], f_mid=ctx["f_mid"],
- `experiments/safety_filter_rule_check.py:101`: bx, by, bz = hx, hy, p["plate_top"] + cfg_setdown()
- `experiments/scene_heights_test.py:17`: from src.task_beaker_hotplate import bench_top_z, load_task, plate_top_z, plate_top_z_world, scene_heights  # noqa: E402
- `experiments/scene_heights_test.py:60`: model_reads = {"bench top": sim_model["bench_top"], "hotplate plate top": plate_top_z_world(live), "beaker z": sim_model["beaker_z"], "beake
- `experiments/scene_heights_test.py:61`: site_top = float(d.site("hotplate_top").xpos[2])
- `experiments/scene_heights_test.py:82`: check("the hotplate's site 'hotplate_top' is at the plate top (within 0.1 mm)", abs(site_top - plate_top_z(m, d)) <= TOL_M, f"site {site_top
- `experiments/score_miss_diagnosis.py:112`: plate_top = p.centre[2] + p.half[2]
- `experiments/score_miss_diagnosis.py:117`: z_carry = max(plate_top + PICK_PLACE_CFG["grasp_height_frac"] * H + PICK_PLACE_CFG["carry_gap_m"], grasp_z + CARRY_LIFT_M)
- `experiments/score_miss_diagnosis.py:124`: set_z = plate_top + PICK_PLACE_CFG["grasp_height_frac"] * H + PICK_PLACE_CFG["setdown_gap_m"]
- `experiments/scratch_dryrun_setdown_diag.py:24`: from src.task_points import plate_top_z
- `experiments/scratch_dryrun_setdown_diag.py:61`: bench = float(bench_top_z(model)); hp = float(fc.scene_data.site("hotplate_top").xpos[2])
- `experiments/scratch_dryrun_setdown_diag.py:63`: num = dict(bench_top_z_m=bench, hotplate_top_z_m=hp, setdown_gap_m=float(td.PICK_PLACE_CFG["setdown_gap_m"]),
- `experiments/stance_nopeeking_compare.py:4`: step 2, S6: the carry height of the pick spec (stance_select.py step_target) read from the simulator's scene copy (legacy plate_top_z) versu
- `experiments/stance_nopeeking_compare.py:5`: the world model (plate_top_z_world, and WorldModel.plate_top_z).
- `experiments/stance_nopeeking_compare.py:38`: from src.task_beaker_hotplate import bench_top_z, plate_top_z, plate_top_z_world, view_points, view_points_world  # noqa: E402
- `experiments/stance_nopeeking_compare.py:169`: old = plate_top_z(fc.model, fc.scene_data)
- `experiments/stance_nopeeking_compare.py:170`: new_fn = plate_top_z_world(world)
- `experiments/stance_nopeeking_compare.py:171`: new_entry = world.plate_top_z()
- `experiments/stance_nopeeking_compare.py:172`: check(f"{name} S6 plate top: legacy plate_top_z vs plate_top_z_world", old == new_fn, f"old {old!r} new {new_fn!r} diff {abs(old - new_fn):.
- `experiments/stance_nopeeking_compare.py:173`: check(f"{name} S6 plate top: legacy vs WorldModel.plate_top_z", old == new_entry, f"old {old!r} new {new_entry!r} diff {abs(old - new_entry)
- `experiments/stance_sensitivity.py:236`: zs = [ctx.plate_top + 0.002 + f * H for f in self.fracs]
- `experiments/stance_two_points.py:87`: self.plate_top = float(mujoco_data.geom_xpos[plate.id][2] + m.geom_size[plate.id][2])
- `experiments/stance_two_points.py:94`: zs = [self.plate_top + 0.002 + f * H for f in FRACS]

### B4. Experiments and tests that read the hotplate from the world model (`get('hotplate')`, `HOTPLATE_ID`, `object_pose`) (59 lines)

- `experiments/detector_kinds_study.py:71`: "hotplate": np.array(data.body(kinds["hotplate"]).xpos, float)[:2]}
- `experiments/end_of_run_report_test.py:76`: check("hotplate sd 0: no error in sd", rows["hotplate"]["error_in_sd"] is None and rows["hotplate"]["error_xy_mm"] < 1e-9)
- `experiments/grounding_test.py:83`: w.upsert(fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:85`: check("entries by kind, and what a hand holds", ids(w.entries("fixture")) == ["hotplate"] and ids(w.entries("object")) == ["beaker", "flask"
- `experiments/grounding_test.py:121`: for phrase, want in [("the hotplate", ["hotplate"]), ("The Hot Plate.", ["hotplate"]), ("a beaker", ["beaker_full", "beaker_empty"]), ("the 
- `experiments/grounding_test.py:122`: ("the glass beaker", ["beaker_full"]), ("the red beaker", []), ("the test tube", ["tube"]), ("the tube", ["tube"]), ("the hot plate", ["hotp
- `experiments/grounding_test.py:128`: one = make_world(obj("beaker", ["beaker"], 0.1), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:141`: two = make_world(obj("b1", ["beaker"], 0.1, contents="liquid"), obj("b2", ["beaker"], 0.2), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:159`: held = make_world(obj("b1", ["beaker"], 0.1), obj("b2", ["beaker"], 0.2, held_by="left"), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:165`: solo = make_world(obj("b2", ["beaker"], 0.2, held_by="left"), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:168`: other = make_world(obj("b1", ["beaker"], 0.1), obj("flask", ["flask"], 0.5, held_by="left"), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:226`: w = make_world(obj("beaker", ["beaker"], 0.1, held_by=None), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:240`: w = make_world(obj("beaker", ["beaker"], 0.1, held_by=None), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:255`: w = make_world(obj("beaker", ["beaker"], 0.1), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/grounding_test.py:262`: orch, nav, mp = build(make_world(fixture("hotplate", ["hotplate"], 1.0)), tagged["segments"])
- `experiments/grounding_test.py:265`: w = make_world(obj("b1", ["beaker"], 0.1, contents="liquid"), obj("b2", ["beaker"], 0.2), fixture("hotplate", ["hotplate"], 1.0))
- `experiments/layouts30_generate.py:319`: if not (in_band(bands["beaker"], bx, by, geo) and in_band(bands["hotplate"], hx, hy, geo)):
- `experiments/layouts30_generate.py:415`: if not (in_band(bands["beaker"], bx, by, geo) and in_band(bands["hotplate"], hx, hy, geo)):
- `experiments/mpvi_pipeline_test.py:101`: hp, bk = wm.object_pose("hotplate")["position"], wm.object_pose("beaker")["position"]
- `experiments/perception_fusion_test.py:159`: kinds["hotplate"].update([S("hotplate", 0.3, 0.2, sigma=0.02, floor=0.01)], float(k), vp, DOWN, None)
- `experiments/perception_fusion_test.py:163`: h, st = kinds["hotplate"].objects["hotplate_0"], kinds["stool"].objects["stool_0"]
- `experiments/perception_kinds_sweep.py:62`: hp = world.get("hotplate")
- `experiments/perception_kinds_sweep.py:66`: "error_xy_mm": 1000 * float(np.hypot(*(o.estimate[:2] - truth_hp[:2])))} for name, o in src.kind_fusions["hotplate"].objects.items()}
- `experiments/perception_kinds_test.py:67`: h = CFG["per_kind"]["hotplate"]
- `experiments/perception_kinds_test.py:87`: check("the hotplate is reported in every frame", seen["hotplate"] == n, f"{seen['hotplate']} of {n}")
- `experiments/perception_kinds_test.py:114`: check("hotplate sigma_px = sqrt(3^2 + 3) at a 60 px box (the beaker without the glass factor)", math.isclose(sig["hotplate"], want_h, rel_to
- `experiments/perception_kinds_test.py:116`: check("hotplate steady-offset floor = 3 px", math.isclose(off["hotplate"], 3.0, rel_tol=1e-9), f"{off['hotplate']:.4f}")
- `experiments/perception_kinds_test.py:160`: boxes["hotplate"] = (100.0, 80.0, 300.0, 260.0, 2000)
- `experiments/perception_kinds_test.py:179`: boxes["hotplate"] = project_box(PLATE_MID, 120.0, 5000)
- `experiments/perception_kinds_test.py:326`: fh = [o for o in src.kind_fusions["hotplate"].objects.values()]
- `experiments/perception_kinds_test.py:328`: e = w.get("hotplate")
- `experiments/perception_kinds_test.py:351`: check("grounding: 'the hotplate' and 'the hot plate' resolve to the hotplate only", ids("the hotplate") == ["hotplate"] and ids("the hot pla
- `experiments/perception_kinds_test.py:375`: h = list(src3.kind_fusions["hotplate"].objects.values())
- `experiments/perception_unsettled_depth_test.py:181`: plate = world.get("hotplate")
- `experiments/ray_whatif_study.py:67`: plate = world.get("hotplate")
- `experiments/safety_filter_braking_analyze.py:183`: out["hotplate"] = h
- `experiments/safety_filter_braking_b_test.py:38`: check("catalog: the hotplate is an allowed-contact surface, the beaker is not", OBJECT_CATALOG["hotplate"]["allowed_contact"] is True and OB
- `experiments/safety_filter_braking_b_test.py:409`: hp_o = objs.get("hotplate")
- `experiments/safety_filter_braking_d_test.py:34`: not cfg.OBJECT_CATALOG["hotplate"].get("work_surface", False) and not cfg.OBJECT_CATALOG["beaker"].get("work_surface", False))
- `experiments/safety_filter_pick_place_check.py:297`: flags = [f"{flag(v)}({nm})" for nm, v in (("bench", sg["bench"]), ("plate", sg["hotplate"]), ("beaker", sg["beaker"])) if v is not None and 
- `experiments/safety_filter_pick_place_check.py:298`: print(f"{row['moment']} | {part} | {fmt(sg['bench'])} / {fmt(sg['hotplate'])} / {fmt(sg['beaker'])} | "
- `experiments/safety_filter_pick_place_check.py:299`: f"{fmt(rg['bench'])} / {fmt(rg['hotplate'])} / {fmt(rg['beaker'])} | {','.join(flags)}")
- `experiments/safety_filter_touch_test.py:166`: check("catalog: hotplate half sizes match models/objects/hotplate.xml", tuple(cfg.OBJECT_CATALOG["hotplate"]["half_m"]) == hs, f"({hs})")
- `experiments/safety_filter_touch_test.py:167`: check("catalog: hotplate centre above its bottom matches", abs(cfg.OBJECT_CATALOG["hotplate"]["centre_above_bottom_m"] - hz) < 1e-12)
- `experiments/scene_heights_test.py:48`: "hotplate plate top": float(static.object_pose("hotplate")["position"][2]),
- `experiments/scene_heights_test.py:55`: "hotplate plate top": float(live.object_pose("hotplate")["position"][2]),
- `experiments/score_miss_diagnosis.py:95`: return ST.scene_for(lxy["beaker"], lxy["hotplate"])
- `experiments/segfix_counts_study.py:127`: row = {"beaker_px": with_r["beaker"], "beaker_px_free": free["beaker"], "hotplate_px": with_r["hotplate"], "hotplate_px_free": free["hotplat
- `experiments/stance_from_map.py:202`: f"eagle view: beaker hidden <= {100 * OCC_MAX['beaker']:.0f} %, hotplate hidden <= {100 * OCC_MAX['hotplate']:.0f} % (pixels), view margin w
- `experiments/stance_from_map.py:245`: "hotplate_occlusion_margin": OCC_MAX["hotplate"] - pr["hotplate_hidden_frac"], "view_margin": pr["view_margin"], "view_margin_over_limit": p
- `experiments/stance_from_map.py:263`: f"({chosen['beaker_px']} px visible; limit {100 * OCC_MAX['beaker']:.0f} %), hotplate {100 * chosen['hotplate_hidden_frac']:.1f} % hidden (l
- `experiments/stance_nopeeking_compare.py:132`: e = world.get("hotplate")
- `experiments/stance_score_vs_exact.py:342`: scene = ST.scene_for(lxy["beaker"], lxy["hotplate"])
- `experiments/stance_source_switch_test.py:96`: check("beaker missing: beaker", missing_for_search(FakeWorld(["hotplate"])) == "beaker")
- `experiments/support_test.py:72`: i = step_support(w, "place", {"manipulated": w.get("beaker"), "destination": w.get("hotplate")}, "the hotplate")
- `experiments/support_test.py:98`: w.get("hotplate").properties["supported_by"] = "beaker"
- `experiments/transit_view_test.py:78`: lim_b, lim_h = STANCE_REQUIREMENTS["occlusion_max_hidden"]["beaker"], STANCE_REQUIREMENTS["occlusion_max_hidden"]["hotplate"]
- `tests/test_grounding_encoder.py:133`: print(f"     scores for 'flask': beaker {scores['beaker']:.4f}, hotplate {scores['hotplate']:.4f}, bench {scores['bench']:.4f} (threshold {t
- `tests/test_grounding_encoder.py:135`: check("the encoder does not match hotplate or bench (both below the threshold)", scores["hotplate"] < thr and scores["bench"] < thr)

### B5. Lines that say or assume the hotplate is a fixture or does not move (34 lines)

- `experiments/edge_sampling_test.py:115`: world.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.0, 0.0, 0.8]), None, {"supported_by": "bench"}, "map", 0.0)
- `experiments/forced_end_of_run_test.py:58`: wm.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.6, 0.0, 0.0]), None, {}))
- `experiments/grounding_test.py:95`: Entry("hotplate", "hotplate", ("hotplate", "hot plate"), "fixture", np.zeros(3), None, {"location": "bench"}), obj("lamp", ["lamp"], 0.2))
- `experiments/grounding_test.py:119`: w = make_world(obj("beaker_full", ["beaker", "glass beaker"], 0.1, contents="liquid"), obj("beaker_empty", ["beaker"], 0.2), fixture("hotpla
- `experiments/no_peeking_guard_test.py:216`: ('FullCheck._place_hotplate', 'if int(m.body_parentid[hp]) != 0 or not np.array_equal(m.body_quat[hp], np.array([1.0, 0.0, 0.0, 0.0])):', 'm
- `experiments/orchestrator_retry_test.py:74`: world.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.3, 0, 0.0]), None, {}))
- `experiments/perception_image_check.py:24`: the occluder is a floating box (no physics). The hotplate is not moved (a fixture).
- `experiments/perception_kinds_test.py:69`: check("hotplate_from_perception is False by default (the hotplate entry stays the truth fixture; row M923)", CFG["hotplate_from_perception"]
- `experiments/perception_kinds_test.py:70`: check("the hotplate is a fixed kind (row M922)", "hotplate" in CFG["fixed_kinds"])
- `experiments/perception_kinds_test.py:215`: w.upsert(Entry("hotplate", "hotplate", ("hotplate", "hot plate"), "fixture", PLATE_POS.copy(), None, {"height": 0.05}, "map", 0.0))
- `experiments/perception_kinds_test.py:337`: check("hotplate_from_perception False: the 'hotplate' entry is untouched (truth fixture)", np.array_equal(e.position, truth_pos) and e.found
- `experiments/perception_kinds_test.py:368`: # the hotplate (a fixed kind) is never counted moved even when its spot looks empty and it is missed
- `experiments/perception_kinds_test.py:376`: check("a fixed kind is never 'seen empty' (row M922): the hotplate is not flagged moved after being missed", len(h) == 1 and h[0].empty_coun
- `experiments/perception_known_occluders_test.py:8`: switch known_occluders False nothing changes; the world model's hotplate entry is a known occluder; the lab map has no micro_base fixture;
- `experiments/perception_known_occluders_test.py:120`: plate_world = SimpleNamespace(entries=lambda: [SimpleNamespace(id="hotplate", kind="fixture", properties={"height": 0.07, "shape": {"half": 
- `experiments/perception_log_held_test.py:117`: # the hotplate fixture the chain's export reads (its top centre gives the plate height); the lab map writes it in the runs
- `experiments/perception_log_held_test.py:118`: world.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.60, 0.00, 0.90]), np.array([0.0, 0.0, 1.0]), {}, "map", 0.0
- `experiments/perception_release_slip_test.py:192`: world = WorldModel()                                               # the fixtures the export reads: the bench and the hotplate (as perceptio
- `experiments/perception_release_slip_test.py:194`: world.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.5, 0.0, 0.85]), None, {"height": 0.05}, "map", 0.0))
- `experiments/perception_release_slip_test.py:450`: print("  --  A5(d) the depth rule (rule 1 may still choose the hotplate while unsettled): NOT BUILT, needs a depth-image fixture")
- `experiments/perception_shared_source_test.py:107`: w.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", PLATE_POS.copy(), None, {"height": 0.05}, "map", 0.0))
- `experiments/perception_switch_test.py:185`: w.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", PLATE_POS.copy(), None, {"height": 0.05}, "map", 0.0))
- `experiments/safety_filter_braking_b_test.py:389`: # the hotplate reaches the filter: the simulator's world model keeps it as a FIXTURE entry at the centre of its top face
- `experiments/safety_filter_braking_b_test.py:406`: ad = WorldModelAdapter(_WM([_Entry("beaker", "object", (0.85, 0.66, 1.0825)), _Entry("hotplate", "fixture", (0.65, 0.66, 1.0825)),
- `experiments/safety_filter_braking_b_test.py:410`: check("adapter: the hotplate (a fixture entry in the world model) is passed to the filter, the bench (not in the catalog) is not", hp_o is n
- `experiments/safety_filter_estimated_margin_test.py:110`: hot_truth = WorldObject(id="hotplate", shape="box", size=(0.1, 0.1, 0.02), centre=(0.2, 0.2, 0.0), rot=EYE, fixture=True, allowed_contact=Tr
- `experiments/safety_filter_estimated_margin_test.py:111`: hot_est = WorldObject(id="hotplate", shape="box", size=(0.1, 0.1, 0.02), centre=(0.2, 0.2, 0.0), rot=EYE, fixture=True, allowed_contact=True
- `experiments/safety_filter_object_detector_test.py:4`: fixtures (the hotplate), names the nearest of two objects, the factory returns the configured implementation and rejects unknown names, and
- `experiments/safety_filter_object_detector_test.py:65`: hotplate = dataclasses.replace(hotplate, fixture=True)
- `experiments/safety_filter_object_detector_test.py:67`: check("a fixture (the hotplate) at the pads is not named: None", got is None, f"got {got!r}")
- `experiments/safety_filter_rule_check.py:91`: """World shapes for the arm-vs-world check at a moment: lab fixtures, the hotplate (base and plate), the beaker (if on a surface)."""
- `experiments/support_test.py:48`: w.upsert(E("hotplate", "fixture", supported_by="bench", height=0.068))
- `experiments/viewpoint_plan_report.py:9`: layout's beaker and hotplate as occluders (the plan itself does not read the layout: the objects are not map fixtures).
- `experiments/vlm_checker_test.py:289`: world.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.3, 0, 0.0]), None, {}))

## C. Simulation runs and stored outputs that depend on the hotplate being fixed

- The manual bench references (`experiments/baselines/manual_reference_20261210_88c1281.csv`, `manual_reference_20261224_828ed3b.csv`) and `data/cc_baseline/manual_headless_cams.csv`: same scene, one more body and extra bench contacts would likely change the last decimals (not tested).
- Recordings (`data/recordings/*`, replays through `src/replay.py`): `nq` and the model hash change.
- Stance, reach and home-clearance maps under `data/` (git-ignored): built with the hotplate as static furniture at the configured place.
- `experiments/layouts30_*.py`, `experiments/beaker_hotplate_layout_search.py`, `experiments/place_tracking_main.py`: move the hotplate between layouts by changing `hotplate_xy` and `body_pos` (B1, B2); for a free body they would write `qpos` instead.
- The Dec 15 pick-end run and the other baselines in `docs/progress.md` were made with the fixed hotplate.

## Needs a decision (David), before the build

1. Confirm the scope: the hotplate gets a free joint in `models/objects/hotplate.xml`, and every place in A1 and in B1 (the ones that move it by `body_pos`) is changed to write `qpos`.
2. Mass and holding: give the hotplate a mass (or a density) and say how it should stay put (heavy and friction only, or a weld constraint that makes it fixed again). No value is chosen here. A hotplate with no mass would get the simulator's default density, which is a choice nobody made.
3. Whether the hotplate may be pushed and may fall off the bench (then M1024's one rule applies to it fully), or must stay on the bench top.
4. Which references are regenerated after the change (the manual references, `data/cc_baseline`, recordings, the maps under `data/`), and who runs them.
5. Whether the world model keeps the kind `fixture` for it or it becomes a movable object (this decides `fixed_kinds`, `HOTPLATE_SHAPE`, the safety filter's `entry_at_top` and `allowed_contact`).

## Noticed, not changed

- `models/objects/hotplate.xml` starts with the line "Code generated by Claude", which David withdrew as a rule on Nov 2 (not removed).
- The stance-search cache key (`src/task_beaker_hotplate.py:137`) already includes the hotplate's `xy`, so a moved hotplate would not reuse a cache.

## Technical block

- Tree `/home/vboxuser/projects/openarm-tracer-sim`, main, hash at writing `aa722792`. No test or simulation was run.
