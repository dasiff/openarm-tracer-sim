"""Flat configuration dictionaries for the beaker-on-hotplate task (models/scenes/chemistry_lab_beaker_hotplate.xml).

Every pose and threshold of the task lives here so a later run can randomize it by copying a dict and
changing entries (task_beaker_hotplate.apply_task_poses() writes the object poses into the model).
Plain dicts of numbers, strings and tuples; no nesting, no classes. This module has no functions.

The dictionaries and who reads them:
    TASK_CFG: scene file, object and robot poses and the start-up times of the task, read by src/task_beaker_hotplate.py,
        src/staging_source.py and src/task_policy.py (a recorded run stores its own copy, which src/replay.py uses). The staging, ready and grasp poses were found by the layout
        search and must be re-computed (experiments/beaker_hotplate_layout_search.py) if the objects, spawn or pedestal change.
    BEAKER_CFG: the hollow glass beaker (size, wall, masses, contact friction of the fingers), built at load time by src/beaker.py.
    POUR_CFG: the pouring scene (design plan §4.2; src/pour_scene.py): the second beaker and the balls that stand in for the liquid.
    GRIP_FORCE_TABLE: the gripper force cap per object, looked up by the demo generator and later the openpi adapter.
    FURNITURE_CFG: the layered furniture map (design plan §3.4; src/furniture_map.py): resolution, the two height layers and the clearances of the first approximation.
    STANCE_CFG: settings of the stance finder (src/stance_finder.py).
    STANCE_REQUIREMENTS: the requirements a stance and a home pose must meet, the same in the stance finder's selection (experiments/stance_from_map.py), the home pose search
        (experiments/home_pose_search.py) and experiments/home_pose_test.py (src/stance_checks.py measures them).
    GRASP_MAP_CFG: build settings of the grasp reachability map (design plan §3.1; src/grasp_rules.py, src/reach_map.py). Map files are not committed, only these settings.
    SEARCH_CFG: settings of the offline staging pose search (experiments/beaker_hotplate_staging_search.py).
    LAYOUT_CFG: settings of the joint layout and staging search with slack at every task pose
        (experiments/beaker_hotplate_layout_search.py).
    STAGING_CFG: speeds, ramps, tolerances and time limits of the scripted staging source (src/staging_source.py).
    EPISODE_CFG: time limits, the 2 s after a success, logging rate and spawn height of the episode runner (src/episode_runner.py).
    ORCH_CFG: the orchestrator's failure handling (src/orchestrator.py): retries, the knocked-over limit.
    LLM_CFG: the Gemini calls of the MPVI pipeline (src/llm_gemini.py): the pinned model name, prompt versions, retry and backoff, cache folder, secrets file.
    SUCCESS_CFG: site, geom and body names and tolerances of the success check (task_beaker_hotplate.check_success()).
Entries marked NEW in the comments of STAGING_CFG were chosen recently and are not yet approved. All numbers are choices for this
simulation, not measurements of the real hardware.

Staging sequence (built in src/staging_source.py from STAGING_CFG): ARMS (both arms) to the home pose at the spawn, in open space, with a clearance check -> PEDESTAL to pedestal_q ->
DRIVE to the approach spot (staging_approach_back_m) with the arms at home -> CREEP_IN to the staging pose -> HANDOFF (the
vision-language-action (VLA) policy takes over the arm from here). The arms stay at home at all times except during manipulation. The base and the arms never move at the same time.

World frame: the bench is centred on the origin (top z = 0.96, x +-2.2, y +-0.8). The robot faces its own
+x. The staging pose is on the +y side of the bench, facing -y (yaw = -90 deg).
"""

import os
import math

from src.safety_filter.config import MARGINS      # the safety filter's margins (1 cm arm vs world, M288); home_min_clearance is computed from them below (M381)

# ----------------------------------------------------------------------------------------------------------
# World-model objects (M869, David 2026-12-21). The one place where the object ids and the scene body names are written. The id is the name the world model gives the
# entry, which the plan, the grounding and OBJECT_SYNONYMS use. The body is the name of the object's body in the MuJoCo model. Code reads these constants and does not write
# the names again. Changing a value here changes the ids and the body lookups (not the scene XML files).
# ----------------------------------------------------------------------------------------------------------
BEAKER_ID = "beaker"          # world-model id of the beaker (models/objects/beaker.xml)
HOTPLATE_ID = "hotplate"      # world-model id of the hotplate (models/objects/hotplate.xml)
BENCH_ID = "bench"            # world-model id of the lab bench (models/scenes/chemistry_lab_beaker_hotplate.xml; its top geom is bench_top)
WORLD_OBJECTS = {
    BEAKER_ID: {"body": "task_beaker"},      # the scene body of the beaker
    HOTPLATE_ID: {"body": "task_hotplate"},  # the scene body of the hotplate
    BENCH_ID: {"body": "bench"},             # the scene body of the bench
}
BEAKER_BODY = WORLD_OBJECTS[BEAKER_ID]["body"]
HOTPLATE_BODY = WORLD_OBJECTS[HOTPLATE_ID]["body"]
HOTPLATE_JOINT = "task_hotplate_free"   # the hotplate's free joint (models/objects/hotplate.xml; a free body since Dec 24, David; its place is this joint's qpos)
BENCH_BODY = WORLD_OBJECTS[BENCH_ID]["body"]

# ----------------------------------------------------------------------------------------------------------
# Scene, objects and poses
# ----------------------------------------------------------------------------------------------------------
TASK_CFG = {
    "scene": "models/scenes/chemistry_lab_beaker_hotplate.xml",  # the scene file the task loads (path from the project root) [row M078]

    # Objects (xy in the world; z comes from the bench top). These equal the defaults in
    # models/objects/*.xml; the values here are the ones applied at load. 20 cm centre to centre; the hotplate is on
    # the robot's right of the beaker (the left arm and shoulder hide the robot's left side from the eagle camera).
    # y = 0.66 puts the 18 cm deep hotplate 5 cm from the bench's front edge (the layout search's rule).
    "beaker_xy": (1.00, 0.66),  # [row M078]
    "hotplate_xy": (0.80, 0.66),  # world x, y of the hotplate's centre, m (20 cm from the beaker along the bench) [row M078]
    "moved_shift_x_m": -0.15,  # m, x shift of the moved layout (the demo video and the moved-layout test): the beaker and the hotplate both move this far along the bench from the places above; the scene itself is not changed [row M267]
    "beaker_settle_clearance": 0.002,      # m, the beaker is dropped from this height above the bench top [row M101 PENDING David: no decision recorded]
    # ASSUMPTION until the real lab bench is measured (design plan 4.1): the bench is open below its top, i.e. only the top and the four legs are collidable (the four frame rails
    # are removed from the model), so the base may drive partly under it. False gives the solid bench (the rails included). A cfg without the key (old recordings) is solid.
    "bench_open": True,  # [row M078]
    "warmup_s": 1.0,                       # start-up as combined_controller.py: arms held at zero while the robot settles, [row M101 PENDING David: no decision recorded]
    "resettle_s": 0.4,                     # then the drooped pose is captured as the resting pose and held [row M101 PENDING David: no decision recorded]

    # Robot spawn on open floor, 2.6 m from the bench edge and facing +y, away from the bench, so DRIVE needs a real
    # turn (about 180 deg) and a real drive (about 2.2 m). It is roughly north of the staging area on purpose: the
    # heading from spawn to staging is -89 deg, so the final in-place turn is only ~1 deg. With a spawn far to the
    # side the final turn is large and sweeps a footprint corner (0.46 m from base_link's origin) into the bench unless
    # the standoff is large, which puts the objects out of reach. Re-run the layout search after moving the spawn: it
    # checks the swept footprint for the configured spawn.
    "spawn_xy": (0.70, 3.40),  # [row M101 PENDING David: no decision recorded]
    "spawn_yaw": math.radians(90.0),  # rad: the robot's heading at the spawn (+y, away from the bench) [row M101 PENDING David: no decision recorded]

    # --- from experiments/beaker_hotplate_layout_search.py (results in data/beaker_hotplate_layout/); re-run it if the
    # --- objects, spawn, pedestal or the grasp orientation constraint change ---
    # STAGING STANCE = FINDER OUTPUT for this scene (not hand-typed; 2026-10-20; `MUJOCO_GL=egl python experiments/home_pose_search.py --finder 1 --tag widest_range`, result
    # data/home_pose_search/search_rank1_widest_range/open_b45_selected.json; design plan 3.4). Scene: the OPEN bench (bench_open), the objects where they are (centres 14 cm from the bench edge),
    # the grasp band 45 to 60 % (BEAKER_CFG["grasp_band"]), heading -90 deg, left arm, the home pose below. It passes every requirement of STANCE_REQUIREMENTS (src/stance_checks.py): home clearance
    # 116 mm (limit 40), a beaker placed on the hotplate 97 mm (40), beaker 0 % and hotplate 0.1 % hidden by the robot in the (old, neck-mounted) eagle image (0 % / 20 %), framing slack 12.7 % [numbers of the old camera: the fixed camera of M153 sees the same points with a smallest margin of 24 %, M166]
    # with both grippers in frame (10 %), and the IK verification (all 12 points solve, the open fingers at least 15 mm from the bench and the hotplate, joint margin 30 deg, xy tolerance at least
    # 7 cm, heading +-8 deg, pedestal +-4.2 cm). The pedestal height is the middle of its passing range 0.10 to 0.21 m (11 cm wide: the finder prefers the widest range). Finder tolerance (distance to the
    # edge of the valid reach region) 7.1 cm; the xy region around it that passes everything is 39 of 49 points of a +-6 cm grid, radius 5.7 cm. Re-run the finder when the scene, the band, the
    # home pose or the robot changes. (History: (0.655, 0.995) pedestal 0.11 for the old placeholder home pose; (0.750, 1.221) pedestal 0.0452 for the old band and the solid bench.)
    "staging_xy": (0.7650, 1.0850),        # base_link origin, m (finder output) [row M079]. Reference stance for tests and map building, not used by the pipeline (the pipeline chooses its stance by the bench region, M175; only with BENCH_STANCE_CFG navigation off does it stay here, M175)
    # Approach spot: the staging pose is under the open bench, so DRIVE (at normal speed, arms at home) ends this far behind it along its heading (0.2063 m: the old staging spot, where the straight
    # arm move was verified at the old stance) and the staging phase CREEP_IN covers the last stretch at creep speed with the clearance and lean checks running every tick. None or 0 = DRIVE
    # goes straight to the staging pose. Not finder output (a staging setting).
    "staging_approach_back_m": 0.2063,  # [row M079]
    "staging_yaw": math.radians(-90.0),    # facing the bench [row M079]. Reference stance for tests and map building, not used by the pipeline (the region's selection uses the same facing)
    "pedestal_q": 0.1550,                  # [reference stance for tests and map building, not used by the pipeline] pedestal_lift command, m of height above the collapsed pedestal (0 = collapsed, 0.418 = raised); the torso is 0.3048 + 0.155 = 0.460 m above the pedestal base (finder output: the middle of the passing range 0.10 to 0.21) [row M079]
    "arm": "left",                         # the arm of the task's scripted grasp poses below (LEGACY: staging now moves both arms to home) [row M101 PENDING David: no decision recorded]

    # --- Home pose ("zombie pose"; 2026-10-20, David: the search's rank 1, chosen over A and ranks 2 and 3; design plan 1 and 3.4): where the staging ARMS phase puts both arms and where the handoff
    # --- happens. PLACEHOLDER until the hardware team gives the real OpenArm home. Both arms in front of the chest, elbows bent 126 deg, forearms forward, the grippers facing forward (6 deg outward) and
    # --- open, the hands 30 cm in front of the torso and 15 cm either side of the centre line, 17 cm below the shoulders. Found by experiments/home_pose_search.py to meet the requirements of
    # --- STANCE_REQUIREMENTS with the most margin (the search's rank 1, rounded to 0.001 deg). The right arm is the mirror image: qR = (-q1, -q2, -q3, q4, -q5, -q6, -q7) (exact to ~1 cm: the model's
    # --- right elbow offset differs by 3 cm). The old home (12.5, 0, 0, 120, 0, 0, 15) deg hid 26.8 % of the hotplate from the eagle camera and had a framing slack of 9.8 %.
    "home_q_left": tuple(math.radians(v) for v in (22.598, -14.709, 15.531, 126.122, -3.746, 27.308, 13.018)),      # rad [row M080]
    "home_q_right": tuple(math.radians(v) for v in (-22.598, 14.709, -15.531, 126.122, 3.746, -27.308, -13.018)),   # rad [row M080]
    "home_variation_rad": (0.0,) * 7,      # per joint (the same for both arms): the home pose is drawn uniformly within +-this around the values above, clipped to [row M101 PENDING David: no decision recorded]
                                           # the joint limits. All zeros = off (the default); the demo generator will set it. The right arm gets its own draw.
    "home_variation_seed": 0,              # seed of that draw (one draw per episode, both arms) [row M101 PENDING David: no decision recorded]
    "view_arms": ("left", "right"),     # the grippers that must be inside the eagle camera's fixed view at the handoff, next to the beaker and the hotplate [row M101 PENDING David: no decision recorded]

    # --- LEGACY (not used by the staging any more; still read by the layout / staging searches, the pose check and the grasp force test source):
    # --- the task-specific ready pose of the left arm, found by the layout search, and the waypoint of its path from the hanging pose.
    "ready_q": (-1.00748, -0.70464, 0.47191, 1.24247, -0.77442, -0.08043, 0.61180),   # that arm's 7 joints, rad (margin 40 deg) [row M101 PENDING David: no decision recorded]
    "ready_tcp": (1.0000, 0.7100, 1.1750), # LEGACY. world xyz of the TCP at ready_q when the base is at the staging pose [row M101 PENDING David: no decision recorded]
    "ready_via_q": (-0.64235, -1.42671, -0.28301, 0.51899, 0.02738, 0.07867, 0.21018),  # waypoint hanging pose -> via -> ready (joint margin 29.7 deg; 16 cm from the bench along the staging path, re-planned with a 12 cm path margin because the arm's servo lag plus base drift used up the earlier 6.5 cm); a straight move hits the bench [row M101 PENDING David: no decision recorded]
    # Left-arm joint solutions of the other task poses (from the layout search; the beaker is held upright for the last two)
    "grasp_q": (-1.07325, -0.36123, 0.79668, 0.53576, -1.02172, 0.19696, 0.19506),        # TCP at beaker mid-height, fingers open (margin 30.7 deg) [row M101 PENDING David: no decision recorded]
    "above_plate_q": (-1.36316, -0.26016, 1.13214, 0.74114, -0.94935, -0.13076, 0.37412), # TCP 10 cm above hotplate_top, beaker held (24.9 deg) [row M101 PENDING David: no decision recorded]
    "setdown_q": (-1.25683, -0.23374, 1.16252, 0.69941, -1.15110, -0.01193, 0.24228),      # beaker bottom 2 mm above the hotplate top, beaker held (23.4 deg) [row M101 PENDING David: no decision recorded]
}

# ----------------------------------------------------------------------------------------------------------
# The beaker and the grip force (src/beaker.py builds the beaker into the model at load time)
# ----------------------------------------------------------------------------------------------------------
BEAKER_CFG = {
    "body": BEAKER_BODY,                 # the body in models/objects/beaker.xml (free joint and the site "beaker_base" at its origin, the bottom centre) [row M102 PENDING David: no decision recorded]
    "outer_diameter": 0.070,               # m. The gripper opens to ~84 mm between the finger pads (7 mm of margin a side) [row M102 PENDING David: no decision recorded]
    "height": 0.100,                       # m [row M102 PENDING David: no decision recorded]
    "wall": 0.002,                         # m, glass wall thickness (also the bottom disk's thickness) [row M102 PENDING David: no decision recorded]
    "n_segments": 48,                      # thin box geoms in the wall ring (48 since 2026-10-26, was 24): a many-sided ring stands in for a round beaker; with 24 the flat 9.2 mm facets touched the finger pads at a facet edge (2.3 mm from the pad tip), with 48 (4.6 mm facets) the contact sits at the pad centre. Diameter, height, wall and mass do not change; the physics costs about 17 % more CPU time per simulated second [rows M081, M191]
    "glass_mass": 0.100,                   # kg, shared by the wall and the bottom by volume (a 250 ml borosilicate beaker of this size) [row M081]
    "liquid_mass": 0.100,                  # kg, a rigid mass inside, low in the beaker (100 g of water fills 29 mm); 0 = an empty beaker. No visuals yet [row M081]
    "liquid_density": 1000.0,              # kg/m^3, gives the height of the liquid column (where its mass sits) [row M102 PENDING David: no decision recorded]
    "rgba": (0.55, 0.85, 0.95, 0.35),      # translucent glass [row M102 PENDING David: no decision recorded]
    "friction": (1.0, 0.005, 0.0001),      # the beaker's own (sliding, torsional, rolling), against the bench and the hotplate: unchanged from the solid beaker [row M102 PENDING David: no decision recorded]
    # Contact of the beaker with the gripper. The finger / palm geoms have priority 1 in the robot model, so their own friction (1.0) wins over
    # the beaker's: setting the beaker's friction would do nothing. Explicit contact pairs set it instead (finger and palm geoms of both hands
    # against every beaker geom); everything else the beaker touches (bench, hotplate) keeps its own friction.
    "contact_friction": (0.4, 0.0012, 0.0001),  # sliding, torsional, rolling: glass on the gripper pads [row M081; torsional changed from 0.005 (unused then: condim 3) to 0.0012 m by M189]
    "pad_condim": 4,                       # contact dimension of the finger pads against the beaker: 4 = sliding friction plus TORSIONAL friction (resistance to twisting about the contact normal); the palm stays at 3. Real rubber pads touch over a small area and resist twisting; with 3 the beaker swung freely about the pinch line. Torsional value 0.0012 m = sliding 0.4 x a 3 mm contact patch radius (an assumption: the real pads' material and friction are unknown) [row M189]
    "contact_solref": (0.005, 1.0),        # the same softness the finger geoms have in the robot model, so only the friction changes [row M102 PENDING David: no decision recorded]
    "contact_solimp": (0.9, 0.95, 0.001, 0.5, 2.0),  # MuJoCo solimp (contact impedance) of the beaker-gripper contact, dimensionless; the same as the finger geoms' own [row M102 PENDING David: no decision recorded]
    "gripper_geoms": ("hand_collision", "left_finger_collision", "right_finger_collision"),   # per hand: "openarm_<side>_" + these [row M102 PENDING David: no decision recorded]
    # Grasp band (David 2026-10-19; design plan 5): side grasps pinch the beaker between these heights, as fractions of its height above the bottom. The lower end is above the empty
    # beaker's centre of mass (43 % of the height; the liquid only lowers it, 30 % with the 100 g liquid setting), so a grip never sits below it, and the upper end stays away from the
    # rim. It was 25 to 60 % until then. The reachability map, the stance finder and the demo generator take their grasp heights from it (5 % steps in the stance checks).
    "grasp_band": (0.45, 0.60),  # [row M082]
}

# Gripper force cap per object, N per finger (the loop's "max_force" of a gripper command, at most robot_specs.ARM_ACTUATOR_SPECS["fingers"]["force_limit"]).
# The policy only ever outputs a finger position; whoever builds the command (the demo generator, later the openpi adapter) looks the force up here.
# 8 N per finger (was 5 N until 2026-10-15). The 5 N grasp had a static safety factor of 2.0 at a glass friction of 0.4 and was marginal (its slip flipped between 2.5 mm and 4.7 mm
# with creep for tiny changes, and it lost the beaker at friction 0.32). The grip force sweep (docs/grip_force_sweep.md: 5 to 9 N, three battery masses, friction 0.4 and 0.32) found 8 N
# the lowest force that holds in all six cases (slip 0.1 to 0.6 mm, no creep): safety factor 3.3 at friction 0.4 and 2.6 at 0.32 (2 x force x friction / the 0.2 kg beaker's weight).
WEIGHT_READING_CFG = {
    # The held object's weight is read where control is handed back (the end of the pick, the end of the place): the arm must be still, and it must be still SOON after the handoff.
    # Measured 2026-10-26: when the arm was still at all, it was already still at the handoff (0.00 s wait); the one late reading (300 g, 5.5 s after the handoff, during the next move) was wrong (-16 g).
    "still_speed_rad_s": 0.005,            # rad/s: the arm is still when every joint is slower than this (the module's own settled speed is 0.02) [row M196, measured in experiments/handoff_weight_measure.py]
    "window_s": 0.30,                      # s: the reading is the mean of the measured joints and the applied torque over this long a still window [row M196]
    "max_wait_s": 1.0,                     # s. How long after the handoff the arm may take to become still. Later than this the answer is "no reading", never a measurement taken later [row M192, approved by David 2026-10-27]
}

GRIP_FORCE_TABLE = {
    "glass_beaker": 8.0,  # N per finger: the gripper force cap for the glass beaker [row M083]
}

# ----------------------------------------------------------------------------------------------------------
# Pouring scene (design plan §4.2, B3), built by src/pour_scene.py (opt in: load_task(pour=POUR_CFG))
# ----------------------------------------------------------------------------------------------------------
POUR_CFG = {
    # Two identical hollow beakers (BEAKER_CFG with no rigid "liquid" mass: the contents are the balls). Which one starts full and how many balls it holds are drawn per demo
    # from `seed` by pour_scene.draw_setup unless set here (None = draw).
    "second_body": "task_beaker_2",  # [row M103 PENDING David: no decision recorded]
    "second_xy": (1.20, 0.66),             # m, 20 cm beyond the first beaker (1.00, 0.66) along the bench, the hotplate on its other side [row M084]
    "full": None,                          # "first" or "second": the beaker that starts with the balls; None = drawn [row M103 PENDING David: no decision recorded]
    "n_balls": None,                       # the number of balls; None = drawn from n_range [row M103 PENDING David: no decision recorded]
    "n_range": (30, 60),  # count: the number of balls is drawn from this range when n_balls is None [row M084]
    "seed": 0,  # integer seed of the per-demo draws (which beaker starts full, the number of balls) [row M103 PENDING David: no decision recorded]
    # The balls: free spheres of glass-bead size. Diameter 11 mm: the beaker's inside is 66 mm wide, so the mouth is 6 balls across (a free flow through an opening needs about 5 to 6
    # diameters or more to avoid arching and jams). 2.5 g each (glass beads' density, 3.6 g/cm^3): 40 of them are the 100 g of the old rigid liquid mass. The ball's friction wins over the
    # glass's (the glass's is 1.0) through the geom priority, so ball on glass, bench and ball on ball slide with 0.3; the contact is soft and damped (solref damping ratio above 1) so the
    # balls hardly bounce.
    "ball_radius": 0.0055,                 # m [row M084]
    "ball_mass": 0.0025,                   # kg [row M084]
    "ball_friction": (0.3, 0.005, 0.0001), # sliding, torsional, rolling [row M084]
    "ball_solref": (0.004, 1.2),  # MuJoCo solref (time constant s, damping ratio) of the ball contacts: soft and damped so the balls hardly bounce [row M084]
    "ball_solimp": (0.9, 0.95, 0.001, 0.5, 2.0),  # MuJoCo solimp (contact impedance) of the ball contacts, dimensionless [row M103 PENDING David: no decision recorded]
    "ball_rgba": (0.95, 0.45, 0.10, 1.0),  # RGBA colour of the balls (0 to 1) [row M103 PENDING David: no decision recorded]
    "layer_gap": 0.9,                      # the starting layers are this fraction of a ball spacing apart (the balls settle in the first second) [row M103 PENDING David: no decision recorded]
}

# ----------------------------------------------------------------------------------------------------------
# Grasp reachability map (design plan §3.1), built by src/reach_map.py with the rules of src/grasp_rules.py
# ----------------------------------------------------------------------------------------------------------
GRASP_MAP_CFG = {
    # The mapped point is the pad centre, the centre of the finger pads' contact patch, and the rule's axes are the hand's approach axis and finger-closing axis. None of these is
    # a setting: src/gripper_geometry.py derives them from the compiled model (the finger joints, the tool point and the finger collision geometry), and grasp_cfg() adds them to this dict
    # as "pad_center_in_tcp", "approach_axis", "closing_axis" (all in the tool point frame) and "finger_open_max". On the imported model (B1c): pad centre (0.0002, 0.0, 0.0025) m (a small
    # patch near the fingertips, 2.5 mm beyond the tool point and on its axis, because the fingers are symmetric about the hand's origin now; the old model's were not), approach +z, closing +y.
    # What counts as a grasp: level and a side grasp. Both the approach axis (hand z) and the finger-closing axis (hand y) within level_deg of horizontal. If the pilot shows
    # the map is too small, David decides whether to loosen it to 10 deg.
    "level_deg": 5.0,  # [row M085]
    # Approach directions: n_bins bins that tile the circle, bin k centred at k * 360 / n_bins deg measured from the robot's forward axis (+x of the torso frame) towards its left
    # (+y), each accepting +-bin_half_deg around its centre.
    "n_bins": 12,  # [row M085]
    "bin_half_deg": 15.0,  # degrees: each approach-direction bin accepts this far either side of its centre (30 degree bins tile the circle) [row M085]
    "joint_margin_deg": 10.0,           # every joint at least this far from both of its limits [row M085]
    # The map: 5 mm voxels in the shoulder frame (the origin of the arm's link0 frame, axes parallel to the torso's: x forward, y left, z up); a 1 cm cube counts only if
    # all 8 of its voxels are reachable.
    "voxel": 0.005,                     # m [row M085]
    "cube": 0.010,                      # m [row M085]
    # Inverse kinematics of one voxel centre (damped least squares with the analytic Jacobian, joint bounds shrunk by the margin).
    "ik_pos_tol": 0.0005,               # m, a voxel centre counts as reached within this [row M104 PENDING David: no decision recorded]
    "ik_max_iter": 40,  # count: iterations at most of the inverse kinematics of one voxel centre [row M104 PENDING David: no decision recorded]
    "ik_damping": 0.02,  # damping term of that inverse kinematics solve (dimensionless, damped least squares) [row M104 PENDING David: no decision recorded]
    "ik_max_step": 0.3,                 # rad, largest joint change of one iteration [row M104 PENDING David: no decision recorded]
    "ik_soft": 0.8,                     # the rule rows push back only past this fraction of the tolerance, so solutions end inside it [row M104 PENDING David: no decision recorded]
    "ik_retries": 5,                    # retries before a voxel is marked unreachable (IK failed, or the pose collides) [row M104 PENDING David: no decision recorded]
    "ik_neighbour_rounds": 3,           # of those, the first rounds start from other reached neighbours' joint angles, the rest from random vectors [row M104 PENDING David: no decision recorded]
    # Flood fill: the quick random sample that gives the convex outer bound and the extra seeds
    "quick_samples": 10_000_000,  # [row M104 PENDING David: no decision recorded]
    "hull_margin": 0.03,                # m, the convex outer bound is grown by this [row M104 PENDING David: no decision recorded]
    "n_seeds": 8,                       # spread-out seed points from the quick sample (plus the home pose point) [row M104 PENDING David: no decision recorded]
    "grid_margin": 0.03,                # m, the voxel grid extends this far beyond the outer bound's box [row M104 PENDING David: no decision recorded]
    "seed": 0,  # integer seed of the map builder's random draws [row M104 PENDING David: no decision recorded]
    # Holes (design plan 3.1 c, revised 2026-10-19): enclosed unreached pockets whose bounding box is at most this wide are filled without any IK test (about one cube); larger ones
    # stay as real holes.
    "hole_fill_max_m": 0.010,  # [row M085]
    "sampler_version": 1,               # bump when the flood fill or the hole rule changes: it is part of the map files' staleness hash [row M104 PENDING David: no decision recorded]
    # Stand-in for the base's stopping error (the real value is a hardware question, design plan §11): the sim's own pose-correction thresholds
    "stop_error_xy": 0.01,              # m [row M085]
    "stop_error_yaw_deg": 1.0,          # deg [row M085]
}

# ----------------------------------------------------------------------------------------------------------
# Layered furniture map and stance finder (design plan §3.4), src/furniture_map.py and src/stance_finder.py
# ----------------------------------------------------------------------------------------------------------
FURNITURE_CFG = {
    "resolution": 0.01,                 # m, cell edge of the floor grids [row M105 PENDING David: no decision recorded]
    "bounds": (-6.0, 6.0, -6.0, 6.0),   # x min, x max, y min, y max of the grid: the room's inside (its walls' inner faces are at +-5.92); everything outside the grid is blocked [row M105 PENDING David: no decision recorded]
    # Two layers, by height above the floor. A piece of furniture is in a layer when its vertical extent overlaps the layer's band. The base layer is what the chassis can hit (the
    # chassis and battery top out at 0.41 m with the base resting at 0.1527 m); the arm layer is what the torso, the pedestal and the arms can hit above that (a table top that
    # the base can drive under is in the arm layer only).
    "base_band": (0.0, 0.43),           # m [row M105 PENDING David: no decision recorded]
    "arm_band": (0.43, 2.0),            # m [row M105 PENDING David: no decision recorded]
    # First approximation of what the arms and torso sweep: obstacles in the arm layer are grown by a disc of this radius around the base origin (the torso column, the pedestal and
    # the arms hanging at the sides reach about 0.2 m from the centre line). The real arm-to-furniture check is the verification step (B2.12).
    "arm_layer_radius": 0.25,           # m, used when the robot has no column function (synthetic tests) [row M105 PENDING David: no decision recorded]
    # Since 2026-10-19 (David) the arm layer is grown by the torso and pedestal column's real horizontal cross-section at the bench top's height (src/stance_finder.column_polygon_fn: the
    # hull of the cross-sections of the torso and the pedestal sections in the band from the bench top's underside to its surface, at the pedestal command of the stance), plus this
    # margin; the arms are not part of it (the IK verification checks them against the bench). Set column_margin to None to go back to the disc.
    "column_margin": 0.02,              # m [row M105 PENDING David: no decision recorded]
    "column_slab": None,                # (z_lo, z_hi) metres above the floor, or None: from the geom "bench_top" [row M105 PENDING David: no decision recorded]
}

STANCE_CFG = {
    "heading_step_deg": 5.0,            # headings searched [row M086]
    "heading_robust_deg": 1.0,          # a stance must also be valid at the heading +- this (the base's stopping error in yaw) [row M086]
    "pedestal_step": 0.04,              # m of height between the pedestal heights searched (the lowest command to the raised limit) [row M106 PENDING David: no decision recorded]
    "window": 1.3,                      # m, the floor window around the task points that is searched (the arm reaches about 0.7 m) [row M106 PENDING David: no decision recorded]
    "nms_distance": 0.10,               # m, ranked stances closer than this (and within nms_heading_deg) to a better one are dropped [row M106 PENDING David: no decision recorded]
    "nms_heading_deg": 15.0,  # degrees: with nms_distance, a ranked stance within this heading difference of a better one is dropped [row M106 PENDING David: no decision recorded]
    "max_stances": 20,  # count: the most stances the finder returns per call [row M106 PENDING David: no decision recorded]
    "score_resolution": 0.01,           # m, the arm rule (design plan §5) rounds each arm's reach score to this, so near-ties go to the left arm [row M086]
    "heading_window_deg": 45.0,         # degrees: the quick search tries the cells whose heading is within this of facing the targets first, all headings only if none passes (R2h; row M138)
}

# The requirements on the robot at a stance with both arms at the home pose (David 2026-10-19: one set for the stance finder, the home pose search and home_pose_test).
STANCE_REQUIREMENTS = {
    "home_min_clearance": None,         # m: every moving arm part stays this far from the bench, the hotplate and every other object. COMPUTED below from settings; DECIDED 20 mm (M381, David 2026-12-02): MARGINS["arm_world_m"] + BENCH_STANCE_CFG["path_in_margin_m"]. Was the fixed 0.040 m (M087)
    "placed_beaker_min_clearance": None,    # m: and from a beaker resting on the hotplate (the home pose must not touch the beaker once it has been set down). COMPUTED below from the same settings as home_min_clearance (M387, David 2026-12-02); was 0.040 m (David 2026-10-19, M087)
    # Camera checks (fixed eagle camera, no neck: design plan 14.1, M153): every target must be INSIDE THE FIXED VIEW with this margin, and not hidden (occlusion below).
    "view_min_margin": 0.10,            # fraction of the image: the beaker's and hotplate's corners and both grippers (tool point, hand, finger tips) are at least this far from every image edge (src/eagle_view.py) [row M087, M153]
    # Occlusion by the pixel-area measure (src/stance_checks.OcclusionMeter): the share of the object's pixels in the eagle camera image that the robot hides.
    # An object counts as visible when at least this share of it is visible in the eagle image (M382, DECIDED by David 2026-12-02; he will revisit it after the data). Was: the robot hides at most 0.05 of the beaker and 0.20 of the hotplate (M087; beaker relaxed from 0.0 for the analytic inverse test, 2026-11-08).
    # Unit: a fraction of the object's pixels. 0.60 visible = at most 40 % hidden, for both objects. The design plan's old "5 %" was out of date; David's decision of 2026-12-14 (item 1c, D5, row M780) keeps 40 %.
    "occlusion_min_visible": 0.60,
    "occlusion_max_hidden": None,       # computed below: 1 - occlusion_min_visible for each object (M382)
    # Anti-aliasing samples of the OCCLUSION MEASURE's label (segmentation) renders only, the eagle camera's renders that OcclusionMeter makes. 0 = off, so every edge pixel holds one geom's id and no
    # blended id appears. Unit: samples per pixel. Why 0: with the model's 4 the carry post's edges carried colour blends that no geom owns (docs/reports/20261214_2225_transit_crash_trace_fixA.md);
    # David decided on 2026-12-14 (item 1c, D5), row M782. The normal camera images keep the model's own setting (4): only the OcclusionMeter's renderers read this value. Changes the beaker's
    # pixel counts by about 8 % and the hotplate's by about 2 %, so occlusion numbers move.
    "occlusion_label_msaa_samples": 0,
}

# ----------------------------------------------------------------------------------------------------------
# Staging pose search (offline), experiments/beaker_hotplate_staging_search.py
# ----------------------------------------------------------------------------------------------------------
SEARCH_CFG = {
    "n_samples": 6_000_000,                # random joint-space samples per arm (uniform within joint limits) [row M107 PENDING David: no decision recorded]
    "seed": 0,  # integer seed of the legacy staging search's random draws [row M107 PENDING David: no decision recorded]
    # Which gripper poses count as "reachable". The grasp is a side pinch at beaker mid-height, so the
    # approach axis (hand +z) must point forward and down, and the fingers must open sideways, not up/down.
    "approach_down_deg": 45.0,             # nominal approach axis: this far below horizontal, towards the bench [row M107 PENDING David: no decision recorded]
    "approach_cone_deg": 45.0,             # allowed angle between the approach axis and the nominal one [row M107 PENDING David: no decision recorded]
    "finger_axis_max_z": 0.5,              # |z of the finger-opening axis (hand y)| <= this (30 deg off horizontal) [row M107 PENDING David: no decision recorded]
    # Candidate grid
    "standoffs": (0.05, 0.08, 0.11, 0.14, 0.18, 0.22),   # m, base front edge to bench edge at the final yaw [row M107 PENDING David: no decision recorded]
    "laterals": tuple(round(0.05 * i, 2) for i in range(-6, 7)),   # m along the bench from the objects' midpoint [row M107 PENDING David: no decision recorded]
    "pedestal_qs": (0.0, 0.0452, 0.1252, 0.2052, 0.2852, 0.3652, 0.418),   # torso heights 0.305 to 0.723 m above the pedestal base (the old list's heights, 0.04 m apart, from the old 0.294 up to its raised 0.75) [row M107 PENDING David: no decision recorded]
    "pedestal_stop_margin": 0.01,          # m, candidates this close to the lowest command (fully collapsed) are skipped [row M107 PENDING David: no decision recorded]
    "min_clearance": 0.05,                 # m, base footprint to bench at the staging pose (the requirement) [row M107 PENDING David: no decision recorded]
    "required_clearance": 0.08,            # m, wanted: footprint to bench at the staging pose (the hard minimum is min_clearance) [row M107 PENDING David: no decision recorded]
    "required_turn_clearance": 0.05,       # m, wanted: swept footprint of the final turn (hard minimum min_turn_clearance) [row M107 PENDING David: no decision recorded]
    "min_turn_clearance": 0.02,            # m, the footprint swept by the final in-place turn (the drive stops short, on the far side) [row M107 PENDING David: no decision recorded]
    "gap_resolution": 0.03,                # m, sampled gaps within this of the best go on to IK (the sample density limits them; IK then gives the exact gap) [row M107 PENDING David: no decision recorded]
    "gap_flag": 0.03,                      # m, report anything above this [row M107 PENDING David: no decision recorded]
    "reach_radius": 0.03,                  # m, neighbour count radius, the tie-break for how deep inside the workspace a target is [row M107 PENDING David: no decision recorded]
    # Ready pose: TCP this far above the beaker top and this far back towards the robot
    "ready_clear_above_top": 0.115,        # m; the fingertips are 15 mm past the TCP, so they end up ~10 cm clear [row M107 PENDING David: no decision recorded]
    "ready_back_off": 0.05,                # m, horizontal, towards the robot ("in front of" the beaker) [row M107 PENDING David: no decision recorded]
    "grasp_height_frac": 0.5,              # grasp point = beaker mid-height [row M107 PENDING David: no decision recorded]
    "place_clear_above_plate": 0.10,       # m, second reach target above hotplate_top [row M107 PENDING David: no decision recorded]
    "finger_open": 0.044,                  # m, fully open (both fingers) [row M107 PENDING David: no decision recorded]
    "path_margin": 0.03,                   # m, the arm path stays this far from the bench, objects and furniture [row M107 PENDING David: no decision recorded]
}

# ----------------------------------------------------------------------------------------------------------
# Joint layout + staging search with slack at every task pose (experiments/beaker_hotplate_layout_search.py)
# ----------------------------------------------------------------------------------------------------------
LAYOUT_CFG = {
    "arm": "left",  # which arm the legacy layout search plans for [row M108 PENDING David: no decision recorded]
    "n_samples": 20_000_000,               # random joint samples of that arm (the usable ones are kept, with their joint margin) [row M108 PENDING David: no decision recorded]
    "seed": 1,  # integer seed of the legacy layout search's random draws [row M108 PENDING David: no decision recorded]
    # Object pair: slid together along the bench (hotplate to the robot's right of the beaker, i.e. smaller world x)
    "spacings": (0.20, 0.25, 0.30),        # m, beaker to hotplate centre [row M108 PENDING David: no decision recorded]
    "bench_edge_margin": 0.05,             # m, objects at least this far from every bench edge; fixes the pair's y [row M108 PENDING David: no decision recorded]
    "pair_xs": (0.6, 0.8, 1.0, 1.2, 1.4),  # beaker x positions tried (reach does not depend on x; furniture and the turn do) [row M108 PENDING David: no decision recorded]
    # Staging pose, relative to the pair: standoff (base front to bench edge), lateral offset from the pair midpoint
    # along the bench, yaw offset from facing the bench, pedestal command
    "standoffs": (0.08, 0.10, 0.12, 0.14, 0.16),  # [row M108 PENDING David: no decision recorded]
    "laterals": tuple(round(0.05 * i, 2) for i in range(-8, 3)),  # m: lateral offsets the legacy layout search tries (-0.40 to +0.10 in 0.05 steps) [row M108 PENDING David: no decision recorded]
    "yaw_offsets_deg": (-20.0, -10.0, 0.0, 10.0, 20.0),  # degrees: yaw offsets from the nominal heading the legacy layout search tries [row M108 PENDING David: no decision recorded]
    "pedestal_qs": (0.0452, 0.1252, 0.2052, 0.2852, 0.3652, 0.418),  # m: pedestal commands the legacy layout search tries [row M108 PENDING David: no decision recorded]
    # Requirements
    "required_clearance": 0.08,            # m, base footprint to bench at the staging pose [row M108 PENDING David: no decision recorded]
    "required_turn_clearance": 0.05,       # m, footprint swept by the final in-place turn [row M108 PENDING David: no decision recorded]
    "min_furniture_clearance": 0.03,       # m [row M108 PENDING David: no decision recorded]
    "required_margin_deg": 10.0,           # every arm joint this far from its limit at every task pose [row M108 PENDING David: no decision recorded]
    "clear_margin": 0.003,                 # m, arm geoms (except the fingers on the beaker) stay this far from everything else [row M108 PENDING David: no decision recorded]
    "path_margin": 0.03,                   # m, the rest -> via -> ready path stays this far from everything [row M108 PENDING David: no decision recorded]
    "holding_finger_q": 0.0368,            # m per finger: gap 70 mm = the beaker diameter (gap = 2 q - 3.6 mm) [row M108 PENDING David: no decision recorded]
    "setdown_clearance": 0.002,            # m, the held beaker's bottom starts this far above the hotplate top [row M108 PENDING David: no decision recorded]
    # Robustness: base perturbed by +-dx, +-dy, +-dyaw (all 8 corners)
    "robust_xy": 0.02,  # [row M108 PENDING David: no decision recorded]
    "robust_yaw_deg": 2.0,  # degrees: the yaw perturbation a candidate of the legacy layout search must survive [row M108 PENDING David: no decision recorded]
    # Search effort
    "reach_radius": 0.015,                 # m, samples within this of a target give the screening margin [row M108 PENDING David: no decision recorded]
    "n_screen_keep": 120,                  # candidates (by screening margin) that get the exact IK [row M108 PENDING David: no decision recorded]
    "n_seeds": 100,  # count: random inverse-kinematics seeds per pose in the legacy layout search [row M108 PENDING David: no decision recorded]
}

# ----------------------------------------------------------------------------------------------------------
# Scripted staging (src/staging_source.py): spawn -> ARMS -> PEDESTAL -> DRIVE -> CREEP_IN -> DONE (= HANDOFF)
# ----------------------------------------------------------------------------------------------------------
STAGING_CFG = {
    # DRIVE: turn in place toward the staging xy, drive straight, turn to the staging yaw (ground-truth base pose).
    # Gentle starts: the base's yaw drifts when it starts to move (the arms swing), so the acceleration is slow.
    "drive_max_lin_vel": 0.3,              # m/s [row M109 PENDING David: no decision recorded]
    "drive_lin_accel": 0.1,                # m/s^2 [row M109 PENDING David: no decision recorded]
    "drive_lin_decel": 0.15,               # m/s^2 [row M109 PENDING David: no decision recorded]
    "drive_max_ang_vel": 0.4,              # rad/s [row M109 PENDING David: no decision recorded]
    "drive_ang_accel": 0.2,                # rad/s^2 [row M109 PENDING David: no decision recorded]
    "drive_ang_decel": 0.2,                # rad/s^2 [row M109 PENDING David: no decision recorded]
    "drive_pos_tol": 0.01,                 # m, arrival tolerance (never loosened: a miss is reported) [row M109 PENDING David: no decision recorded]
    "drive_yaw_tol": math.radians(0.5),    # rad (was 1.0 before the base lean fix; also the yaw trigger of the base pose corrections) [row M109 PENDING David: no decision recorded]
    "drive_creep_lin": 0.02,               # m/s, lowest speed while still outside the tolerance (so the base converges) [row M109 PENDING David: no decision recorded]
    "drive_creep_ang": 0.03,               # rad/s [row M109 PENDING David: no decision recorded]
    "drive_turn_first_tol": math.radians(2.0),   # the turn toward the goal ends within this; the drive steers the rest [row M109 PENDING David: no decision recorded]
    "drive_steer_gain": 1.0,               # 1/s, heading error -> yaw rate while driving [row M109 PENDING David: no decision recorded]
    "drive_cross_track_gain": 1.5,         # 1/s: heading aimed at the line, further along it the further off the line (Stanley) [row M109 PENDING David: no decision recorded]
    "drive_steer_max": 0.1,                # rad/s [row M109 PENDING David: no decision recorded]
    "drive_settle_s": 0.3,                 # the arrival must hold this long with the base at rest [row M109 PENDING David: no decision recorded]
    "drive_max_reapproach": 3,             # corrective re-approaches before DRIVE gives up (-> the episode is STAGING_FAILED) [row M109 PENDING David: no decision recorded]
    "drive_timeout": 120.0,                # s [row M109 PENDING David: no decision recorded]
    # Staging order since 2026-10-19 (David): the arms stay at home at all times except during manipulation, so ARMS and PEDESTAL come first, at the spawn in open space, then DRIVE
    # and CREEP_IN with the arms out. The pose corrections after the pedestal and arm moves that used to be here are gone (nothing moves the base after the drive any more).
    "correction_aim_frac": 0.5,            # the creep goes to within this fraction of the tolerance (aim for the centre, not the edge) [row M109 PENDING David: no decision recorded]
    "correction_arms_max_yaw": math.radians(2.0),   # rad: the largest yaw error the creep controller turns away before it moves (2 deg = the layout search's verified base-perturbation range) [row M109 PENDING David: no decision recorded]
    "correction_arms_min_base_clearance": 0.05,     # m: base to anything in the scene, checked every few ticks while driving (DRIVE and CREEP_IN) [row M109 PENDING David: no decision recorded]
    "correction_arms_min_arm_clearance": 0.03,      # m: the arms (forearms and hands included) to anything in the scene, same check [row M109 PENDING David: no decision recorded]
    "arms_open_space_min_clearance": 0.10,          # m: the arms raising to home at the spawn must stay this far from everything (checked along the whole path before the first move, then every few ticks) [row M109 PENDING David: no decision recorded]
    "drive_max_lean_deg": 1.0,                      # deg: the base's tilt while it drives with the arms out (the pedestal lift test's bound, experiments/pedestal_lift_test.py); above it the staging fails [row M109 PENDING David: no decision recorded]
    "watch_every_ticks": 5,                         # the clearance monitor runs every this many control ticks [row M109 PENDING David: no decision recorded]
    # CREEP_IN (only with TASK_CFG["staging_approach_back_m"]): from the approach spot to the staging pose with the arms at home, at creep speed, same clearance minimums as above
    "creep_in_max_pos": 0.35,              # m: the largest along-heading travel (the arms-first spot is 0.21 m behind the staging pose) [row M109 PENDING David: no decision recorded]
    "creep_in_timeout": 90.0,              # s (0.21 m at the creep speed of 0.02 m/s takes about 11 s plus the ramps) [row M109 PENDING David: no decision recorded]
    "creep_in_trace_mm": 10.0,             # mm of travel between the clearance samples kept in the correction record's "trace" [row M109 PENDING David: no decision recorded]
    # PEDESTAL
    "pedestal_speed": 0.10,                # m/s of command change (the lift's jog speed; the command is now the height, so this moves the torso as fast as the old 0.05 m/s of stage travel) [row M109 PENDING David: no decision recorded]
    "pedestal_tol": 0.006,                 # m (the old 0.003 m of stage travel) [row M109 PENDING David: no decision recorded]
    "pedestal_settle_vel": 0.004,          # m/s (the old 0.002 m/s of stage travel) [row M109 PENDING David: no decision recorded]
    "pedestal_settle_s": 0.3,  # s: the pedestal speed must stay below pedestal_settle_vel this long before the PEDESTAL phase ends [row M109 PENDING David: no decision recorded]
    "pedestal_timeout": 30.0,  # s: the PEDESTAL phase fails after this long (operator time not counted) [row M109 PENDING David: no decision recorded]
    # ARMS: minimum-jerk move along rest -> ready_via_q -> ready_q (joint-space arc length), gripper opening on the way
    "arms_move_s": 10.0,                   # s; was 6: at 6 s the servos lagged the path by up to 6 deg and the fingers grazed the bench top [row M109 PENDING David: no decision recorded]
    "gripper_max_speed": 0.05,             # m/s of finger travel: snap-back limit on the gripper target after a hand-back (staging itself peaks at ~0.008) [row M109 PENDING David: no decision recorded]
    "arm_max_speed": 1.0,                  # rad/s per joint: snap-back limit on the arm targets (staging itself peaks at 0.52 rad/s). NEW value, to be approved [row M109 PENDING David: no decision recorded]
    "arms_tol": 0.03,                      # rad, every joint [row M109 PENDING David: no decision recorded]
    "arms_settle_vel": 0.02,               # rad/s [row M109 PENDING David: no decision recorded]
    "arms_settle_s": 0.3,  # s: the arm joint speeds must stay below arms_settle_vel this long before the ARMS phase ends [row M109 PENDING David: no decision recorded]
    "start_timeout": 200.0,      # s: the START phase (the remembered start's turn, or the full procedure after a fallback) fails after this long (NAV-10; PROVISIONAL)
    "relocate_timeout": 200.0,   # s: the RELOCATE phase (stop, then the full self-orientation after a lost-again) fails after this long (NAV-10; PROVISIONAL)
    "arms_timeout": 30.0,  # s: the ARMS phase fails after this long (operator time not counted) [row M109 PENDING David: no decision recorded]
    "finger_open": 0.044,                  # m [row M098]
}

# ----------------------------------------------------------------------------------------------------------
# Episode runner (src/episode_runner.py)
# ----------------------------------------------------------------------------------------------------------
EPISODE_CFG = {
    "timeout_after_handoff": 60.0,         # s of sim time under AUTO control after HANDOFF with no success -> outcome TIMEOUT (paused while the operator has control) [row M110 PENDING David: no decision recorded]
    "operator_timeout": 300.0,             # s of sim time under operator (teleop) control with no success -> outcome TIMEOUT (also the budget of a teleop-start episode) [row M110 PENDING David: no decision recorded]
    "success_linger_s": 2.0,               # s the episode runs on after the success check passes (the face smiles), then stops [row M110 PENDING David: no decision recorded]
    "log_hz": 10.0,                        # state / command log, written on the first tick of every 1/log_hz s of sim time [row M110 PENDING David: no decision recorded]
    "exclusive": True,                     # one subsystem moves at a time; off by default elsewhere [row M110 PENDING David: no decision recorded]
    "spawn_z": 0.22,                       # m, height the base is dropped from at spawn (it settles onto its wheels) [row M110 PENDING David: no decision recorded]
}

# ----------------------------------------------------------------------------------------------------------
# The scripted pick and place of the MPVI skeleton (src/mink_arm.py, src/mpvi_skills.py)
# ----------------------------------------------------------------------------------------------------------
MINK_CFG = {
    "solver": "daqp",  # name of the quadratic-programming solver mink uses [row M088]
    "damping": 1e-3,                       # solve_ik's Levenberg-Marquardt term [row M088]
    "position_cost": 1.0, "orientation_cost": 0.5,   # the frame task on the pad centre [row M088] [row M111 PENDING David: no decision recorded]
    "posture_cost": 0.01,                  # toward the home pose, on the arm's 7 joints only (it picks the elbow, the 7th degree of freedom) [row M088]
    "joint_margin_rad": math.radians(10.0),          # stay this far from every joint limit (the map's rule) [row M088]
    "max_joint_speed": 0.5,                # rad/s, the real bridge's joint speed limit (the bridge itself is LATER); the plan's speeds stay below it [row M111 PENDING David: no decision recorded]
    "uniform_speed_scaling": False,        # False (default, as before): the speed limit is mink's per-joint velocity constraint, so a joint that reaches max_joint_speed is held there while the others go on (the direction of the joint velocity changes). True (David 2026-10-28, a measurement, item 1(f)): no per-joint constraint in the solver; after it returns, the whole 7-joint velocity is multiplied by min(1, max_joint_speed / its largest joint speed), so the fastest joint is at most at the limit and the direction is kept (the phase-start cap of the pick and place skills is scaled the same way); no decisions-log row yet
    "collision_gain": 0.85, "detect_distance": 0.05,  # dimensionless gain (0 to 1) of mink's collision-avoidance constraint; and m: the distance at which a pair of geoms starts to be considered [row M088] [row M111 PENDING David: no decision recorded]
    "min_distance": {"furniture": 0.008, "right_arm": 0.040},   # m: the left arm's links 3 to 7, hand and fingers against the bench and hotplate, and against the right arm [row M088]
}

# The weighing at the controller's own lift (DECIDED by David, 2026-12-01; decisions-log M369; src/lift_weigh.py). Replaces the lift-off weighing
# of PICK_PLACE_CFG's liftoff_* keys (removed with it, M369). Units: seconds (s), metres (m), kilograms (kg).
LIFT_WEIGH_CFG = {
    "zero_window_s": 0.2,        # s: the hand-empty load is the mean of the last this many seconds before the gripper closes [M369]
    "lift_trigger_m": 0.02,      # m: the weighing starts once the measured pad is this far above the height where the grip began [M369]
    "still_dwell_s": 0.2,        # s: the slow-motion (validity) flag must show the arm still this long before the reading starts [M369]
    "read_window_s": 0.3,        # s: the load is averaged over this long once the arm is still [M369]
    "still_timeout_s": 2.0,      # s: the arm must be still this soon after the trigger, or there is no reading [M369]
    "min_kg": 0.02,              # kg: a reading below this is not believed: a warning, no weight support [M369]
    "max_kg": 1.0,               # kg: a reading above this is not believed: a warning, no weight support [M369]
}

PICK_PLACE_CFG = {
    "grasp_height_frac": 0.525,            # pad centre height on the beaker, fraction of its height (the middle of BEAKER_CFG["grasp_band"]) [row M089]
    "standoff_m": 0.12,                    # the descent is this far back from the beaker (or the set-down point) along the approach direction [row M089]
    "retreat_m": 0.05,                     # after the release the hand backs out this far along the approach direction (clears the beaker: 23 mm for the open fingers plus their half length), then goes home diagonally; [row M112 PENDING David: no decision recorded]
                                           # a full standoff runs the left hand into the right hand at home (first run: stopped at 39.9 mm, the 40 mm limit)
    "clearance_m": 0.20,                   # pad centre height above the surface the target sits on for the 'over' waypoints (design plan 3.3); if unreachable: ~0.12, recorded [row M089]
    "carry_gap_m": 0.04,                   # the held beaker's bottom passes this far above the hotplate top [row M112 PENDING David: no decision recorded]
    "setdown_gap_m": 0.002,                # the beaker's bottom is this far above the plate when the gripper opens [row M112 PENDING David: no decision recorded]
    "back_lift_m": 0.10,                   # m [SF-87, Phase H fix 1, David's decision: lift first]: after the release the pad goes straight up this far (the wrist clears the hotplate and bench) before the level retreat of BACK; the BACK run of Phase G dipped the wrist into the hotplate. 0.10 m is PROVISIONAL (David, 2026-11-25: kept; revisit with place timing; the LIFT adds at least about 2.5 s per place at the slow speed, not measured)
    "speed_m_s": 0.12, "slow_speed_m_s": 0.04,       # pad centre speed in transit, and for the descent, the move in and the set-down [row M112 PENDING David: no decision recorded]
    "turn_rad_s": 0.5,                     # orientation speed limit of a waypoint move [row M112 PENDING David: no decision recorded]
    "joint_limited_duration": True,        # a waypoint move lasts at least min_jerk_peak_factor * (the arc length of its farthest-travelling joint along a dry-run IK of the path) / MINK_CFG["max_joint_speed"], so the reference never outruns the joints; False = the old distance / speed time only [row M194]
    "arc_points": 20,                      # the dry run solves the IK at this many equal steps along the straight-line path (plus its start): the joint arc length is the sum of the changes between them [row M194]
    "min_jerk_peak_factor": 2.0,           # the minimum-jerk speed profile peaks at 1.875 times its average speed (maximum of 30 u^2 (1 - u)^2); 2.0 adds about 6 % headroom for the mink solver's response, which exceeds that theoretical peak (David, 2026-10-27) [row M194]
    "restart_from_commanded": False,       # True: a new skill starts its command from the ctrl applied on the previous tick (not the measured joints) and a waypoint move's reference starts at the pad pose of the last command less the sag correction (not the measured pad pose) (David 2026-10-28). MEASURED WORSE (report 20261028_*_restart_from_commanded.md: the hand rises 140 mm and the beaker tilts 21 degrees in PLACE OVER), so it is OFF until David decides; no decisions-log row M195 yet
    "phase_start_ramp_s": 0.5625,             # s: for this long after every phase of the pick and place skills starts (and not later) the commanded speed of each arm joint is the solver's speed times the minimum-jerk curve (10 u^3 - 15 u^4 + 6 u^5), u = time since the phase start / this value, so the velocity, acceleration and jerk start from zero and reach the solver's speed with no jump (blend, M198; before M198 it was a cap at MINK_CFG["max_joint_speed"] times that curve); 0 turns the ramp off. 1.0 s (David 2026-10-28) spreads the catch-up; set back to 0.5625 s on 2026-10-29 (row M199: 1.0 s fails the place step with compensation on), so the 0.9375 rad/s^2 figure below is for 1.0 s only of any gap left after the held-object compensation (M196) over more time: the envelope's peak acceleration is 1.875 * 0.5 / 1.0 = 0.9375 rad/s^2 (was 1.667 at 0.5625 s) [row M195]
    "held_mass_ramp_s": 1.0,               # s: the held object's mass ramps in (at the handoff weighing) and out (at the end of the place's DOWN, and before the gripper opens) over this time, on the minimum-jerk curve (src/rate_limit.min_jerk); 1.0 s is David's choice (a smooth ramp, not a step; the 0.58 s ringing period is to be checked against it once built) [row M218]
    "skill_start_ramp": True,              # True: at the start of a pick or place skill, where arm.reset snaps the command to the measured joints (up to 0.1 rad from the last command; 0.53 rad/s in one tick at the carry boundary), the same ramp runs from the last command instead of the snap; False: the snap [row M195]
    # "phase_start_max_accel_rad_s2": 0.5 / 0.3 = 1.667 rad/s^2, the old linear ramp's acceleration (David 2026-10-28), kept for reference: the minimum-jerk envelope's peak acceleration was this at ramp 0.5625 s and is 0.9375 at 1.0 s [row M195]
    "min_move_s": 1.0,  # s: the shortest duration of a waypoint move [row M112 PENDING David: no decision recorded]
    "blend_radius_m": 0.020,               # m: within this distance of a move's waypoint (at the end of its time law) the next move starts at once, at the pad's current speed, instead of stopping; only between two moves of one skill (the last move before a gripper step keeps the strict stop). 0 turns it off (David 2026-10-29: "at 20 mm we can start blending into the next movement starting at current speed") [row M200]
    "stall_speed_m_s": 0.002, "stall_dwell_s": 0.3,  # m/s and s: the fingers count as stopped when slower than 0.002 m/s for 0.3 s; chosen so the gripper event fires once the grip has settled and the image is not taken mid-motion (row M020) [row M020]
    "stop_tol_transit_m": 0.015,                     # DECIDED (M360, David 2026-12-02): m, the open-air moves (transit: pick OVER, LIFT, BACK, HOME, UP; place OVER, BACK, HOME) that have stopped this close to their waypoint are accepted (src/move_rules.py)
    "stop_tol_pick_m": 0.005,                        # DECIDED (M360, David 2026-12-02): m, the precise moves (pick DOWN, IN) that have stopped this close to their waypoint are accepted (src/move_rules.py)
    "stop_dwell_s": 0.5,                             # DECIDED (M360, David 2026-12-02): s, the hand must have stopped this long before a stop tolerance applies
    # (The blocked and landing cues below stay PROPOSAL (M360); David's 2026-12-02 decision covers the stop tolerances, the dwell, the stall time and the blend radius only.)
    "landing_block_speed_m_s": 0.002,                # PROPOSAL (M360): m/s, the blocked cue: the measured hand moves slower than this; decision for David
    "landing_block_gap_m": 0.003,                    # PROPOSAL (M360): m, the blocked cue: the measured hand is this far above the commanded hand; decision for David
    "landing_block_dwell_s": 0.2,                    # PROPOSAL (M360): s, the blocked cue holds this long; decision for David
    "hand_stall_speed_m_s": 0.002,                   # DECIDED (M358, David 2026-12-02): m/s, the hand counts as stopped when it moves slower than this (the stop test of the real run and the trial run)
    "hand_stall_dwell_s": 2.0,                       # DECIDED (M358 via M360, David 2026-12-02): s, a move that has been stopped this long outside its stop tolerance is a STALL (the recovery runs)
    "held_load_valid_window_s": 0.1,                 # s, M362 (revised 2026-12-01, David's request: smooth over 0.1 s): the window over which the joint speed and acceleration of the record flag held_load_valid are averaged (from the measured joint angles only). Unit s. Value from David's request.
    "held_load_valid_speed_rad_s": 0.25,             # DECIDED (M362, David, 2026-12-01): rad/s, the largest joint speed (0.1 s average) above which the held-load estimate is invalid for that arm. Chosen over 0.30 because wrongly trusting a fast move is worse than losing some of the slow place creep; unit rad/s.
    "held_load_valid_acc_rad_s2": 1.5,               # DECIDED (M362, David, 2026-12-01): rad/s^2, likewise for the largest joint acceleration (0.1 s average). Chosen over 2.0 for the same reason as the speed.
    "landing_load_cue": True,                        # TEST ONLY (2026-11-30, landing_cue_test): False disables the load cue so the blocked cue lands alone; production keeps True
    "landing_blocked_cue": True,                     # TEST ONLY (same): False disables the blocked cue so the load cue lands alone; production keeps True
    "landing_ramp_out_s": 0.3,                       # s, the held-mass ramp-out that starts at landing (M363): PROPOSAL 0.3 s, adopted 2026-11-30 because the hand moved at most 0.6 mm during the ramp and the beaker stayed upright in all six runs (the 6-11 mm release drop is the same at 1.0 s; see the report); the other ramps keep held_mass_ramp_s (1.0)
    "place_floor_m": 0.015,                          # PROPOSAL (2026-11-30, landing-based place, M357): m, the place DOWN may go this far below its target before it gives up (the floor); decision for David
    "landing_drop_frac": 0.70,                       # PROPOSAL (M357): the place is landed when the live held load has dropped by this fraction of the weighed load; decision for David
    "landing_dwell_s": 0.2,                          # PROPOSAL (M357): s, the drop must hold this long; decision for David
    "place_creep_m_s": 0.04,                         # PROPOSAL (M357): m/s, the descent speed below the target (the slow move speed); decision for David
    "recovery_contact_margin_m": 0.01,               # m: after a failed place DOWN, the beaker counts as resting on the hotplate when its bottom is within this of the plate's top face; then the gripper opens before the retract (2026-11-30, David approved the behaviour; this 10 mm margin is my proposal, not decided: M356)
    "tol_m": 0.003, "tol_rad": math.radians(2.0),    # a waypoint is reached within these (measured pad pose) and settled [row M112 PENDING David: no decision recorded]
    "settle_speed_rad_s": 0.02, "settle_dwell_s": 0.2,  # rad/s and s: a waypoint counts as settled when the arm's joints are slower than the speed for the dwell time [row M112 PENDING David: no decision recorded]
    "sag_gain_per_s": 3.0, "sag_max_m": 0.04, "sag_max_rad": 0.1,   # the simple sag correction: integral gain on the measured pad pose error (1/s; 3.0 is the original value of the existing sag on run, back on by row M225; it replaces M215's 0; 0 would be off) and its limits in m and rad (0.04 m, 0.1 rad) [row M112 PENDING David: no decision recorded for the limits]
    "timeout_factor": 3.0, "timeout_extra_s": 6.0,    # a waypoint move times out after factor * its planned time + extra [row M112 PENDING David: no decision recorded]
    "close_min_s": 1.0, "close_timeout_s": 5.0, "open_timeout_s": 4.0,  # s: the gripper's closing is not judged before close_min_s; it fails after close_timeout_s (closing) or open_timeout_s (opening) without stopping [row M020] [row M112 PENDING David: no decision recorded]
    "held_travel_range_m": (0.003, 0.040),            # m: finger travel at the stall must lie in this range: under 3 mm is "closed on nothing" (no event, a module error), over 40 mm is "did not close"; the 3 mm is the "stopped short of fully closed" margin (row M020) [row M020]
    "open_reached_margin_m": 0.003,        # m: the open event needs the fingers within 3 mm of the open travel, not only at rest; the same margin the sim oracle uses for "gripper open" (row M020) [row M020]
    "drop_margin_m": 0.003, "drop_dwell_s": 0.05,     # m and s: the drop monitor reports "dropped" when the finger opening stays more than 3 mm below the opening measured at the grasp for 0.05 s (about 7 control ticks, so one noisy tick does not fire it); 3 mm is well above the 1 mm noise of a held grasp (rows M025, M044) [row M044]
    "drop_monitor_decides": True,           # True: a "dropped" report fails the current step and starts the retry path (David, 2026-10-21: with the VLM checker there is no scripted stand-in check; row M044); False: it only logs [row M044]

    "episode_timeout_s": 180.0,  # s: the sim-time budget of a pipeline episode after the handoff (replaces the task's own timeout) [row M112 PENDING David: no decision recorded]
    "angles_from_true_pose": True,   # on/off: True = the stand-in's approach angles are checked again at the robot's TRUE pose at the first manipulation step (src/true_pose_angles.py); False = the lists the stance selection checked at the planned stance. Why: David, 2026-12-28: the stand-in carries no localizer error. [row M1084]
}

# ----------------------------------------------------------------------------------------------------------
# The command bridge's limits (design plan section 1; src/control_loop.py; built 2026-10-27, row M193)
# ----------------------------------------------------------------------------------------------------------
# The real arms' commands go through a bridge (mobile_bimanual_ros2) that limits what a source may ask. Every number below is the real bridge's, decided by David 2026-10-18 and 2026-10-20
# (design plan section 1); the decisions log row M193 records the decision and the build. The limits apply to the 14 arm joints only, never to the grippers or the pedestal. A loop
# turns the bridge on with cfg["command_bridge"] = {"enabled": True} (entries of this block can be overridden the same way); the default is OFF, so the keyboard, teleop and staging runs
# and the baselines are unchanged. It is meant to be ON for the scripted task (D3) and for anything that records training data or runs a policy.
COMMAND_BRIDGE_CFG = {
    "enabled": True,                       # True: the arm targets of every source go through the bridge; False: they go straight to the arm targets as before. Default on from David's request, 2026-10-29 [row M193]
    "rate_hz": 50.0,                       # Hz: how often the bridge takes a command (every 3rd tick of the 150 Hz loop); between two updates the loop's "interpolate" target mode ramps the arm targets, as the real controller's interpolation does [row M193]
    "max_joint_velocity_rad_s": 0.5,       # rad/s: the speed limit of the bridge's one uniform shrink: a move is scaled so that no joint moves more than 0.5 / 50 = 0.01 rad per update (stage 3, David d0bc 2026-11-24; the shrink replaces the per-joint clip) [row M193]
    "max_target_step_rad": 0.25,           # rad: the step-size limit of the uniform shrink: a move is scaled so that no joint's move is more than this (stage 3; replaces the rejection of a target more than this away) [row M193]
    "max_tracking_error_rad": 0.25,        # rad: while any arm joint's command is more than this from its measured position, the bridge stops forwarding commands (the command stays where it is) until the arm catches up [row M193]
}

# ----------------------------------------------------------------------------------------------------------
# Success check: check_success(model, data, cfg=SUCCESS_CFG)
# ----------------------------------------------------------------------------------------------------------
SUCCESS_CFG = {
    "beaker_site": "beaker_base",  # name of the model site at the beaker's bottom centre [row M113 PENDING David: no decision recorded]
    "hotplate_site": "hotplate_top",  # name of the model site at the hotplate's top [row M113 PENDING David: no decision recorded]
    "hotplate_plate_geom": "task_hotplate_top_plate",   # its half extents are the top footprint [row M113 PENDING David: no decision recorded]
    "beaker_body": BEAKER_BODY,  # name of the beaker's body in the model [row M113 PENDING David: no decision recorded]
    "footprint_margin": 0.01,              # m, beaker_base must be inside the top footprint minus this [row M113 PENDING David: no decision recorded]
    "height_tol": 0.005,                   # m, |beaker_base z - hotplate_top z| [row M113 PENDING David: no decision recorded]
    "upright_max_deg": 15.0,               # beaker local z against world z [row M113 PENDING David: no decision recorded]
    "speed_max": 0.01,                     # m/s [row M113 PENDING David: no decision recorded]
}


# The Gemini calls of the MPVI pipeline (design plan 8; src/llm_gemini.py, src/mpvi_planner.py, src/mpvi_postprocess.py).
LLM_CFG = {
    "model": "gemini-3.8-flash",           # the exact model name, pinned here (a change of model changes every cache key). gemini-2.5-flash, the paper's, is refused for new API users (404, 2026-10-20); 3.8 is what the API itself suggests [row M010]
    "temperature": 0.0,  # sampling temperature of every Gemini call (0 = as deterministic as the model allows) [row M114 PENDING David: no decision recorded]
    "thinking_budget": 0,                  # tokens for the model's own thinking; 0 = off (the plan and the labels are short and fixed-schema, and the free tier is small) [row M090]
    "planner_prompt_version": "planner-appendix-d-v1",    # the paper's Task Planning Prompt (src/mpvi_prompts.py); bump when the text changes: the cache key includes it [row M002]
    "vlm_prompt_version": "vlm-check-appendix-d-v1",      # the paper's VLM Completion Checking Prompt (the completion checker, next step) [row M002]
    "vlm_cameras": {"gripper_closed": "eagle_cam", "gripper_opened": "eagle_cam"},   # which camera the VLM sees at each gripper event ("wrist_cam" would be the gripper's own); the eagle camera for both, because the wrist view at the grip is filled by the beaker and gave a false NO, and Appendix C.4 says the checker gets the head camera; provisional (row M016) [row M016]
    "mode": "cache_only",                  # "cache_only": a cache miss is an error, the API is never called (tests, replays); "cache_or_live": read the cache, call on a miss and store; [row M090]
                                           # "live": always call and store the reply (the cache is bypassed for reading)
    "cache_dir": "experiments/llm_cache",  # committed: the stored replies the tests replay [row M090]
    "max_retries": 6,                      # retries after the first try, on rate limits (429) and server errors (500, 503, 504) and network errors [row M114 PENDING David: no decision recorded]
    "backoff_base_s": 4.0,                 # wait base * 2**retry (plus up to 1 s of jitter), at least the server's own "retry in" hint, at most backoff_max_s [row M114 PENDING David: no decision recorded]
    "backoff_max_s": 65.0,  # s: the longest wait between two retries of a Gemini call [row M114 PENDING David: no decision recorded]
    "timeout_s": 60.0,                     # per request [row M114 PENDING David: no decision recorded]
    "secrets_file": "~/.config/openarm-tracer-sim/secrets.env",   # holds GEMINI_API_KEY=...; read when the environment variable is not set; never in the repository [row M114 PENDING David: no decision recorded]
}

# Grounding, layers 2 and 3 (src/grounding.py, src/grounding_encoder.py; row M868; full catalogue and search fallback decided 2026-12-21). When an operator phrase matches no object by its names,
# a sentence-transformer encoder scores the phrase against a prototype per object HERE (the whole catalogue, found or not): the mean of the encoder vectors of the object's name and the words
# below. A match to an object not yet in the world model is searched for; a phrase below the threshold against everything is searched for as it is; the operator is asked only after that.
# Keys are the world-model ids in WORLD_OBJECTS (above), not MuJoCo body names: the scene body of each is WORLD_OBJECTS[id]["body"] (M869, decided by David, Dec 21).
# OBJECT_SYNONYMS (this dict) holds, per object, the words an operator may use for it. To add an object: use its world-model id as the key (the id the world model gives the entry, e.g. "bench"),
# list lower-case words or phrases with no articles, and it is matched from the next start (the prototypes are rebuilt when the set of objects changes). An object with no entry here
# is matched by its name alone. Words here also tag a wrong-kind acceptance in the log (a phrase listed for another object). Source: the synonym test (tests/synonym/data/known_synonyms.txt
# on the synonym-test branch, 63 entries: 15 synonyms and 6 misspellings or spelling variants per kind; the kind "bench_top" is written here as the world-model id "bench"). [row M868]
OBJECT_SYNONYMS = {
    BEAKER_ID: [
        "glass",
        "vial",
        "test tube",
        "flask",
        "glass cylinder",
        "measuring cylinder",
        "graduated cylinder",
        "lab glass",
        "glassware",
        "the glass thing",
        "glass container",
        "pyrex",
        "liquid container",
        "sample glass",
        "chemistry glass",
        "beker",
        "beeker",
        "beaker's",
        "beakers",
        "beacker",
        "bekar",
    ],
    HOTPLATE_ID: [
        "heater",
        "burner",
        "stove",
        "cooktop",
        "heating plate",
        "stirrer plate",
        "magnetic stirrer",
        "heating element",
        "electric burner",
        "the hot thing",
        "warmer",
        "induction plate",
        "cooking plate",
        "lab stove",
        "heat source",
        "hot plate",
        "hotplate's",
        "hot-plate",
        "hotplates",
        "hotpate",
        "hot plat",
    ],
    BENCH_ID: [
        "bench",
        "table",
        "workbench",
        "lab bench",
        "counter",
        "countertop",
        "work surface",
        "tabletop",
        "desk",
        "worktop",
        "lab table",
        "the surface",
        "work table",
        "the flat surface",
        "lab counter",
        "bench top",
        "bench-top",
        "benchtop",
        "table top",
        "tabel",
        "benche",
    ],
}

# The encoder and the threshold. "threshold": cosine similarity (0 to 1) the best prototype must reach for the object to be accepted without asking; below it the operator is asked.
# Threshold 0.30 with no gap. Decided Dec 21. A phrase scoring above 0.30 for the best catalogue object is accepted. Below 0.30, the robot searches for the phrase, then asks the operator.
# 0.30 is the candidate from the prototype experiment (tests/synonym/results/prototype_report.md): zero unknown words wrongly accepted at this value and the gap set to zero (no gap or margin
# rule). The fresh check (tests/synonym/results/fresh_check.md) showed 2 of 25 accepted to the known kinds at a gap of 0.26. Final for now (David, Dec 21). [row M868]
# "model_dir": the folder of the pinned encoder, all-MiniLM-L6-v2 at commit 1110a243fdf4706b3f48f1d95db1a4f5529b4d41 (model.safetensors sha256 53aa51172d142c89d9012cce15ae4d6cc0ca6895895114379cacb4fab128d9db),
# downloaded by hand (not by the code: the code runs offline). The encoder runs on the CPU and is loaded once, on the first layer-2 match of the process (the package sentence-transformers is
# imported only then). "enabled": False turns layer 2 off, so grounding is exact match and the operator as before. [row M868]
GROUNDING_CFG = {
    "enabled": True,
    "threshold": 0.30,
    "model_dir": "data/models/all-MiniLM-L6-v2",
}

# The rule decoder of the planner (src/instruction_decoder.py, row M866). With "enabled" True the planner reads a simple instruction by its sentence pattern (put/place X on/in Y, move X to/onto Y,
# pick up/grab X) and builds the plan itself, with no API call; the LLM is called only when no pattern matches (and only if LLM_CFG["mode"] allows a cached or live call). False: every instruction goes
# to the LLM, as before. Why: simple instructions need no model, which saves calls, cost and time, and the plan is the same every time.
DECODER_CFG = {
    "enabled": True,  # [row M866]
    "learn": True,  # True: when the LLM reads an instruction the decoder could not, a candidate pattern is written to pending_file for a person to review; the decoder never reads that file [row M867]
    "pending_file": "data/instruction_rules_pending.json",  # candidate patterns waiting for approval (git-ignored; tools/instruction_rules.py lists, approves (prints the dict to paste into DECODER_PATTERNS) or rejects) [row M867]
}

# The sentence patterns of the rule decoder (src/instruction_decoder.py, rows M866, M867; moved from models/instruction_grammar.json into config by David, 2026-12-21). The decoder lower-cases the
# instruction, drops the words "the", "a", "an", and tries the entries below IN ORDER; the FIRST entry that matches wins, so put a more specific pattern above a more general one. An entry matches
# when the instruction starts with one of its "verbs" (a verb phrase may be several words) and then, later, holds one of its "preps". X (the object) is the words between the verb and the
# preposition, Y (the destination) the words after the preposition. "plan" is the plan shape: "pick_and_place" = navigate to X, pick up X, navigate to Y, place X on Y; "pick_only" = navigate to X,
# pick up X (then "preps" is an empty list and X is everything after the verb); "not_implemented" = one segment "action not implemented: ..." that the orchestrator stops at. To add a pattern, add one dict to the list, for example "carry X over to Y":
#     {"verbs": ["carry"], "preps": ["over to"], "plan": "pick_and_place"},
# No code changes. An instruction no entry matches (or with an empty X or Y) is not guessed: it goes to the LLM if LLM_CFG allows, else the plan stops. Simplification: in a pick_only entry a
# trailing "up" is dropped from X ("pick the beaker up"). Why a table in config: the patterns are a decided value, so they live with the other decided values.
# Patterns are tried in order. Put more specific patterns first (e.g. 'set down on' before 'set'). The decoder stops at the first match.
DECODER_PATTERNS = [
    {"verbs": ["put", "place"], "preps": ["on", "in"], "plan": "pick_and_place"},                  # put the beaker on the hotplate [row M866]
    {"verbs": ["set"], "preps": ["down on"], "plan": "pick_and_place"},                            # set the beaker down on the hotplate [row M866]
    {"verbs": ["move"], "preps": ["onto", "on to", "to"], "plan": "pick_and_place"},               # move the beaker to the hotplate [row M866]
    {"verbs": ["pick up", "grab", "pick"], "preps": [], "plan": "pick_only"},                      # pick up the beaker; pick the beaker up; grab the beaker [row M866]
    # Pour is not implemented. The decoder reads the sentence but the orchestrator stops immediately. [row M867]
    {"verbs": ["pour"], "preps": ["into", "in", "onto", "on"], "plan": "not_implemented"},
]

# The orchestrator's failure handling (design plan 8 D4 item 2; docs/mpvi_decisions.md). A failed manipulation step is retried (the failing arm returns to its zombie pose, the world model is refreshed,
# the objects are grounded again, the skill runs again), then the operator is asked, or in an unattended run the plan stops.
ORCH_CFG = {
    # The orchestrator never retries (DECIDED 2026-12-02, David, Part 4: VLA-like steps). A manipulation step is handed to the scripted routine, which works until the
    # completion check says done or the step's time limit runs out. Nothing here retries.
    "manip_time_limit_s": 48.0,            # seconds of sim time: the time limit of one manipulation step (its re-attempts included). PROVISIONAL (row M423): 3 x the longer of the measured pick (15.77 s) and place (11.56 s) of the run in data/logs/aa62 (2026-12-03 19:29, one sample), rounded up to a whole second. Re-measure when the routine changes. None = not set: the orchestrator refuses to run a manipulation step without it. Re-set from the pick/place durations of the 30-layout run (David, Dec 3: keep 48.0 s until then).
    "operator_on_failure": False,          # True: a failed manipulation step asks the operator (skip or abort). False (default, DECIDED 2026-12-02): the failed step is marked failed with its reason and the plan goes on (row M424)
    "knocked_over_deg": 30.0,              # degrees: the manipulated object's up axis (world model) this far from vertical is logged as "knocked over" in the failure log (a labelled stand-in: it blocks nothing). Between the success check's upright limit (15) and the angle at which the beaker tips (49.5), my choice (row M029, meaning changed by M424)
}

ROUTINE_CFG = {
    "reattempt_max": 1,                    # count: re-attempts of a failed pick or place INSIDE the scripted routine (the VLA stand-in re-grasps on its own) before it gives up. 1 = the value the orchestrator's retry_max had (row M420)
}

# The full check (src/full_check.py): the slow checks on a stance candidate, sped up in the overnight queue of 2026-10-22 (decisions-log M130 to M140; navigation proposal 12.7).
# Rows M145 to M147 hold the choices that were not decided and are [PENDING David].
FULLCHECK_CFG = {
    "height_offsets": (0.0, 0.02, -0.02),   # m: the pedestal heights tested, as offsets from the middle height; all must pass (R2a, row M131). 3 heights span the 4 cm minimum range (row M141)
    "error_budget": {"x": 0.01, "y": 0.01, "heading_deg": 1.0, "pedestal": 0.02},   # the errors the IK is tested at, each on its own, plus the nominal stance: 9 stances (R2b, row M132); m, m, degrees, m
    # The IK starts (M187, decided by David, Oct 26): the first stop of each path starts from the zombie pose, later stops from the previous stop's answer, like the robot's own solver; a stop that fails from
    # there fails; random restarts (ik_seeds below) run only as a logged diagnostic in FullCheck.start_log ("rescuable") and never change the verdict.
    "ik_seeds": 24,                         # count: random starts per tried approach direction when the warm starts fail (the legacy grasp-bin path); in the skill path only the logged diagnostic [row M145 PENDING David: the number of random starts was not decided; the old search used 24]
    "seed_from_sampler": True,              # 2026-12-02 (item 1a, David): the full check of a sampler candidate takes its random-start seed from the sampler's seed and the candidate's number (full_check.derived_check_seed), so it does not depend on what ran before; False = the old clock seed. [M376]
    "seed_pin": None,                       # the seed of every computed check's random starts, as a whole number, for tests and replays. None (the default) = off: each check takes check_seed below, saved on the record. Setting a number makes every check use that number instead (M283; the clock fallback replaced by check_seed, M545)
    "check_seed": 20261211,                 # whole number: the one seed of a full check's random starts when the caller gives none and seed_pin is off. Each check builds a fresh generator from it, so the same question gets the same answer every run, whatever the time or what ran before (David 2026-12-11, fixed seeds; was the clock, time.time_ns(), M283) [M545]
    "ik_flip_rad": 1.0,                     # rad: along one skill path the solution may not change by more than this on any joint between consecutive points; more is an elbow flip, a failure (R2d, row M134; the 1.0 is my choice, row M145)
    "bench_in_contact_check": False,         # on/off: the bench is a collision body of the arm contact check at each stance's base pose and pedestal (David 2026-11-06; row M273). Default OFF (David 2026-11-06, decided after step 1 of the 2026-11-06 wiring brief): the code stays in place. Redundant with the distance margins below, kept as asked.
    "hand_clearance": 0.01,                 # m: the hand and fingers must stay this far from the bench, the hotplate and every other object at the IK solutions (the old case 'open_b45' used 1 cm; row M146 PENDING David)
    "arm_clearance": 0.0,                   # m: the other arm parts must not touch the furniture or the objects (row M146 PENDING David)
    "body_clearance": 0.0,                  # m: the whole robot at the stance must not touch the bench or an object (the old check: no contact; row M146 PENDING David)
    "object_slots": 6,                      # count: boxes of the private model that stand for unknown objects on the table (more objects than this make the check refuse; row M147 PENDING David)
    "checkers_kept": 3,                     # count: arm collision checkers kept (one per pedestal height, a model copy each) (row M136: memory)
    # The hand's angle in the place (David, 2026-10-26; row M183). The skill's pick stops (M275, David 2026-11-08: the hand is level along one approach bin, the bin the whole pick path passes at;
    # not a straight-forward hand) are tested with the episode's own waypoint tolerance (PICK_PLACE_CFG tol_m and tol_rad), no turn or tilt allowed. The place stops (carry stop, lowering and release stops, back-off) are tested at every hand turn theta about the vertical axis through the
    # beaker's centre (the hand stays level, the beaker upright): all of them must be reached within the same tolerance and pass the collision tests, at the nominal stance and at every error stance.
    "place_turn_step_deg": 5,               # degrees: the steps of the hand turns tried, all the way round (0 to 355); the same steps as the Part 4 sweep [row M183]
    "place_turn_min_window_deg": 10,        # degrees: the widest run of working hand turns must span at least this (first to last working turn), or the spot fails with "no place angle window": a narrower window is too fragile (David) [row M183]
    "pose_ik_iterations": 150,              # count: iterations at most of the inverse kinematics of one skill stop at the exact pose (the grasp-bin IK uses ik_max_iter 40; an exact orientation needs more steps) [row M183 PENDING David: my choice]
}

# The stance check logs (M281, David 2026-11-09): what is saved from every computed check, for analysis and replay. Logging only: no answer, no random draw and no draw order changes.
# Kept apart from FULLCHECK_CFG on purpose: that dict feeds the check's cache key, and the key is written into the check's output.
STANCE_LOG_CFG = {
    "on": True,                             # on/off: write the logs below for every computed check (not cache hits). Off = no files written, no answer changes.
    "dir": "data/logs/stance_failures",     # folder: checks.jsonl (every computed check: its input, its generator state before it, its answer) and failures.jsonl (the failed ones, plus each check group run on its own)
    "independent_checks": False,            # on/off, ANALYSIS MODE (off in normal runs, decided 2026-12-03, row M397). Off: a failed check records its seed, stance, points and first failing group (checks.jsonl and failures.jsonl), and any failure can be replayed exactly with experiments/stance_failure_replay.py --analysis. On: after a failed check, also run each check group alone from the same start state (clearance, body, ik, place, view, occlusion) and save their answers; this is about half the search time in a 2026-12-03 run, so it is for analysis only
    "full_state": True,                     # on/off: save the whole simulation state in each record (MuJoCo's full-physics state: warm start, ctrl, act, time, mocap, plus the derived kinematics and mass matrix); about 2 to 3 KB more per record (M282)
}

# The exact check's part order and its stop (Dec 14 run, item 1a; decisions-log M640 to M643). Kept apart from FULLCHECK_CFG on purpose: that dict feeds the check's cache key.
FULLCHECK_PART_CFG = {
    "run_all_parts": False,                 # on/off, ANALYSIS MODE (off in normal runs, row M642). Off: a normal check stops at its first failed part, so the parts after it do not run. On: every part runs in the order, and the answer also lists each part's own result (res["parts"]); for studies only. The verdict and the first failed part are the same as with the stop (the proof: experiments/exact_check_early_stop_test.py and _live.py). No cache is read or written in this mode.
    "order_file": "experiments/exact_check_part_order.json",   # file, relative to the project, COMMITTED so every checkout runs the same order: the part order computed from the profile records (experiments/exact_check_records/) by experiments/exact_check_order_regen.py (row M640). Missing or invalid: the fallback is today's order, FullCheck GROUPS (row M641), and the run says which one it used. The COMPUTED line is printed only in analysis mode (run_all_parts above) or when the environment variable EXACT_ORDER_PRINT is 1 (row M830); normal outputs stay byte-identical to the reference.
}

# The stance search logs (decisions-log M312 to M316, David 2026-11-11): the three JSON files written for each stance search. Logging only: no draw, check or answer changes.
STANCE_SEARCH_LOG_CFG = {
    "dir": "data/demo_record/stance_search",  # folder: a search that is not called from a run writes its files into a new folder here (time and a random id in the name); a search called from a run writes into the run's folder [row M312]
    "round_decimals": 4,                       # count: decimals kept for every number in the files (joints in rad, pad positions in m, times in s); the dry-run ticks are rounded to this [row M315]
}

# Navigation core (src/nav_*.py; overnight queue stage 2; navigation proposal docs/reports/20261021_2121_navigation_design.md). Names follow Nav2 where an equivalent exists (proposal section 11).
# The starting values that David did not set himself are in row M148 ([PENDING David]).
NAV_CFG = {
    "cell": 0.05,                          # m: the planning grid's cell edge (Nav2 `resolution`); fixed 5 cm, 2.5 cm only if the one-heading gap test shows rejections the exact check would accept (row M053)
    "min_block_height": 0.01,              # m: an obstacle lower than this does not block (Nav2 `min_obstacle_height`); a placeholder until the hardware team says what the Tracer can drive over (row M054)
    "inflation_radius_extra": 0.30,        # m: the inflation reaches this far beyond the inscribed radius (Nav2 `inflation_radius` = inscribed radius + this) [row M148 PENDING David: start value of the proposal]
    "cost_scaling_factor": 3.0,            # 1/m: how fast the inflation cost falls with the distance (Nav2 `cost_scaling_factor`; Nav2's default 10 is for a small robot) [row M148 PENDING David]
    "cost_travel_multiplier": 2.0,         # dimensionless: how much the A* step cost grows with the inflation cost (Smac 2D `cost_travel_multiplier`) [row M148 PENDING David]
    "planner": "2d",                      # which A*: "heading" = A* over position AND heading (the robot can turn in place; the start is its current heading, the goal is the stance heading; src/nav_planner.astar_heading) or "2d" = the plain 2-D A* of before (src/nav_planner.astar). Default "2d" (David, 2026-12-14): the heading planner becomes the default only once nav_pipeline_follow_test passes 14/14 with it (it passed 5/14 on 2026-12-13, report 20261213_2351_heading_follow_failures.md). [rows NAV-20, NAV-20 Dec 14 note]
    "heading_count": 16,                  # count: the headings the route planner may take, 16 (knight-like steps (2, 1), (1, 1), (1, 2) ... on the grid; angles about 18 to 27 degrees apart) or 8 (the unit steps). PROVISIONAL, a value not decided by David [row NAV-21]
    "turn_cost_m_per_rad": 0.2,           # m per radian: the planner's cost of turning the base in place, in metres of driving it stands for (a 90 degree turn costs about 0.31 m of path). PROVISIONAL, a value not decided by David [row NAV-22]
    "track_tol": 0.05,                     # m: the footprint is grown by this when the path is verified, and a cross-track error above it stops and replans (proposal N7, N8) [row M148 PENDING David]
    "lead_in_m": 0.8,                      # m: the path ends with a straight lead-in this long along the stance heading (row M129)
    "lead_in_min_m": 0.4,                  # m: if the lead-in does not fit, shorter ones are tried down to this before the checked in-place turn (row M129)
    "lead_out_m": 0.3,                     # m: the path starts straight along the robot's heading for this long (row M129)
    "w_data": 0.2, "w_smooth": 0.3,        # the iterative smoother's weights: stay near the A* path, smoothness (Nav2 SimpleSmoother `w_data`, `w_smooth`) [row M148 PENDING David]
    "w_data_open_frac": 0.002,              # the smoother's pull to the A* points falls to this fraction of w_data in open space (clearance of one inflation width or more, beyond the cost field; the relaxation length is about sqrt(w_smooth / w_data) points): the grid's 5 cm quantisation is no reason to keep a jog [row M148 PENDING David]
    "w_obs": 0.3,                          # the smoother's extra term: push away from obstacles (not in Nav2; David's third term of N6) [row M148 PENDING David]
    "smooth_max_its": 1500, "smooth_tol_m": 2.0e-5,   # the smoother stops after this many iterations or when no point moves more than this (m) [row M148 PENDING David]
    "spline_s_per_point": 1.0e-4,          # m^2 per point: the B-spline's smoothing (splprep `s` = this * number of points: the fit stays within about 1 cm of the smoothed points) [row M148 PENDING David]
    "verify_step_m": 0.025, "verify_heading_deg": 2.0,   # the dense verification samples the spline every 2.5 cm of arc length and at every 2 degrees of heading change (proposal N7) [row M148 PENDING David]
    "turn_in_place_deg": 90.0,             # degrees: when the path's first (last) stretch leaves the robot's (goal's) heading by more than this, the lead-out (lead-in) is dropped for a checked in-place turn, so the route has no cusp (Nav2's rotate-to-heading) [row M148 PENDING David]
    "base_pose_source": "localizer",   # where the world model's base pose comes from: "localizer" (the robot's own estimate, the default since David's decision of 2026-12-09) or "sim_truth_stand_in" (the stand-in: exact sim truth). With no localizer built in a run, the default falls back to the stand-in with a warning (src/base_pose_source.py); a run that asks for "localizer" by name fails instead. Pose-sensitive tests and the manual baseline set "sim_truth_stand_in" explicitly. [row NAV-11]
    "remembered_test_error_xy_m": 0.10,    # m (TESTS ONLY): the stored "last known parked position" is the true start plus a seeded error with this standard deviation in x and y, so the remembered start is not exact. Not a robot value. [row NAV-10 PROVISIONAL]
    "remembered_test_error_deg": 5.0,      # degrees (TESTS ONLY): the same for the stored heading. Not a robot value. [row NAV-10 PROVISIONAL]
    "follow": False,                       # False: the scripted go-to-pose DRIVE of today (the pipeline is byte-identical); True: the navigation core plans a route and the follower drives it (stage 3) [row M149]
    "desired_linear_vel": 0.3,             # m/s: the follower's cruise speed (Nav2 RPP `desired_linear_vel`); today's drive_max_lin_vel until the lean measurement (N9) says otherwise [row M149 PENDING David]
    "use_velocity_scaled_lookahead_dist": True, "lookahead_time": 1.0, "min_lookahead_dist": 0.25, "max_lookahead_dist": 0.8,   # RPP names; the lookahead is speed * lookahead_time, kept between the two distances (m) [row M149 PENDING David]
    "regulated_linear_scaling_min_radius": 0.9, "regulated_linear_scaling_min_speed": 0.05,   # RPP names: below this turning radius (m) the speed shrinks in proportion, never below this speed (m/s) [row M149 PENDING David]
    "cost_scaling_dist": 0.6, "cost_scaling_gain": 1.0,   # RPP names: within this distance (m) of an obstacle's inscribed edge the speed shrinks in proportion (times the gain) [row M149 PENDING David]
    "approach_velocity_scaling_dist": 0.6, "min_approach_linear_velocity": 0.02,   # RPP names: within this distance (m) of the path's end the speed shrinks in proportion, never below this (m/s: today's drive_creep_lin) [row M149 PENDING David]
    "rotate_to_heading_angular_vel": 0.4, "rotate_to_heading_min_angle": 0.35,   # RPP names: the yaw rate (rad/s: today's drive_max_ang_vel, a placeholder until N9) of an in-place turn, and the heading error (rad) above which the follower turns in place first [row M149 PENDING David]
    "max_linear_accel": 0.1, "max_linear_decel": 0.15, "max_angular_accel": 0.2,   # today's drive_lin_accel / drive_lin_decel / drive_ang_accel (m/s^2, m/s^2, rad/s^2): conservative placeholders until the lean measurement N9 [row M149 PENDING David]
    "k_fb": 0.5,                           # the curvature feed-forward: yaw rate = v * (kappa_path + k_fb * (kappa_pursuit - kappa_path)); 1 is Nav2's plain RPP [row M149 PENDING David]
    "max_replans": 3,                      # count: replans per approach after a drift or a new obstacle, then the operator (row M057)
    "planner_cylinder_sides": 16,          # count: sides of the polygon a fixture cylinder becomes in the route planner's outline (src/nav_footprint.planner_obstacles). The polygon's edges touch the
                                           # cylinder's circle from outside, so the obstacle is never smaller than the cylinder; its largest excess is radius x (1/cos(180/sides) - 1), 2.0 % of the radius at 16 sides
                                           # (the arc's sagitta, the chord's gap, is 1.9 % of the radius: the same size). 16 keeps the excess under 6 mm at a 0.3 m radius. Not a robot value. PROVISIONAL [row NAV-14]
}

# Replay tolerance for localizer recordings (NAV-30, PROVISIONAL). A recording made with the robot's own localizer as the base pose source
# (meta "base_pose_source": "localizer") is replayed with a localizer rebuilt from its seed, and its states are compared within these limits instead of
# bit for bit. Truth-pose recordings and recordings with no source key keep the exact check. Measured 2026-12-13 (experiments/replay_spread.py,
# data/replay_spread/20261213_0656/compare.json, one 152.6 s pipeline run): two live runs with the same seed were identical; three replays were identical
# to each other and differed from the live run by these largest values over the whole run: base position 1.28e-7 m, heading 6.24e-7 rad, arm joints
# 2.32e-3 rad, objects 1.14e-3 m. Each limit is max(floor, safety_factor x measured value). The floors are plain resolutions: 1 mm for a position, 0.001 rad
# (0.06 deg) for a heading or a joint, 1 control tick for an event. The measured gap is from one recording, so these limits are provisional.
REPLAY_TOL = {
    "safety_factor": 10.0,         # count: the factor on the measured difference (a 10x margin for recordings not yet measured) [row NAV-30; the 10x rule decided by David 2026-12-14]
    "base_pos_m": 1.0e-3,          # m: largest difference of the base position (x or y) allowed between a localizer replay and the live run; measured 1.28e-7 m, so the floor applies [row NAV-30; the 10x rule decided by David 2026-12-14]
    "heading_rad": 1.0e-3,         # rad: largest difference of the base heading (yaw) allowed; measured 6.24e-7 rad, so the floor applies (0.06 deg) [row NAV-30; the 10x rule decided by David 2026-12-14]
    "arm_joints_rad": 2.32e-2,     # rad: largest difference of any of the 14 arm joints allowed; measured 2.32e-3 rad, x 10 = 0.0232 rad (1.3 deg) [row NAV-30; the 10x rule decided by David 2026-12-14]
    "objects_m": 6.0e-3,           # m: largest difference of any object's position (x, y or z) allowed; 6 mm = the placing check's tolerance (David, 2026-12-14: an object replay may not differ by more than the placing check allows); measured 1.14e-3 m, so the margin is about 5x (was 10x = 11.4 mm) [row NAV-30, decided 2026-12-14]
    "event_ticks": 1,              # control ticks: largest shift allowed of an event (phase label) against the recording; measured 0 ticks, so the floor of 1 tick applies (6.7 ms at 150 Hz). Events are not checked by replay itself (the phases come from the recording) [row NAV-30; the 10x rule decided by David 2026-12-14]
}


# ----------------------------------------------------------------------------------------------------------
# The VLA's instruction (src/vla_instruction.py; David 2026-10-23, row M169)
# ----------------------------------------------------------------------------------------------------------
INSTRUCTION_CFG = {
    # In plain words: after grounding, the arm skill is told what to do in a fixed sentence per primitive, filled with the NAMES of the objects the world model found for the step
    # ("pick up the beaker", "place the beaker on the hotplate"), not with the LLM's description (which may say "its original location"). The demo generator (B4) must use the same
    # function and templates so that the training prompts and the runtime prompts are the same text. Open for B4: whether the demo prompts get wording variation.
    "templates": {"pick": "pick up the {object}", "place": "place the {object} on the {destination}"},   # [row M169]
}

# ----------------------------------------------------------------------------------------------------------
# Bench rectangle stance selection (overnight queue stage 5, replaces the S1 to S6 ranking; David 2026-10-22)
# ----------------------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------------------
# Bench stance selection by an inverse-reach region (David 2026-10-23, step 3 part C; src/bench_stance.py; replaced the measured rectangle, which is on record in the design plan as not built)
# ----------------------------------------------------------------------------------------------------------
BENCH_STANCE_CFG = {
    "run_seed": 20261204,               # the stance search's sampler seed when none is given (a whole number; the full checks' seeds derive from it). Was the clock (time.time_ns); fixed so that a run and its rerun draw the same stances (task aa62 Part 2, row M429, DECIDED by David, Dec 4). Pass a seed to apply_stance_selection to override.
    "path_in_margin_m": 0.01,           # m: the path-in check widens the base footprint by this stopping error along the creep-in path (as the old creep sweep did) [M370, DECIDED 2026-12-01]
    "path_in_heading_err_deg": 1.0,     # deg: the path-in check also sweeps the heading +- this much (the old creep sweep's value) [M370]
    # The stance selection (David 2026-10-23, C3, M175): the pipeline's one way to choose where to park. The planner's runs of consecutive steps on one bench surface are given a stance by the inverse-reach region
    # and the full check (src/stance_select.py, behind make_pipeline_task), so it works for any layout of the objects on the bench. The older fixed-stance method ("task_cfg": park at TASK_CFG's stance, valid
    # only for the test scene's layout) was the default until 2026-10-25 (M178) and was deleted the same day (David, row M179), so there is no mode setting any more.
    # Plain words: with navigation ON the robot may be driven to the stance the algorithm chooses (the first navigation step moves it, later ones are null when the next objects are served from the same stance);
    # with navigation OFF it stays at TASK_CFG's stance and a plan that stance does not serve stops with "needs navigation on".
    "navigation": True,                         # [row M182: ON by default (David, Oct 25); False is kept for tests (stance_select_test section 6, the held-beaker script's --at-reference-stance); row M175: what navigation on and off mean in stance selection]
    # Plain words: every one of the 12 approach bins of the reach maps is a level side grasp (the hand's approach axis and finger axis within 5 degrees of horizontal), so none is "from above or below". What
    # the bench rules out is the hand coming from the far side of the object: the robot stands in front of the bench facing it, and the hand cannot get behind an object on the bench. The bin k points the hand
    # k * 30 degrees from the robot's forward axis (towards the left); the bins whose direction has a forward component are 9, 10, 11, 0, 1, 2, 3 (-90 to +90 degrees: 9 and 3 are the hand moving
    # along the bench edge, to the right and to the left). The bins 4 to 8 point back at the robot and are never used at the bench.
    "approach_bins": (9, 10, 11, 0, 1, 2, 3),   # [row M172 PENDING David: the list is geometric, not from data]
    "arm": "left",                              # the arm whose reach maps are used (the pipeline's manipulating arm) [row M170]
    "pedestal_range": (0.05, 0.25),             # m, the pedestal commands searched (lowest, highest), every `pedestal_step` [row M170: David: roughly 0.05 to 0.25]
    "pedestal_step": 0.01,                      # m [row M170]
    "cache_dir": "data/bench_region_cache",     # folder of the cached regions [row M170]
    # Obstacle filter (plan time): every other object on the bench is a vertical cylinder grown by `obstacle_margin_m`; the arm's swept volume for an approach bin is the chain shoulder -> pre-grasp point ->
    # grasp point (the pre-grasp point is `hand_standoff_m` back from the grasp point along the approach direction) thickened by `arm_radius_m`. A bin whose chain meets any cylinder is removed.
    "obstacle_margin_m": 0.03,                  # m [row M170: David: start with 3 cm]
    "arm_radius_m": 0.06,                       # m, half the arm's cross-section (conservative: the forearm and hand are about 8 cm wide) [row M170 PENDING David: placeholder]
    # Gaussian sampling (David 2026-11-10, decisions-log M299; src/stance_sampling.py): the stance is drawn at random from the A8 reach model's score, not from a grid.
    "sampler_batch": 10000,                     # count: stances drawn at random for each selection (x, y, pedestal; the heading is held at staging_yaw for now) [row M299]
    "sampler_weight_power": 2,                  # the weight of a stance is its A8 score to this power (2: the score squared; 0 would be a uniform draw) [row M299]
    "sampler_max_draws": 50,                    # count: the most full checks in one selection (raised from 10 on 2026-11-10); a stance that fails the full check is not drawn again. Gate failures do not count [row M299]
    "sampler_r_in_m": 0.0497,                  # m: the INNER reach limit of the draw: the smallest 3D distance from the left shoulder to a reachable cell of the filtered reach maps (data/reach_map_before_bench, all 12 bins, measured 2026-11-10; the cell is 25 mm from the joint, one of 35 cells under 0.10 m; the histogram is in docs/reports/home_clearance_images_20261110/r_in_histogram.json) [row M299]
    "sampler_outer_sigmas": 2.0,               # widths: the OUTER limit r_out = A8 r0 + this x sr (0.4527 + 2 x 0.2186 = 0.89 m): the furthest 3D shoulder-to-centre distance the draw uses [row M299]
    "sampler_redraw_factor": 20,               # count: the attempts at a stance (pedestal and inner-limit redraws included) are capped at this many times the batch size; if the cap is hit the stances kept are the batch [row M299]
    "sampler_heading_half_width_deg": 45.0,    # degrees: the old polar draw's heading range. UNUSED by the edge sampler (the heading is the exact direction to the task centroid, row M300); kept for later [row M299]
    "sampler_gate_max_failures": 500,           # count: the body-check gate (the full check's own body check, run on each drawn stance before the full check) may discard this many stances in one selection; more and the selection stops and reports it. A discarded stance is not drawn again and does not count toward sampler_max_draws [row M299]
    "sampler_heading_variety": True,            # M301: the heading is the midpoint direction plus a Gaussian offset (sampler_heading_sigma_deg), kept only where the arm reaches every task point (bearing within one sigma of the arm's bearing width) [row M301]
    "sampler_heading_sigma_deg": 15.0,          # degrees, PROPOSED by the implementer (not decided by David, 2026-11-10; was 30): the standard deviation of the heading's offset from the midpoint direction; David to confirm [row M301]
    "sampler_heading_held": False,              # the old sampler's flag (True: heading held at staging_yaw). UNUSED by the edge sampler: its heading is the exact direction from the base to the task centroid (row M300). Set False 2026-11-10 with the edge sampler [row M299, M300]
    "sampler_margin_m": 0.0301,                 # m: the usable edge's margin: the smallest signed distance of the base centre out in front of the edge, from the bench's body contact (measured 2026-11-10 by experiments/edge_margin_study.py, docs/reports/edge_stance_selection_20261110/margin.json: first clear distance 30.08 mm at pedestals 0.05 and 0.25 m, the larger value rounded up to 0.1 mm; no extra safety margin) [row M300]
    "sampler_r_max_m": 0.6654,                  # m: the reach limit of the edge sampler: the 3D distance from the left shoulder to each task point must be at most this = A9 r0 + sigma_far (0.5423 + 0.1231; the far side at e^-1, about 37 % of the peak) [row M300]
    "sampler_a9": {                             # the A9 reach model (src/reach_model.py predict_count_a9), fitted 2026-11-10 at commit 05cc4b2 (docs/reports/reach_model_fit_a9.json; held-out precision 0.843, recall 0.748, z cut -0.395 m): the score of a stance is its A9 count [row M300]
        "C": 3.5140937710063582,                # bins: the peak count
        "r0": 0.5423495020639975,               # m: the radial centre (3D from the shoulder)
        "sigma_near": 0.41238471755411693,      # m: the radial width inside r0
        "sigma_far": 0.12309879127472458,       # m: the radial width outside r0
        "neg": (0.25164425478069913, -0.5072348499981071),   # rad, rad per m of z: the bearing width for theta < 0 (the left arm's narrow side)
        "pos": (54.56863224200311, -126.60794779115575),     # rad, rad per m of z: the bearing width for theta >= 0 (the wide side)
        "z_cut": -0.395,                        # m: below this vertical offset from the shoulder the count is 0
    },
    # The robot-hides-target filter counts sample points on the object's surface that fall on the robot's silhouette in the eagle image (a stand-in for the finder's pixel count). The beaker's limit is 0 %
    # (STANCE_REQUIREMENTS["occlusion_max_hidden"]); a sampled share of exactly 0 is too brittle on a 1 cm grid (one sample on a pixel edge flips it), so this much is allowed on top of the limit.
    # Which stance method serves which root surface (G2, M174): one block per surface root of the world model, keyed by its name. The bench's values are the ones the region builder used to hard-code; a root with no
    # block stops with "no stance method for surface: <name>" (a cabinet or shelf is LATER, design plan 10).
    "surfaces": {BENCH_ID: {"entry": BENCH_ID,                       # the world-model entry that is the surface (its top_z is the surface height)
                           "depth_rule": "edge_to_object_centre",  # the region's key is the object's distance from the surface's near edge to the object's centre
                           "approach_bins": (9, 10, 11, 0, 1, 2, 3),   # the bench-approach bins (the same list as the key above: this block is the one the code reads when present)
                           "heading_rule": "perpendicular_to_edge"}},   # the robot faces the surface's edge head on
    # The bench method is used only when the root surface is the bench AND the target (the grasp point) is at most this far above the bench top: plain words, "how high above the bench top a hand can still
    # be served from a stance chosen for the bench". Rule (David 2026-10-23): the highest raise of the beaker that the full check passes at the stance the overlay picks, plus the grasp offset (the target is the
    # pad centre, the raise is the support's), minus a 2 cm margin; NOT the height above which the bench removes none of the maps' voxels. MEASURED 2026-10-23 (experiments/g0_raised_check.py,
    # docs/reports/g0_raised_check.json): the raises 0.05 and 0.10 m pass, 0.20 m fails (home clearance 10 mm to the box): 0.10 + 0.0525 - 0.02 = 0.1325 m.
    "bench_max_raise_m": 0.1325,                  # [row M174, rule fixed by David 2026-10-23]
    # The measured reach band (G0 b): the lowest and highest grasp-point height above the floor some stance serves at some pedestal height, written by experiments/g0_reach_band.py.
    "reach_band_file": "docs/measured/bench_reach_band.json",   # [row M174]
    # Transit check (J1, M176): a run of two or more manipulation steps (the beaker is carried from one grasp point to the next with no navigation between) is rejected when the straight line between the
    # consecutive grasp points, at the height of the carried object's top standing on the higher of the two surfaces, comes within `obstacle_margin_m` + `arm_radius_m` of any cylinder that is not a
    # target of either step (the filter's own cylinders and margin). The longest-run search then drops to k-1; at k=1 each step has its own navigation. True: on. False: off (a test switch). Conservative by
    # design: the scripted place moves the hand in a straight line at a carry height (src/mpvi_modules.py plan_pick UP, plan_place OVER), so a path that goes around is not tried; manipulation-time path
    # planning is LATER and would relax this check.
    "transit_check": True,                      # [row M176, M180]
    # Carry slice (M180, revises the line above: the carry check is a pie slice, not a line): seen from above, apex at the carrying arm's shoulder at the candidate spot, two straight edges to the hand at the two
    # grasp points, far edge an arc around the shoulder of the larger shoulder-to-hand distance; an obstacle in it blocks the carry when its top is above the carried beaker's bottom. It is a quick filter on every
    # candidate spot of the overlay, before the ranking. Its margin is its own (not `obstacle_margin_m` + `arm_radius_m`, which other checks use): it also covers the forearm, which the elbow swings out of the
    # shoulder-to-hand wedge. Measured on the two recorded place episodes (TASK_CFG's stance and the overlay's pick): the forearm's centre line was up to 105 mm outside the slice, the hand 1 to 5 mm, the beaker's
    # bottom rim 45 mm; 120 mm is the forearm's 105 mm plus a buffer. Every episode that carries an object logs the largest distance outside the slice (no margin) for the hand, the beaker's bottom rim and the forearm,
    # and warns when the forearm is outside by more than this margin.
    "carry_slice_margin_m": 0.120,              # m [row M180: David 2026-10-25]
}
STANCE_REQUIREMENTS["placed_beaker_min_clearance"] = MARGINS["arm_world_m"] + BENCH_STANCE_CFG["path_in_margin_m"]   # M387 (2026-12-02): as the home clearance, no literal
STANCE_REQUIREMENTS["home_min_clearance"] = MARGINS["arm_world_m"] + BENCH_STANCE_CFG["path_in_margin_m"]   # M381 (2026-12-02): the arms at home keep the safety filter's arm-vs-world margin (10 mm) plus the base's stopping error (the path-in check's 1 cm) = 20 mm today; no copy of either value
STANCE_REQUIREMENTS["occlusion_max_hidden"] = {name: 1.0 - STANCE_REQUIREMENTS["occlusion_min_visible"] for name in (BEAKER_ID, HOTPLATE_ID)}   # M382: the hidden share allowed = 1 - the visible share

# The ray occlusion test (task aa62 follow-up Part 2, DECIDED 2026-12-02; row M419, PROVISIONAL). Straight rays from the eagle camera to points on the
# target's camera-facing side replace the segmentation render (the render stays callable as the oracle comparison only).
OCCLUSION_RAY_CFG = {
    "method": "render",    # "render" (the stance checks use the segmentation render of the scratch scene) or "ray" (the ray test, selectable). Unit: a name. Why: DECIDED 2026-12-04 (David): render is the default until the ray test's pessimism and speed are understood (its numbers are provisional); both read the scratch state only (no-peeking rule). Rows M419 and M425.
    "points": 50,          # points sampled over the camera-facing side of each target. Unit: count. Why 50: PROVISIONAL (David, Dec 2: a first trial value; to be checked against the data). Row M419.
    "inflate_mm": 0.0,     # how far every occluder shape is grown, in mm (0 = the true shapes). Why 0: the hook for position uncertainty later, not used yet. Row M419.
}

# Holding and stillness verdicts, LOG ONLY (stage 1b, decision M248). Nothing in the control code reads this dict; only the
# signal trace (src/signal_trace.py, written when OPENARM_SIGNAL_TRACE=1) reads it. Every value below is PROVISIONAL and SIM-ONLY:
# a placeholder, chosen arbitrarily on Nov 3, 2026, not from data (David). It depends on what a real gripper reports and must be
# recalibrated on hardware before any use. Sign convention for forces: negative = pushing the fingers toward closed.
HOLD_STILL_CFG = {
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. Chosen arbitrarily on Nov 3, 2026, not from data. Recalibrate on hardware. [row M248]
    # Squeeze threshold, newtons. This is the TOTAL gripper force: the gripper has one actuator for both fingers, so 2 N total is 1 N per finger.
    # Squeeze means the CLOSING force only (decision M251, Nov 4): a closing grip is negative in this sim, and an OPENING push (positive force) does not count.
    # The test is: force at or below -2 N. Seen in the sim: holding -16 N, open about +0.04 N, opening push at release up to +3.8 N (not a squeeze).
    "squeeze_threshold_N": 2.0,
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. Chosen arbitrarily on Nov 3, 2026, not from data. Recalibrate on hardware. [row M248]
    # Grasp range for the finger position (finger1 joint, metres). The fingers run from 0 m (fully closed) to 0.044 m (fully open).
    # Lower edge 0.005 m (decision M249, Nov 4, 2026). In the sim the two finger pads touch each other at about 2.75 mm of finger travel.
    # That 2.75 mm is a MEASUREMENT from the sim (robot-only model, no beaker, mesh contacts scanned in 0.05 mm steps), not from hardware.
    # 2.75 mm plus the 2 mm margin is 4.75 mm, rounded to 5 mm. Below this edge, fingers that have closed on nothing would count as "in range".
    # Upper edge 0.042 m: 2 mm below fully open. Seen in the sim: holding 0.0375 m, open 0.0439 m.
    "grasp_closure_min_m": 0.005,
    "grasp_closure_max_m": 0.042,
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. Chosen arbitrarily on Nov 3, 2026, not from data. Recalibrate on hardware. [row M248]
    # Confirming time for holding, in control ticks: 15 ticks = 0.1 s at 150 Hz. Both tests must pass this many ticks in a row before holding turns ON.
    # Turning OFF has no delay (decision M250, Nov 4): holding goes off the moment EITHER test fails (squeeze too low, or finger position out of range).
    "holding_confirm_ticks": 15,
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. Chosen arbitrarily on Nov 3, 2026, not from data. Recalibrate on hardware. [row M248]
    # "Still" hand-speed limit, metres per second: the hand (pad centre) speed must stay below this. Seen in the sim: at rest 0.0004 to 0.0012 m/s; approach median about 0.04 m/s.
    "still_speed_limit_m_s": 0.005,
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. Chosen arbitrarily on Nov 3, 2026, not from data. Recalibrate on hardware. [row M248]
    # Confirming time for still, in control ticks: 75 ticks = 0.5 s at 150 Hz. The speed must stay below the limit this many ticks in a row.
    "still_confirm_ticks": 75,
}

# Catch the open command (David, Nov 4, 2026; decision row M253 supersedes the M252 structure). Used by src/open_catch.py, which runs
# in the control loop (src/control_loop.py) for every hand. Always on: there is no switch. The 1.0 s held-mass ramp-out is
# PICK_PLACE_CFG["held_mass_ramp_s"] (reused, not repeated here); the stop test uses PICK_PLACE_CFG stall_speed_m_s, stall_dwell_s and
# open_reached_margin_m (reused).
# M365 (David, 2026-12-01): the scripted place routine takes its command from the measured arm at release. One switch; see src/mpvi_modules.release_feedback and docs/mpvi_decisions.md row M365.
SCRIPT_RELEASE_FEEDBACK_CFG = {
    "enabled": True,                 # On: on the tick the scripted place issues its gripper open, the routine's own arm command is set to the arm's measured joints, so every later command starts from where the arm really is (not from a command the arm never reached). Off: the routine keeps its own command as before. Decision row M365.
}

# M364 (David, 2026-12-01): relax the arm at release. One switch; see src/release_relax.py and docs/mpvi_decisions.md row M364.
RELEASE_RELAX_CFG = {
    "enabled": True,                 # On: when a held beaker is released, the arm's joint target becomes the arm's measured angles (so it stops pressing down on the beaker) until the source sends a different arm command. Off: the source target is sent as before. Decision row M364.
}

OPEN_CATCH_CFG = {
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. Chosen arbitrarily on Nov 4, 2026, not from data. Recalibrate on hardware. [row M253]
    # Open command threshold, metres: a gripper target at or above this is an "open" command. The open position is 0.044 m (TASK_CFG
    # finger_open), and a close is 0.0 m. 0.02 m sits between them. Units: metres of finger travel.
    "open_command_min_m": 0.02,
    # 2026-12-01 (M367, David, item 3): the open-catch wait (the fingers must stop open before the source is asked again) ends after this many seconds
    # if the fingers have not stopped by then: the wait ends with a warning and the source resumes, as at a normal end. Units: seconds. Value from David.
    "opening_deadline_s": 4.0,
}

# Chunk player (David, Nov 4, 2026; decision row M253). A source may return a chunk of future commands; the loop plays the first
# play_count of them at rate_hz, then asks the source again (src/chunk_player.py). A source that returns one command per tick is unaffected.
CHUNK_CFG = {
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. Chosen arbitrarily on Nov 4, 2026, from the design plan section 7.3 default of about 10. Recalibrate on hardware. [row M253]
    # Commands played from each chunk before the source is asked again. Unit: commands (a count). A VLA returns 50 and the harness plays 10.
    "play_count": 10,
    # Policy rate of a chunk, commands per second. 30 per second at 150 Hz means one command every 5 control ticks. [row M253]
    "rate_hz": 30,
}

# Beaker gravity compensation (David, Nov 4, 2026; decision row M254). It turns off ONLY the held-mass part of the arm's gravity
# feedforward (src/gravity_ff.py, torques, the held-object term). The arm's own gravity compensation always stays on.
BEAKER_GRAVITY_CFG = {
    # On/off switch, plain yes or no (no unit). True (default) = the beaker's weight is compensated exactly as before. False = the held
    # beaker's weight is NOT compensated (an experiment: a "bare VLA" condition), so the hand is expected to sag a little when carrying.
    # Weighing and the held-mass ramp state keep running either way. [row M254]
    "enabled": True,
}

# Mock policy (M260, David, Nov 4-5, 2026): a stand-in for the openpi pi0.5 VLA, at the interface the real client will use (src/mock_policy.py).
MOCK_POLICY_CFG = {
    # Steps in one chunk (the policy's future commands). Design plan section 7.3: the policy returns 50 future commands. The harness plays
    # CHUNK_CFG["play_count"] of them and asks again. The mock always returns a full chunk (short plans are padded with the final hold pose).
    "chunk_len": 50,
    # Physics pauses while the policy thinks (design plan section 7.3, default on). In this synchronous simulation a query takes no
    # simulated time, so the setting changes nothing here; a live client would need it. Recorded, not built.
    "pause_physics_while_thinking": True,
    # PROVISIONAL, SIM-ONLY PLACEHOLDER. The gripper value of fully open on the 0 to 1 scale the policy uses (the adapter maps the value to
    # finger travel by this many metres). 1 = open, 0 = closed, is an assumption; the direction convention is NEEDS DECISION (David).
    "gripper_open_value": 1.0,
    # Grid points searched along a waypoint's path to find the arm's sensed progress (M261). An implementation resolution, not a tuned value:
    # 401 points over a 1 s move is 2.5 ms of path per point. The progress is the path time of the nearest point.
    "progress_points": 401,
}

# The sag trim as a control-loop layer (M262, David, Nov 5, 2026). The trim's gains and limits are sag_gain_per_s, sag_max_m, sag_max_rad (PICK_PLACE_CFG,
# unchanged). The layer sits between the command source and the command bridge (src/sag_layer.py).
SAG_LAYER_CFG = {
    # Plain on/off switch, no unit. True (default): the sag trim runs as a layer for every arm command of every source. False (experiment only):
    # the layer passes the source's joint targets through unchanged, so the arm gets no sag correction. [row M262]
    "enabled": True,
    # Measure rule (staged rebuild stage 2, David 2026-11-24; row SF-127): each joint's correction is the average of the measured sag (predicted joints
    # minus measured joints) through a first-order low-pass with this time constant. Seconds. 2.0 is David's choice (SF-127). The integrator and its
    # 5 s leak (SF-118) are removed from production.
    "measure_T_s": 2.0,
    # Which sag rule runs. DEFAULT: "measure" = the smoothing rule (David, 2026-11-29, row SF-140). Why: it is steadier in the first second after
    # a move, it overshoots less after a blocked arm is released (23 mm against 50 mm), and its design is simpler. "nudge" = the integrating rule
    # (src/sag_nudge.py, the rule of commit 8e45fac): more accurate once a pose has settled, but it overshoots in the first second after a move and
    # reaches its clip in the blocked-arm and bridge-off tests. The integrating rule stays selectable with this same switch. Both share the skip
    # rules, the reference, the release freeze and the logging; only the update of the correction differs. Do not rename the values.
    "rule": "measure",
    # Nudge rule only: the leak of its learned correction, seconds. The learned correction fades by exp(-dt / this) every tick, so the estimate fades
    # with a 5 s time constant when nothing feeds it. 5.0 s is the "5 s fade" of commit 8e45fac (SF-118); it is not used by the measure rule.
    "nudge_leak_tau_s": 5.0,
}

# ----------------------------------------------------------------------------------------------------------
# Elbow height guard (M269, David, Nov 5, 2026): the elbow joint centre of each arm must stay above a minimum world z. src/elbow_guard.py clamps
# the arm targets in the control loop when a target would put it lower. The minimum is the bench top plus the housing below the joint plus two
# allowances: 0.960 + 0.1188 + 0.012 + 0.014 = 1.1048 m.
# ----------------------------------------------------------------------------------------------------------
ELBOW_GUARD_CFG = {
    # Plain on/off switch, no unit. True: the clamp runs on every arm target of every source. False: no clamp. [row M269]
    # EXPERIMENT SETTING, OFF since 2026-11-08 (David): "guard off while the approach angle work is finished; revisit". The guard is not deleted; its
    # minimum below is unchanged. With the guard on, the pick's DOWN stalls at the grasp height (the elbow stays above the minimum only by clamping
    # joint 4). Decision row M278.
    "enabled": False,
    # The minimum world z of the elbow joint centre (the origin of openarm_<side>_link4), metres. Built from the parts below (the sum is
    # exact). The housing below the joint (0.1188 m, the elbow link's true lowest point, report 20261105_1647) is inside this number, so the
    # guard checks the joint centre only. [row M269]
    "min_joint_z_m": round(0.960 + 0.1188 + 0.012 + 0.014, 4),
    "table_top_z_m": 0.960,         # metres, world z of the bench top the elbow must clear (the bench top's surface, task_config.py scene). [row M269]
    "housing_m": 0.1188,            # metres, the elbow link's lowest point below the joint centre (sphere bound, report 20261105_1647). [row M269]
    "allowance_m": 0.012,           # metres, for 1 degree of base tilt and 5 mm of sag together (the assumed values; not measured, report 20261105_1700). [row M269]
    "margin_m": 0.014,              # metres, the safety margin David set on Nov 5, 2026 (the one judgement number of the rule). [row M269]
}


# Trajectory dry-run (decisions-log M302, src/trajectory_dryrun.py): the planner's pick and place moves run through the IK without physics, as the final gate of stance selection.
DRYRUN_CFG = {
    "home_tol_rad": 0.02,      # rad, PROPOSED by the implementer: the HOME joints are reached when every joint is within this of the zombie pose [row M302]
    "open_s": 0.5,             # s, PROPOSED by the implementer: the gripper's opening time in the dry run (no gripper physics; the skill's OPEN ends when the fingers are open) [row M302]
}



# Stance-search display (decisions-log row M321, src/search_timeline.py, src/ghost_robot.py): what the video of a successful run shows while the robot sits idle at home during the stance search.
# Display only: nothing here is read by the planner, the controller or any check, and nothing here reaches a policy camera (design plan 7.1). Change a number and re-render; nothing is re-run.
SEARCH_DISPLAY_CFG = {
    # --- part 1: other candidates (ones that failed the full check) ---
    "n_other_candidates": 4,        # how many failed candidates are shown, in candidate-number order (David, 2026-11-13) [row M321]
    "other_candidate_s": 2.0,       # s of video per failed candidate (David) [row M321]
    "other_step_s": 1.2,            # s of that time in which the ghost steps through the poses the full check solved (David) [row M321]
    # the rest of other_candidate_s (0.8 s) is the red hold at the last solved pose with the reason in the panel
    # --- part 2: the accepted candidate ---
    "key_pose_s": 0.8,              # s of video per key pose of the accepted candidate's full check (David) [row M321]
    "dryrun_speed": 3.0,            # the dry-run ghost arm moves at this multiple of real (simulated) speed (David) [row M321]
    "green_hold_s": 2.0,            # s the accepted candidate's ghost is held in green after the dry run (David) [row M321]
    "fade_s": 1.0,                  # s in which the ghost then fades out (David) [row M321]
    # --- ghost colours, red green blue alpha, each 0..1 ---
    "ghost_checked_rgba": (0.35, 0.65, 1.0, 0.35),    # light blue, about 35 percent opaque: shown as checked / being checked (David) [row M321]
    "ghost_failed_rgba": (1.0, 0.15, 0.15, 0.35),     # red: the candidate failed (David) [row M321]
    "ghost_accepted_rgba": (0.2, 0.85, 0.3, 0.35),    # green: the accepted candidate (David) [row M321]
    # --- the key poses of the accepted candidate (and the most that a failed one steps through): the full check's task point paths, in order. (label, kind, path, which of the points with that path) [row M321]
    "key_poses": (("pick approach", "pick", "over", 0), ("grasp", "pick", "grasp", 0), ("lift", "pick", "lift", 0),
                  ("place approach", "place", "carry", 0), ("place down", "place", "setdown", -1), ("retreat", "place", "back", 0)),
    # --- the video ---
    "fps": 30,                      # video frames per second (the existing notebook video's rate) [row M321]
    "size": (1920, 1080),           # video size in pixels (the existing notebook video's) [row M321]
    "clock_text_scale": 2.2,        # size of the clock digits relative to the panel text (readable at a glance; implementer's choice) [row M321]
    "shadows": False,               # whether the video's follow view and camera tiles draw shadows (on/off). Off: the two 2048-pixel shadow maps that every view redrew took about 1.4 of the 1.7 s per frame on this machine's software GL (export 5 to 6 times faster); David 2026-11-16 [row M322]
    "workers": 2,                   # how many processes draw the video's frames at once (experiments/search_video.py cuts the frames into one piece per process, each piece is its own MP4, and the pieces are joined without re-encoding); 1 = one process. Each process takes about 1.9 GB with its ffmpeg, so 2 fit comfortably in the 9 GB VM under a 7 GB cap; 3 were only 4 % faster and pushed the VM into swap [row M323]
    "tile_reuse_tol": 1e-4,         # m or rad: the three camera tiles are not drawn again while every position of the model has moved less than this since they were last drawn (0.1 mm: far below a pixel, so the picture is the same; the search part, where the robot stands still, reuses every tile picture, the real part about one in eight); 0 = only for exactly the same state; None = always draw [row M324]
    "tile_every": 2,                # the three camera tiles are drawn in every this-many-th picture and held in between (2 = 15 tile pictures per second in a 30 frames per second video); the big picture, panel and clock still change every frame; 1 = every picture [row M325]
    # --- the fixed overview camera of parts 1 and 2: where it looks (m), distance (m), azimuth and elevation (deg). Chosen so that the bench with the beaker and hotplate, the robot at home and the ghost all show. [row M321]
    "overview_camera": {"lookat": (0.95, 2.0, 0.8), "distance": 3.6, "azimuth": 25.0, "elevation": -38.0},
}


# The safety filter plug-in (src/safety_filter_plugin.py; design plan section 16, Stage 4 build; decision rows SF-59 to SF-64). Plain words for every value.
SAFETY_FILTER_PLUGIN_CFG = {
    "surface_exemption": True,       # on/off [M1068, David Dec 28; PROVISIONAL branch build]: True = while the robot picks up or places an object, the surface it rests on or goes onto (and a lower one that passes the thickness test) is exempt from the margin for the wrist, hand, fingers and held object, which are speed-limited inside its danger zone to the slowest landing speed (min of PICK_PLACE_CFG slow_speed_m_s and place_creep_m_s); False = the margin rule of Dec 20 for every surface (M941)
    "uncertain_neighbours": True,    # on/off [M1074, David Dec 28; PROVISIONAL branch build]: True = during a pick or place (the window of surface_exemption), an estimated object that is not the target and not in its support stack is an uncertain neighbour: the wrist, palm, fingers and held object are exempt (no margin, no stop, no push; M1078, David Dec 28) and are speed-limited to the surface-exemption zone speed inside base + 3 sd; every other part keeps base + 3 sd. Needs surface_exemption True. False = the Dec 20 margin rule for every estimated object.
    "mode": "on",                   # text [SF-59, M379, task 4d5f item 7 (David, 2026-12-02)]: the one default of the filter, the same as the control loop's safety_filter_mode "on". "off" = the filter is not imported, not called, nothing recorded; "shadow" = the filter runs and is recorded but the robot still gets the RAW command; "on" = the robot gets the filtered command. Runner flag --safety-filter
    "hold_policy": "braking",  # text [SF-61, Part 2]: "braking" (default since Part 2) = a HOLD, or an error inside the filter, is a smooth stop along the braking S-curve (src/safety_filter/braking.py); "repeat_last_safe" = the old behaviour. Old text:  what is sent when the filter finds no safe pose: "repeat_last_safe" = the last command actually sent again. A smooth stop is not built (next week); the slot takes any function(last_sent, status, history) -> command
    "history_len": 300,             # ticks [SF-61]: how many recent ticks (raw, sent, status) the hold policy gets as history: 2 seconds at 150 Hz, enough for a slow-down policy to see the speed
    "out_dir": "data/safety_filter/plugin_runs",  # folder [SF-63]: where the recording <run name>.npz goes (git-ignored)
    "flush_every": 3000,            # ticks [SF-63]: the recording file is rewritten (temporary file, then rename) this often, so a crash loses at most this many ticks
    "max_minutes": None,            # wall-clock minutes [SF-64]: stop the run cleanly after this long (the recording is saved); None = no limit
    "hold_stop_s": None,            # simulated seconds [SF-64]: stop the run cleanly when the filter has held the arm (status not PASS and the command sent unchanged) this long in a row; None = never (the cat demo uses 5)
    "max_ticks": None,              # filter calls [SF-64]: stop the run cleanly after this many filter calls (the recording is saved); None = no limit
    "presend_step_limit": False,     # text switch [M940, David 2026-12-20]: True = the filter checks the step the arm can take (the source's command clipped, per joint, to the command bridge's speed limit per tick, max_joint_velocity_rad_s / source_hz = 3.33 mrad at 0.5 rad/s and 150 Hz; in mode "on" with the bridge on); False = the filter checks the whole gap between the last sent and the source's command in one tick (the old behaviour)
    # default False since 2026-12-20: checkpoint 1 closed-loop runs failed with it on (seeds 2 and 3); kept for David's decision
    "filter_from_measured": False,   # on/off [M1091, David Dec 29; PROVISIONAL trial, sim only]: True = in mode "on" the filter starts every tick from the arm's MEASURED joint angles (not from the last command it sent) and checks the command's whole lead over the measured pose: the source's command clipped per joint to filter_from_measured_lead_rad (the clip is applied even when presend_step_limit is False). The command the filter sends is then at most that lead from where the arm is, so it cannot run ahead of the arm. False = the filter starts from the last command sent (the old behaviour).
    "filter_from_measured_lead_rad": 0.030,   # rad [M1093, David Dec 29; PROVISIONAL, David's number, sim only]: only used when filter_from_measured is True: the most any joint of the command may lead that joint's MEASURED angle. The source's command is clipped per joint to measured +- this, and the filter checks that whole distance from the measured pose, so what is checked is what is sent. 0.030 rad (30 mrad) is about nine ticks of the bridge's speed (3.33 mrad per tick) and gives about the bridge's 0.5 rad/s in the arm (the arm follows a lead in about 60 ms; the 3.33 mrad lead of the first trial moved it at only 0.056 rad/s, row M1092). It does not depend on the ticks since the last call.
}


# SF-125 (David, 2026-11-24): the command bridge's joint buffer. mode "range" = the buffer of each joint is range_fraction of its own range on each
# side, capped at cap_deg (the buffer then limits joint range inside the bridge only: the sources see the targets they sent). mode "fixed" = the
# old 10-degree margin (MINK_CFG joint_margin_rad) on every joint, kept for the comparison runs. range_fraction and cap_deg are David's values
# (the decision-log row SF-125).
BRIDGE_BUFFER_CFG = {
    "mode": "range",
    "range_fraction": 0.05,
    "cap_deg": 10.0,
}

# The 30-layout measurement (task brief 2026-12-03; experiments/layouts30_generate.py; decisions-log M401). Fixed for every layout: the default bench, the left arm, the hotplate square
# to the bench edge, beaker mass 0.200 kg, the robot start spot as in TASK_CFG, the default config, safety filter on. Only the beaker and hotplate positions vary.
LAYOUT30_CFG = {
    "seed": 20261203,                    # count: the seed of the layout draws; the same seed gives the same 30 layouts [M401]
    "n_ranges": 6,                       # count: the gap range [floor, G_max] is split into this many equal ranges [M401]
    "per_range": 5,                      # count: layouts drawn in each gap range (6 x 5 = 30) [M401]
    "gap_floor_m": 0.05,                 # m: rule b, the least edge-to-edge gap between beaker and hotplate [M401]
    "edge_margin_m": 0.03,               # m: rule a, the margin added to each object's radius or half-width at every bench edge [M401]
    "depth_step_m": 0.01,                # m: rule c, the depth steps from the bench's front edge (1 cm) [M401]
    "band_fraction": 0.5,                # share of the peak score: a depth is in the band when its best score is at least this share of the peak (rule c) [M401]
    "band_region": "usable_strip",       # the base spots of the depth band and of rule d: "usable_strip" = the floor spots the stance sampler draws from in front of each usable edge (src/edge_sampling._edge_test), depth measured from the nearest usable edge (David 2026-12-03, M401 revised); "any_floor" = every floor spot, under the bench included (sensitivity only: the band then covers the whole bench) [M401]
    "band_points": 4,                    # count: grasp-band heights used for the grasp points (45 to 60 % of the beaker height in 4 steps, as BEAKER_CFG grasp_band) [M401]
    "sampler_margin_m": BENCH_STANCE_CFG["sampler_margin_m"],   # m: the sampler's edge margin, used by the front_strip reading only (BENCH_STANCE_CFG) [M401]
    "base_grid_m": 0.03,                 # m: the grid of base spots for the score and the reach tests (3 cm) [M401: a computing choice, not a physical one]
    "base_grid_m_quick": 0.06,           # m: the same for the quick test run only (never the layout file) [M401]
    "depth_window_m": 1.0,               # m: base spots searched this far around the object for the depth band (the A8 reach is about 0.9 m) [M401]
    "pair_window_m": 1.2,                # m: base spots searched this far around the pair's centre for the joint reach test (rule d) [M401]
    "pedestal_range": (0.05, 0.25),      # m: the pedestal heights searched by rules c and d (the brief) [M401]
    "pedestal_n": 9,                     # count: pedestal heights in that range [M401]
    "maps_dir": "data/reach_map_before_bench",  # the reach maps for rule d (the folder the 4d5f runs used) [M401]
    "direction_step_deg": 5.0,           # degrees: the directions scanned for G_max [M401]
    "distance_step_m": 0.02,             # m: the distances scanned for G_max [M401]
    "distance_max_m": 1.5,               # m: the largest beaker-to-hotplate centre distance scanned for G_max [M401]
    "gmax_grid_m": 0.20,                 # m: the grid of beaker positions (inside rule a) for the G_max scan [M401 revised 2026-12-03: the usable-strip base spots depend on where the bench is]
    "gmax_grid_m_quick": 0.80,           # m: the same for the quick test run only (never the layout file) [M401]
    "max_tries_per_layout": 20000,       # count: the draws allowed for one layout before the generator stops with an error [M401]
    # --- the background batch (task brief 2026-12-03, section 3; decisions-log M402) ---
    "runs_dir": "~/runs/layouts30",      # the folder for the batch's result files, outside the repo (expanded from the home folder) [M402]
    "cap_max_gb": 5.0,                   # GB: the most memory one layout's process (or pedestal spot's) may use (David 2026-12-03, replaces the 5.5 GB wait) [M402]
    "cap_headroom_gb": 0.7,              # GB: the cap is MemAvailable minus this, so the other sessions keep some room (David 2026-12-03) [M402]
    "cap_min_gb": 2.5,                   # GB: below a cap of this size the runner waits instead of starting (David 2026-12-03) [M402]
    "retry_cap_max_gb": 7.5,             # GB: the largest cap of the one retry of an oom_deferred layout, at the end of the batch (David 2026-12-03) [M402]
    "mem_check_s": 60,                   # s: how often MemAvailable is checked while the runner waits (David 2026-12-03) [M402]
    "pause_check_s": 30,                 # s: how often the PAUSE file is checked while the runner waits (brief section 3) [M402]
    "layout_timeout_s": 1800,            # s: wall-clock limit for one layout's run, recorded as "timeout" (brief section 3) [M402]
}


# Heuristic stance score (design_plan.md section 19; NOT WIRED into the robot). Every value PROVISIONAL until David reviews it.
STANCE_SCORE_CFG = {
    "base_margin_m": 0.01,           # m: base outline must clear other obstacles (in plan) by this; 0.01 m, the same as the path-in check (David 2026-12-09) [M495, M504]
    "sigma_m": 0.0,                  # m: position uncertainty of each object; 0 for the weight study [M488]
    "arm_max_reach_m": 0.663,        # m: the left arm's max reach = the farthest grasp the exact IK reached in the labelled data (David 2026-12-09; was 0.634 m, the arm model's value). A target beyond it is a hard fail. PROVISIONAL [M515]
    "overext_frac": 0.95,            # fraction of arm_max_reach_m: a pick or place target beyond this share of the max reach is a hard fail (over-extension, a backstop: the voxel rule does the real work; David 2026-12-09, decision a). [M517, M522]
    "voxel_sigma_m": 0.02,           # m: every reach-map voxel within this of a PICK target must be reachable in the pick's approach bin, or the stance is a hard fail (David 2026-12-09; default 2 cm; pick targets only for now, decision c) [M513, M516, M523]
    "elbow_positions": 12,           # count: elbow positions on the circle, 30 degree steps [M491]
    "arm_world_margin_m": 0.01,      # m: the safety filter's arm-vs-world margin (src/safety_filter/config.py MARGINS arm_world_m). Also the corridor's clearance to the bench top below the path (10 mm, PROVISIONAL) [M491, M512]
    "clearance_full_cost_m": 0.03,   # m: clearance at or above this costs 0; 3 x the margin [M497]
    "approach_step_deg": 10.0,       # deg: approach angles around the object [M493]
    "hand_half_width_m": 0.08422,    # m: the corridor's hand half-width = the LARGER of half the open fingertip span (0.04137 m) and the palm plate's radial reach (0.08422 m, arm_model.json palm_plate_radial_m), so the corridor covers the palm (David 2026-12-09). [M493, M514, M518]
    "planning_held_kg": 0.25,        # kg: held weight when not measured (the load term's reference) [M494]
    "load_ref_lever_m": 0.5,         # m: the load term's reference lever arm [M494]
    "camera_max_hidden": 0.40,       # fraction: hard fail above this share of an object's outline hidden (David 2026-12-09, decision e: back in score v2) [M496, M524]
    "place_proxy_margin_m": 0.02,    # m: the place proxy's voxel margin (every voxel within it reachable for every place target, in one approach bin) [M533 PROPOSED, experiments/place_proxy_study.py]
    "place_proxy_min_run_bins": 1,   # count: the place proxy needs this many adjacent approach bins with every place target reachable (1 = any bin) [M533 PROPOSED]
    "camera_rays": 20,               # count: rays per object outline [M496]
    "pedestal_step_m": 0.02,         # m: pedestal grid for the search [M499]
    "search_base_step_m": 0.05,      # m: base spots every 5 cm [M500]
    "search_heading_step_deg": 5.0,  # deg: headings in 5 degree steps [M500]
    "search_keep_best": 300,         # count: the full score is computed on the best 300 stances, ordered by their largest target distance (v2 pre-filter, M519; was by reach score, M500) [M500, M519]
    "rescore_pos_m": 0.10,           # m: neighbourhood re-score, +-10 cm [M500]
    "rescore_heading_deg": 10.0,     # deg: neighbourhood re-score, +-10 degrees [M500]
    "rescore_height_m": 0.04,        # m: neighbourhood re-score, +-4 cm height [M500]
    "speed_full_search_s": 2.0,      # s: full search target [M501, PROVISIONAL]
    "speed_rescore_s": 0.1,          # s: neighbourhood re-score target [M501, PROVISIONAL]
}

# The stance optimizer (cross-entropy method on score v2). PROPOSED 2026-12-09 (M527, M528): David to decide. Values are the agent's proposal.
STANCE_TWIN_CFG = {                      # the cheap batched twins of the calc rules (src/stance_twins.py; M535, PROPOSED 2026-12-10)
    "voxel_m": 0.015,                    # m: the distance fields' voxel (nearest-voxel lookup); 1.5 cm: the twins' error is set by validation (speed: the field build)
    "surface_spacing_m": 0.01,           # m: the robot's and the fixtures' surface samples, about this far apart (the gaps are in the validation error)
    "bounds_lo": [-1.1, -0.1, 0.0],      # m: the world field's box (x, y, z); covers the stance region and the robot's reach
    "bounds_hi": [1.1, 2.1, 1.6],        # m: the same, upper corner
    "tighten_m": {"body": 0.0070, "home": 0.00516, "placed": 0.00684, "view": 0.0},   # m (view: margin fraction): added to the real thresholds so no twin passes a stance the real rule fails. Set from experiments/stance_twins_validate.py on 5,500 stances (data/stance_optimizer/twin_validation.json): violations 67 / 28 / 4 untightened, 0 tightened; over-strict after tightening 7.9 % / 3.9 % / 1.3 % (body / home / placed). View and path: 0 violations, 0 over-strict. M535
}

OPTIMIZER_CFG = {
    "final_calc_cap": 400,       # count: the real calc calls the final ranking may make per layout (the walk down the ranking; M532/M535); the record says if the cap was reached
    "cloud_size": 300,                 # count: stances drawn per round [M527 PROPOSED]
    "elite_frac": 0.10,                # the share of the cloud kept to refit the Gaussian (the best 10 %) [M527 PROPOSED]
    "max_rounds": 25,                  # count: the most rounds [M527 PROPOSED]
    "stop_sd_xy_m": 0.002,             # m: stop when the spread of x and of y is below this [M527 PROPOSED]
    "stop_sd_heading_deg": 0.5,        # deg: stop when the heading spread is below this [M527 PROPOSED]
    "stop_sd_pedestal_m": 0.005,       # m: stop when the pedestal spread is below this [M527 PROPOSED]
    "heading_init_sigma_deg": 15.0,    # deg: the sampler's heading spread for the start cloud (= sampler_heading_sigma_deg, M301) [M527 PROPOSED]
    "fallbacks": 5,                    # count: the ranked distinct stances kept after the best [M527 PROPOSED]
    "fallback_min_xy_m": 0.02,         # m: a fallback is distinct from the others if its base is this far away, or its heading differs by fallback_min_heading_deg [M527 PROPOSED]
    "fallback_min_heading_deg": 5.0,   # deg: see fallback_min_xy_m [M527 PROPOSED]
    "region_y_span_m": 0.9,            # m: the start cloud draws base y from the edge margin up to this far out in front [M528 PROPOSED]
    "time_target_s": 2.0,              # s: the full search target (speed_full_search_s, M501) [M501 PROVISIONAL]
    "seed_base": 1,                    # the seed of a layout's search is seed_base + layout index (reproducible) [M527 PROPOSED]
}

# The perception stand-in (design plan section 18; rows M472-M485, M549). Read by src/perception/ only.
# All values are PROVISIONAL starting values from David's Dec 8 design, except the rows marked M549 (new, for David to review).
# The pixel values are for a reference object whose visible box is ref_box_px across; they scale with box size / ref_box_px.
PERCEPTION_CFG = {
    "source": "sim_truth",           # which world model feeds the stance score: "sim_truth" = the simulator's true object positions (today, default); "perception" = the stand-in chain. [M549 PROVISIONAL, David to review]
    "offset_px": 3,                  # px: steady error per object (a 2-D random offset, sd of this value), redrawn only after a big viewpoint change. Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M475]
    "wobble_px": 2,                  # px: random error drawn again every frame (sd). Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M475]
    "detector_edge_independent_frac": 0.5,   # fraction [M988, PROVISIONAL, to be replaced by the GroundingDINO calibration]: the share of the per-look wobble variance (wobble_px) that is drawn separately for each of the four box edges; the rest (1 minus this) moves the whole box, with the steady offset and the blur. The total sd per edge stays wobble_px x scale. Why: David's Dec 21 brief: a real detector's edges do not move rigidly; half and half is a first guess.
    "glass_factor": 1.5,             # count: the error is multiplied by this for clear glass (the beaker). Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M475]
    "blur_px_per_mps": 10.0,         # px per (m/s): motion-blur error sd = this times the camera speed (1 px per 0.1 m/s). Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M475]
    "redraw_angle_deg": 10.0,        # deg: the steady offset is drawn again when the viewing direction has turned more than this since it was drawn. Also the "same viewpoint" test in fusion. [PROVISIONAL (Dec 8 design, section 18), row M475; fusion row M479]
    "redraw_move_m": 0.3,            # m: the steady offset is drawn again when the camera has moved more than this since it was drawn. Also the "same viewpoint" test in fusion. [PROVISIONAL (Dec 8 design, section 18), row M475; fusion row M479]
    "miss_full_px": 400,             # px: a visible object of at least this many pixels is always detected. Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M476]
    "miss_none_px": 50,              # px: a visible object below this many pixels is never detected. Between this and miss_full_px the detection chance rises linearly. Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M476]
    "miss_curve": "linear",          # text: the shape of the detection chance between miss_none_px and miss_full_px. Only "linear" is built. Why: the shape is open in section 18.7; linear is the simplest. [M549 PROVISIONAL, David to review]
    "false_alarm_rate": 0,           # count per frame: false detections. Why: David's Dec 8 value, none for now; any value above 0 is refused until it is built. [PROVISIONAL (Dec 8 design, section 18), row M476]
    "rate_hz": 5,                    # Hz (detections per second of sim time). Why: David's Dec 8 value, like a running network. [PROVISIONAL (Dec 8 design, section 18), row M477]
    "delay_s": 0.15,                 # s: a detection is usable this long after the image was taken. Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M477]
    "ref_box_px": 60,                # px: the box width (the longer side) of the reference object the pixel values above are for. Errors scale with box size / ref_box_px. Why: a guess for a beaker seen at mid range; open. [M549 PROVISIONAL, David to review]
    "gate_sigma": 3,                 # count of standard deviations: an object claims the sightings inside this many sigmas of its own uncertainty. Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M480]
    "confirm_sightings": 3,          # count: a maybe-new object is confirmed after this many sightings. Why: David's Dec 8 value. [PROVISIONAL (Dec 8 design, section 18), row M480]
    "seed_offset": 7001,             # count: the detector's random seed is the run seed plus this, so its numbers differ from other random streams in a run. Why: a fixed number; any value works. [M549 PROVISIONAL, David to review]
    "box_bias_coef": 0.25,           # count (times the object's radius, over the range): the box centre of a round object is pulled along the line of sight by about this x radius / range (the silhouette's top and bottom rims differ in perspective). It is added to the sigma of a known kind, in quadrature with the pixel part. Why: the largest value in a cylinder model at 10 deg grazing (0.23 x r / R at R 0.3 to 1.8 m; docs/reports/20261214_locator_uncertainty.md). PROVISIONAL. [row M710]
    "occlusion_coef": 0.577,         # count: the box centre's extra pixel sd (the occlusion term) is this x half the larger shortfall (px) of the seen box against the box an unobstructed object of this kind would have there (arms in front cut the box short; a hidden strip of d px moves the centre by at most d / 2). 0 = off. Why: 1 / sqrt(3), the sd of a centre that is anywhere within the +-d/2 bound (uniform); on the study's sightings 0.5 to 1.0 give the same coverage (98 to 99 percent, every cell at least 96.7 percent) and it changes the median sigma by 0.3 percent (docs/reports/20261220_0400_ghost_calibration.md). PROVISIONAL. [row M901]
    # ---- Step 3b (Dec 20, David's brief; visible-feature positioning, rows M983 to M985; PROVISIONAL, sim not run) ----
    "visible_features": True,       # on/off [M983, rule replaced by M986, PROVISIONAL]: True (default): the beaker's position is fitted to the box edges that are clearly visible (the catalogue cylinder's projected rim circles must match them), instead of the box centre. An edge cut off by the image border counts as hidden, like one hidden by an arm; a cut on any side is used. The sd is the old path's sigma at the fitted point. With fewer than visible_feature_min_edges edges left the box-centre position is kept and its sd widened (occlusion_coef, M901, now also for the part the image border cuts off). False: the old centre path with the occlusion term (M901), as before. Why: David's Dec 20 decision (visible-feature positioning); on the 300 noise-free study positions the median error is 5.8 mm (cut by the image edge) and 1.1 mm (not cut), against 60 mm and 4.6 mm for the box centre.
    "visible_feature_tol_px": 1.84,  # px [M984, rule replaced by M986, PROVISIONAL, David to review]: an edge agrees with the catalogue model when it is within this many pixels after the fit, and an edge within this many pixels of the image border counts as cut off by it. Why: the 99th percentile (0.844 px) of the largest edge residual after the fit, over the 242 noise-free study positions that no image border and no hotplate hides, plus 1 px. The gap is pixel rounding (+-0.5 px a side), not a convention mismatch (docs/mpvi_decisions.md M986).
    "visible_feature_min_edges": 3,  # count [M986, PROVISIONAL, David to review]: the fewest box edges a fit may use. Why: two unknowns (x, y), and a third edge is the only way to see that one edge is hidden (the fit then disagrees); with fewer the box-centre position is kept and its sd widened.
    "visible_feature_edge_tol_frac": (0.080, 0.088, 0.085, 0.071),  # fraction of the box's longer side, per edge (left, top, right, bottom) [M987, PROVISIONAL, David to review]: an edge agrees with the catalogue model when its residual after the fit is within the larger of visible_feature_tol_px and this x the model box's longer side. Why: David's Dec 20 D1: 3 x the measured per-look jitter of the edge. Measured on 242 clear, uncut study positions with the stand-in's noise on (200 looks each): the raw per-look edge jitter is 0.050 x the longer side for every edge, but the whole box moves together, so the fit absorbs most of it; what is left after the 4-edge fit is 0.0266, 0.0293, 0.0282, 0.0237 x the longer side (sd, left, top, right, bottom; re-measured Dec 21 under the M988 noise, half of the wobble variance independent per edge; was 0.0123, 0.0126, 0.0129, 0.0076 with the whole-box shift only), and 3 x that is entered here. (docs/mpvi_decisions.md M987, M988.) The steady offset is not in these numbers.
    "visible_feature_border_tol_px": 0.5,  # px [M988, PROVISIONAL]: an edge counts as cut off by the image border only when the seen edge lies on the border within this many pixels (the stand-in cuts its box to the image after the noise). Why: David's Dec 21 brief; replaces the 3-sd border margin of M987.
    "shifted_box_covariance": False,  # on/off [M997, PROVISIONAL]: False (default): the live per-look position covariance is the straight-line (linear) covariance of the fit (edge_covariance), as before M988. True: the shifted-box (unscented transform) covariance of M988 is used instead; kept for offline studies only. Why: David's Dec 21 evening decision (A8): the live covariance goes back to the linear one.
    "visible_feature_edge_corr": ((1.0, 0.0, 1.0, 0.0), (0.0, 1.0, 0.0, 1.0), (1.0, 0.0, 1.0, 0.0), (0.0, 1.0, 0.0, 1.0)),  # 4 x 4, order left, top, right, bottom [M987, PROVISIONAL]: the correlation of the edges' per-look errors. Why: measured (stand-in, 242 positions x 200 looks): left-right 1.000, top-bottom 1.000, left-top -0.003 (taken as 0): the detector moves the whole box.
    "visible_feature_raster_px": 0.29,  # px [M987, PROVISIONAL]: sd of the rounding of a box edge to the pixel grid, added to every used edge, independent between edges, in the position covariance. Why: 1 / sqrt(12) = 0.289 px (an edge uniformly within +-0.5 px); it also keeps the covariance finite, because the measured edge errors are fully correlated in pairs.
    "camera_housing_geoms": ("eagle_cam_body_box",),  # geom names (MuJoCo geom names, a tuple of strings) [M989 amended, David Dec 21]: the robot geoms that are the camera's own housing; they are never known occluders, whatever their position. What it does: the source drops these shapes, and any robot shape whose volume contains the camera's optical centre, from the known occluders (src/perception/known_occluders.py drop_camera_shapes). Why: the housing sits at the camera, so its box would cover the whole image and predict every edge hidden.
    "depth_min_clear_px": 50,       # count of pixels [M993, PROVISIONAL, David Dec 21]: the depth of an unsettled object is used only when at least this many central-box depth pixels are free of known occluders; a reading with fewer is skipped (the bench-plane path is used instead). Why: a guess, a few percent of the central part of the beaker's box at working range, enough that the median is not decided by a few edge pixels; to be tuned on the rendered images.
    "known_occluders": True,        # on/off [M989, PROVISIONAL, David Dec 21]: True: the occlusion of the beaker is predicted from what the robot knows (its own arm and hand links at the sensed joints, the lab map's fixtures, the world model's objects with catalogue shapes; src/perception/known_occluders.py): an edge of the expected outline a known occluder overlaps counts as hidden whatever the overlap, and the sd is widened by the covered strip with the occlusion rule (occlusion_coef, row M901). False: only the edge-cut tolerance and the border decide. Why: David's Dec 21 decision.
    "visible_feature_max_shift_m": 0.2,  # m [M984, PROVISIONAL]: the feature fit may move the base at most this far from the centre estimate; a bigger move is refused and the old path is used. Why: a guess; the centre error on the synthetic cut cases is 2 to 4 cm, so 20 cm is far outside it.
    "box_kinds_footprint": True,    # on/off [M1075, David Dec 28; PROVISIONAL, branch hotplate-camera]: True = the locator's box-centre correction (the M710 bias term and the visible-edge fit) also covers box-shaped catalogue kinds (the hotplate and the other box kinds), using the catalogue footprint, facing unknown: square to the bench. False = box kinds are located by the box centre only, as before (the bias term needs this on too: with False known_footprint is not used for boxes).
    # ---- Item 2e (Dec 14 run, David): fast-check trigger on the beaker estimate. Not wired: the fast check (design plan 17.7 tier (b)) is not built. PROVISIONAL. ----
    "fastcheck_shrink_frac": 0.20,   # fraction (20 %): the fast check re-runs when the beaker's sigma falls to 80 % or less of its value at the last fast check. Why: David's Dec 14 brief, a guess of the threshold. PROVISIONAL [row M750]
    "fastcheck_move_m": 0.010,       # m (10 mm): the fast check re-runs when the beaker's estimate has moved more than this since the last fast check. Why: David's Dec 14 brief. PROVISIONAL [row M751]
    # The "same viewpoint never triggers" rule uses redraw_angle_deg and redraw_move_m above (fusion's own same-viewpoint test, row M752): no new numbers.
    # ---- Item 2c (Dec 14 run, David): the detector reports every object of a KNOWN kind in view, like an open-vocabulary detector (GroundingDINO-like), with per-kind errors. PROVISIONAL. ----
    "known_kinds": (BEAKER_ID, HOTPLATE_ID),   # the kinds the stand-in detector reports (its open-vocabulary prompt set): every object of these kinds in view is reported; unknown things are not. The kinds are the scene's labelled objects that map to OBJECT_CATALOG kinds (bench_top is a surface, not an object, so it is not one). Why: the scene bodies that have a kind (src/perception/camera_frames.py). PROVISIONAL, for David to decide (the prompt set is open). [row M720]
    "kind_bodies": {HOTPLATE_ID: HOTPLATE_BODY},   # the scene body of each known kind other than the beaker (the beaker's body is BEAKER_CFG["body"]). Why: the hotplate's body name in models/objects/hotplate.xml. [row M720]
    # ---- Fusion of the other known kinds (rows M921 to M923, 2026-12-20; PROVISIONAL) ----
    "fixed_kinds": (),    # WITHDRAWN (David, Dec 24; row M1024 withdraws M922, built as row M1043): no kind is "fixed" any more and nothing reads this key. Every known kind, the hotplate included, gets the spot test, the look request and the look routine like the beaker. It was (HOTPLATE_ID,) (row M922). Kept as an empty tuple only so that experiments/perception_kinds_test.py check 1 (which still pins the old rule) finds the key.
    "floor_z_m": 0.0,                # m: the floor's height in the room frame (the lab map's floor is z = 0). Used as the third candidate support surface of a beaker sighting (src/perception/source.py _sighting). Why: the floor is a possible support when the beaker is not on the bench or the plate [M994, David Dec 21]. Not a tuned number.
    "hotplate_from_perception": False,   # on/off: False (default) = the world model's 'hotplate' entry stays the simulator's truth fixture (the stance search, the place height and the grounding use it) and the fused hotplate estimate is only logged (perception_kinds_log.csv); True = once the fused hotplate estimate is confirmed, it overwrites the entry's position x and y (the height stays the entry's, a fixture's top centre; the entry's properties and phrases are kept, its catalog geometry is rebuilt at the new position, found becomes "detector"). Why: David's brief, 2026-12-20; the switch is off until the estimate is trusted. PROVISIONAL [row M923]
    "hotplate_from_camera": True,    # on/off: True = in a run with the perception source, the world model has NO 'hotplate' entry until the object recognizer and locator have confirmed the hotplate (the simulator's truth fixture is not written); once confirmed, the entry's x and y come from the fused estimate, its top is the bench top plus the catalogue height, its facing is unknown (no "quat": nothing in the object recognizer stand-in measures the hotplate's yaw), the size is the catalogue's. A step that names an object not yet in the world model first sweeps the neck (no driving), and a step whose object is still unfound is skipped (rows M1063 to M1066). False = the old behaviour (the truth fixture is written at once). The stance search is not affected (it reads truth by its own setting, row M931). Why: David's Dec 25 Shabbat brief, part 2. PROVISIONAL [rows M1063 to M1066]
    # Per-kind errors (row M721): the same keys as the top-level values above (offset_px, wobble_px, miss_full_px, miss_none_px). A kind not listed uses the top-level values.
    # The beaker's entries equal the top-level values (checked by experiments/perception_kinds_test.py); the hotplate's equal them too (row M920, PROVISIONAL: the beaker without the glass factor).
    "per_kind": {
        "beaker": {
            "offset_px": 3,          # px: steady error (sd), the same as the top-level offset_px (David's Dec 8 value; clear glass). [row M721]
            "wobble_px": 2,          # px: error drawn each frame (sd), the same as the top-level wobble_px (David's Dec 8 value). [row M721]
            "miss_full_px": 400,     # px: always seen at this many pixels, the same as the top-level miss_full_px. [row M721]
            "miss_none_px": 50,      # px: never seen below this many pixels, the same as the top-level miss_none_px. [row M721]
        },
        "hotplate": {
            # Row M920 (David's brief, 2026-12-20; PROVISIONAL; supersedes the hotplate guesses of row M721 of 2, 1, 200 and 25): the hotplate's noise equals the beaker's
            # values WITHOUT the glass term. The beaker's own errors are these four values times glass_factor 1.5 (the detector applies glass_factor to the glass kinds only), so the hotplate gets the same four
            # numbers and no factor. To be measured on the real network.
            "offset_px": 3,          # px: steady error (sd) for the hotplate; the beaker's value, no glass factor. [row M920]
            "wobble_px": 2,          # px: error drawn each frame (sd) for the hotplate; the beaker's value, no glass factor. [row M920]
            "miss_full_px": 400,     # px: always seen at this many pixels for the hotplate; the beaker's value. [row M920]
            "miss_none_px": 50,      # px: never seen below this many pixels for the hotplate; the beaker's value. [row M920]
        },
    },
}

# Perception-side catalogue of furniture (Step 3a, David, Dec 20; rows M980 to M982; PROVISIONAL). The shape and tags of OBJECT_CATALOG
# (src/safety_filter/config.py) are the safety filter's and are not changed here. The locator (src/perception/locator.py known_height,
# known_radius) reads these entries when a kind is not in OBJECT_CATALOG, with the same keys. The sizes are read from the scene file
# models/scenes/chemistry_lab.xml (the body's geoms; checked by experiments/perception_catalogue_furniture_test.py). Heights are from the floor:
# the lowest geom's bottom to the highest geom's top. Nothing else reads these entries yet: neither kind is in PERCEPTION_CFG known_kinds,
# so the detector does not report them and the world model gets no entry (the known-kinds list is David's decision, row M924).
PERCEPTION_KIND_CATALOG = {
    "lab_stool": {
        # Row M980. The seat is the widest part above the floor (radius 0.22 m, the seat's top at 0.49 m); the feet reach 0.27 m but sit low.
        # The post's bottom is the lowest geom (z 0.00 from the body origin), so the stool stands on the post: height 0.49 m.
        "shape": "cylinder", "radius_m": 0.22, "half_height_m": 0.245, "centre_above_bottom_m": 0.245,
        "body": "lab_stool", "graspable": False, "round": True, "allowed_contact": False,
        "source": "models/scenes/chemistry_lab.xml body lab_stool: seat cylinder size 0.22 0.04 at z 0.45 (top 0.49); post z 0.00 to 0.46; feet capsules to 0.27 m radius at z 0.03 to 0.07",
    },
    "rolling_cart": {
        # Row M981. Box of the cart's footprint including the wheels (wheel radius 0.06 m at x 0.55, y 0.35 gives 0.61 by 0.41 m). The lowest
        # geom is the leg bottoms at z 0.00 m from the body origin (the wheels' bottoms are at 0.03 m, higher), and the top is at 0.88 m, so the
        # height is 0.88 m; the box is centred at mid-height (0.44 m).
        "shape": "box", "half_m": (0.61, 0.41, 0.44), "graspable": False, "round": False, "allowed_contact": False,
        "body": "rolling_cart",
        "source": "models/scenes/chemistry_lab.xml body rolling_cart: top box 0.6 by 0.4 at z 0.85 (top 0.88); leg cylinders size 0.02 0.42 at z 0.42 (bottom 0.00); wheels cylinder radius 0.06 at x +-0.55, y +-0.35, z 0.03 to 0.07",
    },
}
# Chairs (Step 3a): no chair is in models/ or scenes/ (searched 2026-12-20), so no chair entry; a chair needs its model first.

# Robot moves things (Step 2d-1, David, Dec 20; rows M946 accidental push, M947 held object). Read by src/perception/robot_moves.py only.
# Nothing here was fixed by David except the wording of the task: every value is PROVISIONAL (chosen by the agent, not from data, sim not run).
ROBOT_MOVES_CFG = {
    # PROVISIONAL [M946]. N, total gripper squeeze (the closing actuator force, sign flipped; the gripper has one actuator for both fingers).
    # A finger PRESSES an object when the squeeze is at least this AND the pad is on the object (within its catalogue footprint plus contact_margin_m).
    # Why this value: the same magnitude as HOLD_STILL_CFG squeeze_threshold_N (2 N), so one squeeze number is used everywhere in the sim.
    "press_squeeze_N": 2.0,
    # PROVISIONAL [M946, M947]. m, margin added to the catalogue radius or footprint (and to the height span) for "the pad is on the object".
    # Why 1 cm: a fingertip touches a surface a few mm outside the catalogue shape; 1 cm keeps the test forgiving without catching a pad that is clearly beside it.
    "contact_margin_m": 0.01,
    # PROVISIONAL [M947]. N, squeeze that must be held for the hold (held object) and that a drop is judged by: a squeeze below this is "pressure dropped".
    # Why 2 N: as press_squeeze_N; the same sim placeholder as HOLD_STILL_CFG. Recalibrate on hardware.
    "hold_squeeze_N": 2.0,
    # PROVISIONAL [M947]. s, the grasp evidence (fingers in the width range, squeezing, pad on the object, fingers stopped) must hold this long before "held" is set.
    # Why 0.1 s: the same time as HOLD_STILL_CFG holding_confirm_ticks (15 ticks at 150 Hz), so the two rules agree on the confirm time.
    "grasp_confirm_s": 0.1,
    # PROVISIONAL [M947]. m, the sd (the 1-sigma position uncertainty) of an object held in the hand. It is FIXED: it does not grow with the travel of the hand.
    # Why 5 mm: the hand's pose is sensed (joint encoders), so the only error left is the grip slipping on the object; 5 mm is a first guess, not measured.
    "slip_sd_m": 0.005,
    # PROVISIONAL [M947]. m, a sighting of the held object further than this from the hand-predicted position is a SLIP (the object is away from the hand).
    # Why 5 cm: about the beaker's radius (3.5 cm) plus the slip sd and a margin; a sighting this far is not the object in the fingers.
    # NO LONGER READ by robot_moves.py since M1004 (the sighting slip rule uses slip_looks_n and slip_gate_sigma).
    "slip_check_m": 0.05,
    # PROVISIONAL [M1001]. m, the release's sd in the squeeze direction and in the vertical (pad height) direction, "near zero" (David, Dec 21):
    # the closing fingers centre the object in the squeeze direction and the support height fixes the vertical one. Unit: metres (1 sd).
    # Why 1 mm: the sim's grip noise (PICK_PLACE_CFG drop_margin_m comment).
    "grasp_centred_sd_m": 0.001,
    # PROVISIONAL [M1004]. count, the sightings alone declare a slip of a firmly held object only after this many consecutive looks disagree (David, Dec 21).
    # Unit: looks in a row. A single disagreeing look is logged ("camera_disagrees") but does not drop the object.
    "slip_looks_n": 3,
    # PROVISIONAL [M1004]. count of sd, a look disagrees with the hand when it places the object further than this many of the look's own sd from the
    # hand-predicted position (David, Dec 21: 3 sd). Unit: sd multiples (dimensionless).
    "slip_gate_sigma": 3.0,
    # PROVISIONAL [M947]. m, the fingers closed this far PAST the travel measured at the grasp count as closed past the object's width: a drop.
    # Why 3 mm: the same margin as the drop monitor (PICK_PLACE_CFG drop_margin_m), well above the 1 mm grip noise.
    "past_width_m": 0.003,
    # PROVISIONAL [M947]. m, the fingers opened this far past the travel measured at the grasp count as the hand OPENING: a release, not a drop.
    # Why 5 mm: more than the 3 mm grip noise and the 3 mm open margin of the gripper events (PICK_PLACE_CFG open_reached_margin_m).
    "release_open_m": 0.005,
    # PROVISIONAL [M946]. m, the object must have moved this far with the pad before a press counts as a PUSH (it is then unsettled).
    # A finger that closes on a resting object, or touches it without moving it, is not a push: the object stays settled.
    # Why 5 mm: the sim's grip noise is about 1 mm (PICK_PLACE_CFG drop_margin_m comment); 5 mm is clearly a shift, not noise.
    "push_min_m": 0.005,
    # PROVISIONAL [M946]. Number of sd that must reach back to the old spot after a push, and down to the floor after a drop:
    # sd = max(sd, distance / reach_sd_n), so 2 sd = the distance. Why 2: the task's wording ("2 sd reaches back"); a 2-sigma reach is the 95 % reach.
    "reach_sd_n": 2.0,
    # PROVISIONAL [M946]. Number of consecutive resting depth sightings that make an unsettled object settled again (task wording, David Dec 20).
    # Why 3: the task's N=3; three sightings in a row near one spot is the least that rules out a single noisy frame.
    "settle_count": 3,
    # PROVISIONAL [M946]. m, the resting sightings must all lie within this distance of each other (task wording, David Dec 20).
    # Why 1 cm: the task's "small radius"; the depth locator's own sd for the beaker is a few mm at the camera's range.
    "settle_radius_m": 0.01,
    # PROVISIONAL [M992]. m, margin of the gripper-target rules: the gripper target (the finger travel the robot commanded) must be tighter
    # than the finger travel by more than this to count as closing on the object (grasp), and more open by more than this to count as opening (release).
    # Why 1 mm: the held hand's target did not change at all while holding in the seed 1-3 logs of the diagnostic run (largest step-to-step change
    # 0.0 m at the log's 0.1 mm resolution, so the wobble is below 0.1 mm), and 1 mm is the sim's grip noise (the 1 mm grip noise that the
    # PICK_PLACE_CFG drop_margin_m comment gives). Recalibrate on hardware.
    "target_margin_m": 0.001,
}

# ----------------------------------------------------------------------------------------------------------
# Step 2e-1 (David, Dec 20): the look result, "moved" and "lost" (src/perception/look_result.py; rows M948 to M953). PROVISIONAL, sim not run.
# It replaces PERCEPTION_CFG moved_empty_sightings (the 5-empty-looks rule, row M481, removed by M948).
LOOK_CFG = {
    # PROVISIONAL [M951]. deg, the camera's viewing angle above the work surface must be at least this for a look to count as CLEAR.
    # A shallower (grazing) view cannot see the object's base footprint well enough to judge it. Why 20 deg: the task brief's value (David, Dec 20); not measured.
    "min_view_angle_deg": 20.0,
    # PROVISIONAL [M952]. m, an unknown sighting of the same kind this close to a known object (a) asks for a look at that object (trigger), and (b) is the
    # "nearby unknown sighting" that a clear look on a bare spot reads as a MOVE. Why 0.15 m: about two beaker diameters (7 cm each); a beaker pushed or carried a short way stays inside it. Not measured.
    "near_m": 0.15,
}

# The look routine at run time (Step 2e-2, David, Dec 20; rows M960 to M969; src/perception/look_routine.py and source.py). Every value below
# is PROVISIONAL except zone_sd_mult (David's brief, "estimate plus or minus 2 sd").
LOOK_ROUTINE_CFG = {
    # The object's uncertainty zone is its estimate plus or minus this many sd (horizontal), plus its base footprint. Unit: sd count. David's brief, Dec 20 [row M960].
    "zone_sd_mult": 2.0,
    # m: the spacing of the grid of points that stands for the zone when the look is checked. Why: 1 cm is finer than the 2 cm cells of the look study;
    # the zone of a beaker is about 10 cm across, so this gives about 100 points. PROVISIONAL [row M961].
    "zone_step_m": 0.01,
    # m: the depth at a zone point must agree with the bench plane (or the surface it stands on) to within this for the point to count as bare.
    # Why: the depth noise model of the stand-in is a few mm at 0.5 m; 2 cm leaves room for it. PROVISIONAL, not measured [row M962].
    "depth_tol_m": 0.02,
    # s: the most time the episode waits for the final looks at the plan's end (after the plan has finished), then it ends with the result it has. PROVISIONAL, from David's brief (e.g. 10 s) [row M967].
    "final_look_max_s": 10.0,
    # count: how many times a look is tried again after the arm has been sent to its safe pose because the arm blocked the view. 1 = one retry; no spiral search. PROVISIONAL [row M964].
    "blocked_retry_max": 1,
    # s: the wait before a partial look (not clear, not blocked by the arm) is made again. Why: the detector frames come every 0.1 s, so 0.2 s is every second frame, a short pause for a hole or a glare to pass. PROVISIONAL, not measured [row M970].
    "partial_retry_cooldown_s": 0.2,
    # count: how many times a partial look (not clear, not blocked by the arm) is made again for one trigger, until a clear look settles it. Why: a cap so a spot that never clears does not keep the camera looking; 10 at 0.2 s is about 2 s. PROVISIONAL, not measured [row M970].
    "partial_retry_max": 10,
}

# The stance search's object source (row M931, step 1e; PROVISIONAL, for David to review). Read by src/stance_select.py apply_stance_selection only.
STANCE_SEARCH_CFG = {
    "source": "oracle",              # text: which world the stance search reads. "oracle" = the simulator's true object positions, exactly as before (default; a labelled stand-in, not the robot's knowledge). "world_model" = the world model as the perception switch builds it (PERCEPTION_CFG source): with the switch OFF that is the same truth, so the results are the same as "oracle"; with the switch ON the beaker must be in the knowledge base first (row M932), else the search stops and says the survey must run first. Why: to let the search use only what the robot has seen, once the survey exists. [M931 PROVISIONAL, David to review]
}

# ----------------------------------------------------------------------------------------------------------
# Depth locator for objects of unknown size or kind (design plan 18.12; src/perception/depth_locator.py; rows M910 to M915).
# NOT WIRED into PerceptionSource (no opt-in switch is added: the unknown-kind path needs the depth image in the frame, which is more than a few lines).
# Every value PROVISIONAL. The same-viewpoint thresholds are PERCEPTION_CFG redraw_angle_deg and redraw_move_m (no new numbers).
# ----------------------------------------------------------------------------------------------------------
DEPTH_LOCATOR_CFG = {
    "center_frac": 0.5,              # fraction: the depth is the median inside the central part of the box, this share of the box width and height (0.5 = the central 50 percent in each direction). Why: keeps the box edges, where the depth jumps to the background, out of the median. PROVISIONAL. [row M910]
    "sigma_base_m": 0.01,            # m: depth noise sd at zero range. Why: a guess for a consumer stereo camera at short range. PROVISIONAL. [row M911]
    "sigma_per_m": 0.005,            # m per m of range: the depth noise sd grows by this per metre of range (0.5 percent of range). Why: a guess. PROVISIONAL. [row M911]
    "radius_sigma_frac": 0.30,       # fraction: the radius estimate's own sd, this share of the radius (in quadrature with the depth noise). Why: a guess; the box width of a round object is its diameter only if the view is side-on. PROVISIONAL. [row M912]
    "disagree_sd": 2.45,             # count of combined sd: the depth estimate and the catalogue estimate disagree beyond this distance (2.45 = sqrt(5.99), the 2-D 95 percent line). PROVISIONAL. [row M914]
}

# ----------------------------------------------------------------------------------------------------------
# Viewpoint plan for the look (design plan 14.5; src/viewpoint_plan.py; rows M850 to M859). A planning module only: NOT wired into the episode.
# Every value PROVISIONAL (David has not decided the look; M580 is DECIDED but NOT BUILT, and wiring it is a separate decision).
# ----------------------------------------------------------------------------------------------------------
VIEWPOINT_CFG = {
    "surface_suffixes": ("_top", "_worktop"),   # map fixture names that are work surfaces (the bench top, the back counter top, the fume hood's worktop); [row M851, PROVISIONAL]
    "surface_top_min_m": 0.4,        # m: a work surface's top is at least this high above the floor (below: a shelf or a seat). Same value as src/usable_edges.py TOP_MIN_M. [row M851, PROVISIONAL]
    "surface_top_max_m": 1.2,        # m: and at most this high (above: a wall or a tall unit). Same value as src/usable_edges.py TOP_MAX_M. [row M851, PROVISIONAL]
    "coverage_min": 0.95,            # share of each work surface's area the eagle camera must see (David's brief, item 5d). Checked on the cell grid below. [row M852, PROVISIONAL]
    "cell_check_m": 0.02,            # m: the cell size of the check (the same 2 cm cells as the look study, docs/reports/20261213_1205_look_coverage.md). [row M852, PROVISIONAL]
    "cell_select_m": 0.10,           # m: the coarser cell size the greedy selection uses to rank views (the check above decides when to stop). Why: speed; 704 cells on the bench. [row M857, PROVISIONAL]
    "edge_margin": 0.0,              # share of the image: a point counts as seen only this far inside the image edge (0 = the full frame, the plan's rule; 0.10 = the stance checks' view margin, STANCE_REQUIREMENTS view_min_margin, run as a sensitivity). [row M852, PROVISIONAL]
    "near_depth_m": 0.05,            # m: points closer to the camera than this are not seen (src/eagle_view.py NEAR_DEPTH). [row M853, PROVISIONAL]
    "base_rest_height_m": 0.1527,    # m: the base_link height at rest (robot_specs BASE_CONTACT_SPECS: the settled height). The camera's height is this plus the pedestal and the neck. [row M853]
    "torso_above_base_m": 0.3048,    # m: the torso origin above the pedestal base at pedestal command 0 (PEDESTAL_SPECS collapsed_height). Torso = this + the pedestal command. [row M853]
    "pedestal_m": 0.1550,            # m: pedestal command the plan uses for every viewpoint (the reference stance, TASK_CFG pedestal_q). One value: a later plan may add pedestal choices. [row M853, PROVISIONAL]
    "base_radius_m": 0.46,           # m: the base origin keeps this far from every fixed fixture (a circle; the footprint corner is 0.46 m from base_link's origin, TASK_CFG spawn note). [row M855, PROVISIONAL]
    "base_grid_m": 0.5,              # m: grid of the candidate base positions (the robot's floor positions, flood-filled from the approach). 0.5 m, not finer: the plan runs in minutes at 0.25 m (test time). [row M855, PROVISIONAL]
    "base_search_m": 2.5,            # m: candidate base positions are at most this far from the surface's centre. Why: the bench's front is the approach side; farther stands see the surface at a grazing angle. [row M855, PROVISIONAL]
    "heading_step_deg": 45.0,        # deg: candidate base headings (8 of them). With pan +-90 the camera covers every direction. [row M855, PROVISIONAL]
    "pan_step_deg": 5.0,             # deg: pan candidates inside each allowed interval of the neck table (its ends are always candidates). [row M856, PROVISIONAL]
    "tilt_step_deg": 5.0,            # deg below level: tilt candidates (0 to 82, the built range; the table is read for each whole degree). [row M856, PROVISIONAL]
    "travel_share_per_m": 0.005,     # share of the surface per metre of drive from the last viewpoint (or the approach): a small penalty so the order is short. [row M857, PROVISIONAL]
    "max_viewpoints": 12,            # count: the greedy stops after this many views even if the target is not reached (then the plan says so). [row M858, PROVISIONAL]
}

IMAGE_CHECK_CFG = {                      # Step 3d (David, Dec 20; row M991): the rendered-image check harness (experiments/perception_image_check.py). PROVISIONAL, sim NOT run before the pilot.
    "seed_base": 1000,                   # the image seed = seed_base + image id: fresh seeds, not the episode seeds (1 to 5). Why: keeps the check's draws apart from the runs'. [row M991, PROVISIONAL]
    "dist_edges_m": (0.4, 0.7, 1.0, 1.3, 1.6),   # m: the 4 distance bands (horizontal, camera to beaker): the working range 0.4 to 1.6 m (David's brief). [row M991, PROVISIONAL]
    "view_edges_deg": (0.0, 15.0, 30.0, 45.0),   # deg: the 3 viewing-angle bands: the angle between the camera's optical axis and the ray to the beaker's mid-height point. Why: a guess; the image's usable half field is about 34 deg up and down. [row M991, PROVISIONAL]
    "base_xy_yaw_deg": (1.0314, 1.1156, -123.0), # m, m, deg: the robot base for every image: the default candidate of the stance search (as experiments/camera_head_occlusion_grid.py). Not a new value. [row M991]
    "pedestal_m": 0.0657,                # m: the pedestal of that candidate (the same source). [row M991]
    "occluder_half_m": (0.03, 0.05, 0.10),       # m: the stand-in occluder (a box, half sizes), placed on the line of sight to the beaker in the occluded images; floats, no physics. Why: a guess for a hand-sized box. [row M991, PROVISIONAL]
    "occluder_frac": 0.5,                # share of the way from the camera to the beaker's mid-height point where the occluder's centre sits. [row M991, PROVISIONAL]
    "occluder_hidden_frac": (0.3, 0.7),  # share of the beaker's image width hidden by the occluder, drawn uniformly per occluded image between these two (min, max). The occluder is moved sideways to hide only that share, from one side picked at random. Why: a full cover gave no box in any occluded image (pilot); a partial hide keeps the beaker visible. [row M991, PROVISIONAL]
    "feasibility_seed": 999,             # the seed of the one-off feasibility test of the (distance, viewing-angle) cells: a fixed seed, apart from the image seeds, so the list of infeasible cells does not change with the images. [row M991]
    "moving_speed_mps": 0.3,             # m/s: the camera speed the moving subset passes to the detector's blur term (a stand-in: no motion is rendered). [row M991, PROVISIONAL]
    "moving_prob": 0.25,                 # share of images in the moving subset. [row M991, PROVISIONAL]
    "pair_prob": 0.125,                  # share of images that also get a second view (a viewpoint pair). [row M991, PROVISIONAL]
    "pair_shift_m": 0.15,                # m: the second view's base moves this far sideways (base frame). [row M991, PROVISIONAL]
    "placement_tries": 500,              # count: random draws to place the beaker in its band before the image is skipped (status unplaced). [row M991, PROVISIONAL]
    "bench_margin_m": 0.05,              # m: the beaker's base keeps this far inside the bench top's edge. [row M991, PROVISIONAL]
    "hotplate_clear_m": 0.20,            # m: the beaker's base keeps this far from the hotplate's centre (the hotplate is not moved here). [row M991, PROVISIONAL]
    "gate_2d": 2.45,                     # count: the 95 % line of a 2-D Gaussian (sqrt(-2 ln 0.05) = 2.448), in sd. The coverage test for the horizontal error. [row M991]
    "gate_3d": 2.80,                     # count: the 95 % line of a 3-D Gaussian (sqrt of the 0.95 quantile of chi-square with 3 dof = 2.796), in sd. [row M991]
}
