"""Robot hardware specifications of the simulated Tracer + OpenArm robot, extracted from Tracer_Pedestal.xml.


This module holds only numbers, strings and plain dictionaries (no functions or classes). Other modules import it as
`from src import robot_specs` and read the values when they build or run the model: the physics and camera rates, the pedestal lift
and the eagle camera's body that are added to the robot at load time, the arm and finger actuator gains and the camera mounts.
The values are used in the MuJoCo simulation as they are, and are to be calibrated or updated when physical hardware is available.

Contents and readers:
    PHYSICS_HZ, CAMERA_HZ, SIMULATION_TIMESTEP: rates in hertz (Hz) and the physics timestep in seconds. Read by src/simulator.py,
        src/control_loop.py and others.
    NOSLIP_ITERATIONS: the solver's no-slip post-processing iterations (opt.noslip_iterations), set by src/simulator.py.
    PEDESTAL_SPECS: the stand-in pedestal lift actuator, added by src/pedestal.py. PLACEHOLDER: every number is a guess.
    BASE_CONTACT_SPECS: the six low-friction floor contact spheres of the base, added by src/base_contacts.py.
    BATTERY_SPECS: the battery pack (Anker SOLIX C800) strapped to the Tracer deck, a box with mass and collisions, added by
        src/battery.py. PLACEHOLDER: the mount is unconfirmed.
    EAGLE_BODY_SPECS, HEAD_CFG, EAGLE_FOVY_DEG, EAGLE_RESOLUTION: the eagle camera, on the left lens of a pan-tilt neck on top of the torso (HEAD_CFG, rows M456 and M466; it was fixed to the torso with no neck until M153, replaced by the neck in M456): its body and collision box (Orbbec Gemini 335 stand-in, M158),
        the colour sensor's optics; added by src/cameras.add_eagle_body on the tilt link of the head (HEAD_CFG, rows M456 to M462).
    ARM_ACTUATOR_SPECS: per-joint motor, armature, gains and torque limits of the arms, the finger actuator gains and the gravity
        compensation bodies, read by src/arm_actuators.py and legacy/controller.py. The gains are PLACEHOLDERS.
    FACE_CFG: the visual-only face on the eagle camera's body (src/face.py).
    ORBBEC_RESOLUTION, ORBBEC_FOVY_DEG, CAMERA_SPECS: the camera resolution, the vertical field of view (FOV) in degrees and the
        list of camera specifications (name, parent body, pose, FOV, resolution, shadows) added by src/cameras.py. PLACEHOLDER:
        the Orbbec camera model and every camera pose are unconfirmed.

Reference values that no code reads (the Tracer base's wheel and pedestal figures, the OpenArm summary, the calibration status and the
calibration to-do list) are in docs/robot_reference.md.
"""

# Simulation rates
# 750 Hz is the OpenArm ros2_control low level loop (Luke Chen).
# 30 fps is the Orbbec cameras (Luke Chen).
# Teleop targets are NOT clocked here: SEW-Mimic computes faster (retargeting
# 60 kHz, safety filter 3 kHz per Kong), but on hardware the 750 Hz loop is
# the ceiling, so the sim uses the latest target on each PD step.
PHYSICS_HZ = 750  # Hz: the physics rate (equal to the real arms' control rate) [row M099]
CAMERA_HZ = 30  # camera tick rate; set CC_ROUNDROBIN=0 in the viewer so every camera updates at this rate [row M100]
SIMULATION_TIMESTEP = 1 / PHYSICS_HZ  # seconds (sim choice: one physics step per PD step)

# MuJoCo's soft friction contacts act like a viscous damper, so a steady load makes a gripped body creep even far below the friction limit (a contact-model
# artifact: real glass would not). The no-slip post-processing pass removes it. A global solver option: it applies to every scene and costs step time
# (physics only, task scene, this VM, whose absolute times vary about 2x from run to run: 0.95 ms per step with 3 or 10 iterations against 0.49 ms with 0, i.e. 1.9x;
# real time at 750 Hz is 1.33 ms). Measured on the 5 N grasp of the 200 g beaker, 2 s lift then a 10 s hold: 0 -> 10.3 mm of slip and creeping at 3.8 mm/s;
# 3 -> 3.9 mm and still creeping 0.03 mm/s (3.6 mm after 2 s, +0.3 mm in the next 8 s); 10 -> 2.7 mm, no creep at all. 3 costs the same as 10 and does not stop the creep: 10 it is.
# A side effect: with it on, the two fingers' normal forces differ by up to ~1 N at the 10 N ceiling (9.5 and 10.5 N; the mean is still the cap). 0 turns it off.
NOSLIP_ITERATIONS = 10  # count: MuJoCo's no-slip iterations for the contact solver [row M127 PENDING David: no decision recorded]

# Pedestal lift actuator -- PLACEHOLDER hardware numbers, real geometry
# The pedestal is the updated robot description's (Luke-kC/mobile_bimanual_ros2, pedestal_openarm): ONE prismatic joint, "pedestal_joint", from 0 (collapsed) to 0.418 m (raised); the
# torso sits 0.3048 m above the pedestal base when collapsed. The description gives the pedestal no masses and no collision shapes: the masses are our old estimates (the README's
# "estimated" figures of the old telescoping pedestal, summed for the moving part) and the collision shapes are boxes of the description's dimensions (see tools/import_openarm_description.py).
# The lift hardware itself (speed, force, mass) is still unconfirmed (design plan section 11), so the one stand-in position actuator, added at load time by
# src/pedestal.add_pedestal_lift(), keeps its old placeholder numbers. The joint value is the height above the collapsed pedestal; the torso is 0.3048 + q above the pedestal base.
PEDESTAL_SPECS = {
    "actuator_name": "pedestal_lift",  # name of the lift's actuator in the model [row M115 PENDING David: no decision recorded]
    "joints": ("pedestal_joint",),                # one slide joint (a tuple so that "for joint in joints" code works for any number of stages) [row M096]
    "range": (0.0, 0.418),                        # m: the joint range (collapsed, raised), from the description [row M096]
    "collapsed_height": 0.3048,                   # m: torso origin above the pedestal base at q = 0 [row M096]
    # Lowest command (also the Page Down clamp): fully collapsed, the description's lower limit. (The old model stopped at a torso contact 458 mm below its fully raised
    # position; the collapsed height 0.3048 m is the same 0.4452 m below the raised 0.7228 m torso height, and nothing touches there.)
    "lowest_command": 0.0,  # [row M096]
    "target_height": 0.418,                       # default command: fully raised (the model starts there) [row M096]
    # Stand-in position servo on pedestal_joint. Load it must hold (from the body masses, see src/pedestal.pedestal_load): the whole robot above the joint, about 59 kg, 580 N;
    # kp = 1e6 N/m sags ~0.6 mm under that. forcerange is ~5x the hold force: the joint damping (50000 N s/m, the old coupled pair's 800 + 50000) makes the lift speed ~ force / 50 kN s/m.
    "kp": 1.0e6,                                  # N/m [row M115 PENDING David: no decision recorded]
    "kv": 0.0,                                    # N s/m (joint damping already dominates) [row M115 PENDING David: no decision recorded]
    "force_limit": 5000.0,                        # N [row M115 PENDING David: no decision recorded]
    "jog_speed": 0.10,                            # m/s of height while a key is held (the old 0.05 m/s of stage travel moved the torso 0.10 m/s) [row M115 PENDING David: no decision recorded]
}

# Base floor contact points (src/base_contacts.py). The Tracer's wheels and casters are meshes that cannot roll in the simulation (the base is
# velocity-driven), so with a mesh friction of 1.0 to 1.5 they dragged the base into a lean of up to 8 degrees and lifted it 38 mm. The base
# now stands on six small low-friction spheres, one per wheel or caster, and the six wheel and caster meshes no longer collide with anything
# (all of them lie inside the chassis mesh's footprint, so the chassis mesh meets any obstacle first). A stopped base is held by the velocity
# servo (src/base_control.py writes zero velocity every physics step), not by friction.
#   points: sphere centres in the base_link frame, metres: the force-weighted contact centres measured on the old mesh contacts at rest;
#       z is chosen so that the settled base_link height is 0.1527 m (the old rest height) with almost no penetration.
#   friction: sliding, torsional, rolling. Tipping the base needs roughly friction * (centre of mass height 0.76 m) > the support half width
#       (0.25 to 0.29 m), i.e. a friction above about 0.3; 0.1 leaves about 3 times that margin. The sphere has a higher geom priority than the
#       floor so MuJoCo uses its friction instead of the larger of the two.
#   bit: the collision bit the spheres and the floor share; the spheres have contype = bit and conaffinity 0, and the floor's conaffinity
#       gains this bit, so the spheres touch only the floor.
BASE_CONTACT_SPECS = {
    "body": "base_link",  # the body the floor contact spheres are attached to [row M116 PENDING David: no decision recorded]
    "floor_geom": "floor",  # name of the floor geom the spheres touch [row M116 PENDING David: no decision recorded]
    "mesh_geoms": ("right_link_geom", "left_Link_geom", "right_front_link_geom", "right_rear_link_geom", "left_front_link_geom",
                   "left_rear_link_geom"),  # the wheel and caster mesh geoms of the Tracer: their own collisions are switched off, the spheres replace them [row M116 PENDING David: no decision recorded]
    "radius": 0.010,                              # m [row M116 PENDING David: no decision recorded]
    "friction": (0.1, 0.005, 0.0001),  # sliding, torsional and rolling friction of the contact spheres (low, so the velocity-driven base does not pitch) [row M116 PENDING David: no decision recorded]
    "bit": 2,  # the collision bit the spheres and the floor share (the spheres touch only the floor) [row M116 PENDING David: no decision recorded]
    "points": {"wheel_right": (-0.0184, -0.258, -0.1427), "wheel_left": (-0.0188, 0.259, -0.1427),
               "caster_right_front": (0.2186, -0.200, -0.1427), "caster_left_front": (0.2186, 0.200, -0.1427),
               "caster_right_rear": (-0.291, -0.180, -0.1427), "caster_left_rear": (-0.291, 0.180, -0.1427)},  # m: where the six contact spheres sit in the base_link frame (two wheels, four casters) [row M116 PENDING David: no decision recorded]
}

# Battery pack: Anker SOLIX C800 portable power station (model A1753), strapped to the robot -- PLACEHOLDER MOUNT
# The pack is an obstacle the arms could hit and 11.3 kg of load on the base, so it is part of the model (src/battery.py adds it at load time). It is a box with
# uniform density and collisions on. The size and mass are Anker's specification (the size includes the handles; the mass is the net weight, 24.9 lb).
# The mount is NOT confirmed (asked of the team); the placeholder is on the Tracer deck behind the pedestal, flat (resting on its 384 x 208 mm base), the long side
# across the robot's width, the front panel (the ports) facing backward. Measured on the model (base_link frame, x forward, y left, z up):
#   * the pedestal's bottom section is 150 x 150 mm around the origin, so its rear face is at x = -0.075;
#   * the deck is flat from x = -0.295 forward, then a bevel drops 30 mm to the rear tip at x = -0.363; two rails (16-18 mm high) run front to back at y = -0.10
#     and +0.11, so the pack rests on the rail tops (z = 0.0177);
#   * the pack lies fully on the flat deck: front face 8 mm behind the pedestal (x = -0.083), rear face 4 mm inside the end of the flat deck (x = -0.291),
#     which makes the centre x = -0.083 - 0.208 / 2 = -0.187.
# Nothing in the model comes closer than 138 mm (arms, hanging at rest at the lowest pedestal) or 81 mm (torso at the lowest pedestal).
#   name: the body's and the geom's name.   mount_body: the body it is welded to (a child body of its own: base_link has an explicit inertial, so a geom mass on it
#   would be ignored).   size: length, depth, height in metres along the box's own x, y, z axes.   mass: kg.   pos, quat: the box centre and orientation in
#   the mount body's frame (the quaternion is a 90 degree turn about z, so the length runs across the robot and the box's +y face, the front panel, faces -x).
BATTERY_SPECS = {
    "name": "battery",  # name of the battery's body and geom in the model [row M095]
    "mount_body": "base_link",  # the body the battery is welded to [row M095]
    "size": (0.384, 0.208, 0.244),  # m: length, width and height of the battery box [row M095]
    "mass": 11.3,  # kg: the battery pack's mass [row M095]
    "pos": (-0.187, 0.0, 0.1397),  # m: the box centre in the mount body's frame (a placeholder mount) [row M095]
    "quat": (0.7071067811865476, 0.0, 0.0, 0.7071067811865476),  # unit quaternion (w, x, y, z): the box's orientation in the mount body's frame [row M095]
    "rgba": (0.15, 0.55, 0.30, 1.0),  # RGBA colour of the box (0 to 1) [row M117 PENDING David: no decision recorded]
}

# The robot's face (visual only; src/face.py): a head-sized ellipsoid on the eagle camera's body (on top of the torso, M159) with a face image on its front. The eagle camera looks out from the
# forehead. It sits in geom group "group" (5), which every policy camera and operator inset leaves out (MuJoCo's default shows groups 0-2), so the head and the face
# never appear in an image the policy sees, and only the viewer and the rendered notebook videos turn the group on. No mass, no collision. The images are private
# (assets/private/ is git-ignored): if one is missing the head is plain and a one-line notice is printed. "enabled" False (or --no-face) leaves the head out altogether.
FACE_CFG = {
    "enabled": True,  # True: the head is built when the images exist (the command line can turn it off) [row M094]
    "image_dir": "assets/private/face",    # relative to the project root [row M094]
    "neutral": "neutral.png",              # shown normally [row M094]
    "smile": "smile.png",                  # shown when the success check passes [row M094]
    "group": 5,                            # geom group of the head (hidden from the policy cameras) [row M094]
    "head_radii": (0.075, 0.09, 0.08),     # m: half width, half height, half depth of the head ellipsoid [row M119 PENDING David: no decision recorded]
    "camera_above_center": 0.055,          # m: the eagle camera is this far above the head's centre ... [row M119 PENDING David: no decision recorded]
    "camera_forward_of_center": 0.075,     # ... and this far in front of it, so it sits just outside the forehead (the head never covers it) [row M119 PENDING David: no decision recorded]
    "face_size": (0.125, 0.156),           # m: width and height the face image covers on the front of the head [row M119 PENDING David: no decision recorded]
    "face_center_up": -0.01,               # m: the centre of the face image relative to the head's centre, up (eyes a little above the centre) [row M119 PENDING David: no decision recorded]
    "color": (138, 143, 150),              # RGB of the plain head: the grey of the face images' margin, so the image blends into the head [row M119 PENDING David: no decision recorded]
    "texture_size": (2048, 1024),          # pixels of the head's texture (longitude x latitude): the face covers a quarter of the width [row M119 PENDING David: no decision recorded]
}

# Arm and finger actuators. src/arm_actuators.py reads ONLY from this section; the same numbers apply to
# the left and right arm. Joint numbers are 1-based (openarm_<side>_joint<i>).
ARM_ACTUATOR_SPECS = {
    # Per joint:
    #   motor      Standard OpenArm v2 configuration (DM8009 j1-j2, DM4340 j3-j4, DM4310 j5-j7); matches the
    #              motor_DM* classes in deps/OpenArm-Combined/combined_robot.xml.
    #   armature   Rotor inertia of the motor, kg m^2. Standard OpenArm v2 configuration; armature values
    #              from the upstream openarm_mujoco v2 model, which the combined model had dropped
    #              (deps/openarm_mujoco/v2/openarm_bimanual.xml). Not measured on our hardware.
    #   kp, kv     Position gain (N m/rad) and velocity gain (N m s/rad) of the joint servo. The real values: the "kp" and "kd" of
    #              assets/robot/openarm_v1.0/config/arm/control_gains.yaml in enactic/openarm_description (pinned 1fba2cb), which the real
    #              ros2_control hardware interface runs at 750 Hz. (They replace the earlier placeholders 100/100/80/80/50/50/50 and 10/10/8/8/5/5/5.)
    #   torque_nm  Torque limit (+- N m) of the joint's force range. From the motor_DM8009 / motor_DM4340 /
    #              motor_DM4310 classes' forcerange in deps/OpenArm-Combined/combined_robot.xml
    #              (lines 26-36), the motor's peak torque.
    "joints": {
        1: {"motor": "DM8009", "armature": 0.0081, "kp": 70.0, "kv": 2.75, "torque_nm": 40.0},
        2: {"motor": "DM8009", "armature": 0.0081, "kp": 70.0, "kv": 2.5, "torque_nm": 40.0},
        3: {"motor": "DM4340", "armature": 0.16, "kp": 70.0, "kv": 2.0, "torque_nm": 27.0},
        4: {"motor": "DM4340", "armature": 0.16, "kp": 60.0, "kv": 2.0, "torque_nm": 27.0},
        5: {"motor": "DM4310", "armature": 0.0100, "kp": 10.0, "kv": 0.7, "torque_nm": 7.0},
        6: {"motor": "DM4310", "armature": 0.0100, "kp": 10.0, "kv": 0.6, "torque_nm": 7.0},
        7: {"motor": "DM4310", "armature": 0.0100, "kp": 10.0, "kv": 0.5, "torque_nm": 7.0},
    },  # [row M097]

    # Gravity compensation (M185; the temporary switch back to MuJoCo's gravcomp was deleted 2026-10-26): the arm's gravity torque is CALCULATED from the arm's own bodies listed here at the measured pose
    # and added to each joint's target as ctrl = q_target + tau_ff / kp (src/gravity_ff.py, applied in src/control_loop.py), like the real controller's gravity torque. The bodies: link1 through the hand and
    # fingers of both arms (link0, the fixed arm mount, is left out; the updated description has no link8). The key keeps its old name; nothing is switched off in the physics. Assumes the real controller compensates for gravity.
    "gravcomp_bodies": ("link1", "link2", "link3", "link4", "link5", "link6", "link7",
                        "hand", "hand_tcp", "right_finger", "left_finger"),  # [row M097]

    # Gripper: ONE position actuator per hand, on finger_joint1; finger_joint2 follows it through the joint equality (finger 2 = finger 1), like the real hand, whose single motor
    # moves both fingers through a linkage. The travel is the joint range, 0-0.044 m per finger. The numbers below are PER FINGER (what each finger does on its own); the actuator
    # drives both fingers, so src/arm_actuators.py and the control loop multiply the gain, damping and force limit by "fingers_per_actuator". PLACEHOLDER gains (see the note).
    #   kp 300 N/m   per finger. A finger closed on the 70 mm beaker stops at 36.8 mm from its zero, so the servo
    #                asks for 300 * 0.0368 = 11 N per finger (100 gave only 3.7 N, so a force cap above that did nothing).
    #                The caps up to the ceiling take effect: the per-object caps are GRIP_FORCE_TABLE in src/task_config.py.
    #   kv 4.6 N s/m with the joint's own 2 N s/m damping the total is 6.6 N s/m, about critical for a 36 g
    #                finger on a 300 N/m servo (2*sqrt(kp*m) = 6.6; kv 2 would overshoot by ~9 %).
    #   force 9 N    the ceiling, per finger: the real gripper's limit as David set it (B1c, 2026-10-18). ASSUMPTION: that the 9 N is what each finger presses with, the same meaning as
    #                the grip force table (design plan section 11 asks the hardware team whether it is per finger or for the pair; if it is for the pair, set this to 4.5 and the
    #                table accordingly). It is below the 11 N the servo asks for at the beaker's width, so it is a real limit.
    # The real hand's own gains (control_gains.yaml, "hand": kp 5, kd 0.1) are in motor units (N m/rad at the gripper motor); the linkage ratio from motor angle to finger travel is
    # not in the description repositories (it is in the hardware driver), so they cannot be converted here and the finger servo keeps the placeholder gains above.
    "fingers": {"kp": 300.0, "kv": 4.6, "force_limit": 9.0, "fingers_per_actuator": 2},  # [row M097]
}

# Cameras
# PLACEHOLDER: exact Orbbec model unknown, so resolution and FOV are guesses.
ORBBEC_RESOLUTION = (640, 480)  # (width, height) [row M100]
ORBBEC_FOVY_DEG = 58.0  # [row M100]

# The eagle camera (David, 2026-10-22, M153, M158): was fixed to the torso with no neck (M153); the pan-tilt neck replaced that (M456, below). STAND-IN: the Orbbec Gemini 335, values from Orbbec's page
# https://www.orbbec.com/products/stereo-vision-camera/gemini-335/ (read 2026-10-22): colour field of view H 86 x V 55 degrees (16:9), body W x H x D 90 x 25 x 30 mm, weight 97 g.
EAGLE_HFOV_DEG = 100.0            # horizontal colour field of view, degrees (David, 2026-12-08; replaces the 55 degree vertical of the Orbbec stand-in) [row M460]
EAGLE_FOVY_DEG = 67.67            # vertical field of view, degrees: 2 atan(tan(50 deg) x 360/640), the 100 degree horizontal at 16:9 [row M460]
EAGLE_RESOLUTION = (640, 360)   # (width, height): 640 px wide at the colour sensor's 16:9 aspect [row M158]
EAGLE_BODY_SPECS = {
    "name": "eagle_cam_body",          # the body on the neck's tilt link that carries the camera; its origin is the optical centre (src/head.py) [row M456]
}

# THE TORSO CAMERA ON A PAN-TILT NECK (David's geometry, 2026-12-07; built 2026-12-08, row M456). PROVISIONAL: sim only until the hardware team confirms.
# It replaces the placeholder bracket and head of rows M870 to M877 and M444 to M455 (superseded). The neck: a fixed mounting plate on the torso top, a pan joint (vertical axis)
# on the plate, and a tilt joint (horizontal axis, 56.5 mm above the pan axis) on the pan part. The camera sits on the tilt part, so pan and tilt both move it.
# Frames: the neck frame has its origin at the bottom of the mounting plate, x forward, y left, z up, parallel to the torso frame (openarm_body_link0).
# David's box and lens numbers are in mm, in the neck frame with the tilt at zero, as (forward, left, up) ranges; src/head.py converts them.
HEAD_CFG = {
    "parent": "openarm_body_link0",    # the torso link the mounting plate sits on [row M456]
    "base_pos_m": (0.018, 0.0, 0.759),  # m: the neck frame's origin (bottom of the plate) in the torso frame. x 0.018 m: the plate's front edge is flush with the torso top's front edge (x 0.030 m), the furthest forward the plate allows. z 0.759 m: the top of the shoulder mounts (0.759 m), 1 mm above the torso top (0.758 m), because the plate overhangs the torso top over the shoulder mounts. [row M457]
    "tilt_axis_height_m": 0.0565,      # m: the tilt axis is this far above the pan axis: 56.5 mm, David's number. [row M456]
    "lens_front_mm": (28.5, 0.0, 88.0),  # mm: the lens front's centre in the neck frame at tilt zero (forward, left, up), David's number. [row M456]
    "optical_setback_mm": 3.0,         # mm: the optical centre lies this far behind the lens front, along the lens axis (David: about 3 mm). [row M456]
    "camera_pitch_deg": 17.0,          # deg: the camera looks this far below level when the tilt joint reads zero (David). Internal: the tilt joint angle = degrees below level - 17 (src/head.py tilt_joint_from_below_level). [row M463]
    "pan_range_deg": (-90.0, 90.0),    # deg: pan limits, David's: -90 to +90. 0 = straight forward; positive turns the camera left. [row M457]
    "tilt_below_level_range_deg": (0.0, 82.0),  # deg BELOW LEVEL: tilt limits, the camera's optical axis. 0 = level (David: "at least level"). 82 = David's "65 deg down" read as the tilt joint's angle (65 + 17). Replaces the joint range -17..65 of row M461. [row M463]
    "home_pan_deg": 0.0,               # deg: the working pan: straight forward. [row M457]
    "home_tilt_below_level_deg": 50.0,  # deg BELOW LEVEL: the working tilt (David: 50). The joint reads 33 at this pose. [row M463]
    "speed_limit_deg_s": 60.0,         # deg/s: the highest speed of a head move, both joints (a minimum-jerk move with this peak). David's 60 deg/s. [row M458]
    "servo_kp": 1000.0,                # N m per rad: the position servo's stiffness. Kept from the placeholder head; not yet checked against the neck's masses. PROVISIONAL. [row M458]
    "servo_kv": 2.0,                   # N m s per rad: the servo's damping; kept from the placeholder head. PROVISIONAL. [row M458]
    "servo_force_limit_nm": 3.0,       # N m: the most torque each servo can give; kept from the placeholder head. PROVISIONAL. [row M458]
    "encoder_counts_per_turn": 4096,   # counts: the joint sensor's resolution, 4096 per full turn (about 0.088 degrees per count). The robot code reads joints only through this. David's number. [row M458]
    "encoder_noise_deg": 0.0,          # deg: standard deviation of Gaussian noise on each joint reading. 0 = no noise (the default). [row M458]
    # The neck's real geometry is the team's CAD (assets/neck/OstrichArm.STEP, 2026-12-08, row M465). tools/neck_cad.py reads it and writes
    # assets/neck/neck_cad.json (solids, masses, filter boxes, check table), the visual meshes assets/neck/head_*.stl and one convex hull per
    # solid in assets/neck/collision/. src/head.py builds the neck from that record. The boxes that stood here (rows M458, M459) are replaced.
    "neck_cad_file": "assets/neck/neck_cad.json",  # the CAD record written by tools/neck_cad.py [row M465]
    # The tilt subassembly (tilt axis, tilt parts, camera) is turned about up by this angle relative to the pan frame, in the CAD (the tilt axis
    # and the camera axis both show it: -0.745 deg; the difference from 0 is over the 0.5 deg check, so the CAD wins). Degrees, positive = left turn. [row M465]
    "tilt_subassembly_yaw_deg": -0.745,
    # The camera's optical centre is moved from the lens midpoint to the LEFT lens: this far toward the robot's left, along the tilt frame's
    # left axis, same field of view and direction. The stereo depth image aligns with the left lens and the VLA gets the left image. [row M466; PROVISIONAL]
    "camera_left_offset_mm": 60.0,
}

# The simulated lidar (navigation stage 1; design plan 13.1). David confirmed on 2026-11-25 that the robot has a lidar (row M336); its model, mount, 2D or 3D,
# range and rate are still to come from the hardware team. Every value below is a PLACEHOLDER (PROVISIONAL, row M328) until then. The beams are cast in Python
# by src/lidar.py: nothing here is added to the robot model or the scene. The mount is the front centre of the base deck, facing forward along the base heading;
# its position is read from the compiled model (src/lidar.py deck_mount), not typed in.
LIDAR_SPECS = {
    "beam_count": 360,                 # beams in one horizontal scan, one every 1 degree, all the way round (360 degrees). A count, no unit. Placeholder. [row M328]
    "min_range_m": 0.15,               # m: a return nearer than this is "too close" and gives no range. Placeholder for the unit's minimum range. [row M328]
    "max_range_m": 12.0,               # m: nothing returned within this distance is "no return". Placeholder for the unit's maximum range. [row M328]
    "range_noise_sd_m": 0.02,          # m: standard deviation of the Gaussian noise added to each real range (2 cm). 0.0 turns the noise off (tests only). Placeholder. [row M328]
    "scan_every_ticks": 15,            # command ticks between two scans: 15 ticks at the 150 Hz command tick (src/control_loop.py source_hz) gives 10 scans per second. Placeholder rate. [row M328]
    "mount_height_above_deck_m": 0.05, # m: the scan plane is this far above the top of the base deck (the top of the chassis mesh, read from the model). Placeholder. [row M328]
}

# The simulated wheel odometry (navigation stage 3; src/odometry.py; design plan 13.1). The sim has no wheel turns to count (the base is driven by its velocity and the
# wheels have no traction), so the odometry is made from the base's true motion each control tick, with the error below added on purpose. Nothing uses it yet: the
# particle filter (stage 4) will. Every value is PROVISIONAL. The rows are on the navigation branch: NAV-1 (these values and the approved targets, which come from
# M329 of 2026-11-25) and NAV-2 (how the error is built).
ODOMETRY_SPECS = {
    "odometry_error_level": "realistic",  # which error the odometry gives: "none" (perfect), "realistic" or "harsh" (about double). An experiment setting. Default "realistic". [row NAV-1]
    "levels": {  # the three levels; each sets the steady bias and how much random error is added (the targets below are scaled by random_error_scale). [row NAV-1]
        "none": {
            "distance_bias_ratio": 1.0,   # no bias: the reported distance is the true distance. A ratio, no unit.
            "turn_bias_ratio": 1.0,       # no bias: the reported turn is the true turn. A ratio, no unit.
            "random_error_scale": 0.0,    # no random error. A multiplier of the targets below, no unit.
        },
        "realistic": {
            "distance_bias_ratio": 1.005, # the reported distance reads 0.5 percent long (true distance x 1.005). A ratio; steady, never cancels. Approved in M329.
            "turn_bias_ratio": 1.01,      # the reported turn reads 1 percent large (true turn x 1.01). A ratio; steady, never cancels. Approved in M329.
            "random_error_scale": 1.0,    # the random error is the targets below as they stand. A multiplier, no unit.
        },
        "harsh": {
            "distance_bias_ratio": 1.01,  # about double the realistic bias: the reported distance reads 1 percent long. A ratio. Approved in M329 ("about double").
            "turn_bias_ratio": 1.02,      # about double the realistic bias: the reported turn reads 2 percent large. A ratio. Approved in M329.
            "random_error_scale": 2.0,    # double the targets below. A multiplier, no unit.
        },
    },
    "straight_distance_m": 3.0,           # m: the reference straight drive the distance target is measured over (3 m). Chosen with the target below (M329's 1 percent of a 3 m drive). [row NAV-1]
    "straight_error_sd_m": 0.03,          # m: the standard deviation of the random distance error after the reference drive (1 percent of 3 m). A target: the code derives the per-metre size from it (src/odometry.py). [row NAV-1]
    "turn_angle_deg": 90.0,               # degrees: the reference turn the heading target is measured over (a quarter turn). [row NAV-1]
    "turn_error_sd_deg": 1.8,             # degrees: the standard deviation of the random heading error after the reference quarter turn (2 percent of 90 degrees). A target, as above. [row NAV-1]
}

# The simulated tilt sensor (IMU) for the base lean check (navigation no-peeking N3, David 2026-12-11; src/tilt_sensor.py; row NAV-16). Localizer mode
# only: the lean check reads it in place of the world-model quaternion, which is level in localizer mode. Read once per control tick. Both values are PROVISIONAL.
TILT_SPECS = {
    "sd_deg": 0.1,      # deg: standard deviation of the random error of each reading (MEMS-class IMU noise). PROVISIONAL (NAV-16). Check: 60 s at 150 Hz is 9000 reads; the largest error expected in that many draws is about 3.9 sd = 0.4 deg, under the 1.0 deg lean limit (task_config drive_max_lean_deg).
    "bias_deg": 0.0,    # deg: a steady offset added to every reading. PROVISIONAL (NAV-16): the bias is assumed calibrated to zero before the run (no bias is modelled yet).
}

# The particle filter (navigation stage 4; src/localizer.py; design plan 13.1). It starts from a KNOWN pose given by the test harness (through the oracle):
# a stage 4 test stand-in that stage 5 (self-orientation) replaces. The filter reads only the lidar scan's measured ranges and states and the odometry's
# reported motion, and the localization map. Every value is PROVISIONAL. Rows: NAV-4 (build choices, values), NAV-3 (the baseline floor, David 2026-12-08) and NAV-50 (believed odometry error factor 1, 2026-12-12).
LOCALIZER_SPECS = {
    "camera_position_check": True,        # switch (David 2026-12-14, NAV-75, ON BY DEFAULT): the neck camera's depth check runs in the live localizer, so the lost robot
                                          # confirms its position with the camera before it declares itself confident (src/depth_check.py, NAV-71). False: no camera is built and
                                          # the run is the lidar-only procedure as before (for comparison runs only). Neck motion is NOT enabled by this switch (the sweep
                                          # said not clear; docs/reports/20261214_neck_shoulder_sweep.md, NAV-81). [row NAV-80]
    "particle_count": 500,                # particles (pose guesses). A count. Fixed for stage 4; the adaptive count comes with stage 5. [row NAV-4]
    "start_spread_xy_m": 0.05,            # m: standard deviation of the start guesses in x and y, around the given start pose. [row NAV-4]
    "start_spread_heading_deg": 2.0,      # degrees: standard deviation of the start guesses' headings. [row NAV-4]
    "update_after_moved_m": 0.05,         # m: the filter updates when the robot has travelled this far (path length, from the reported forward distance) since the last update. [row NAV-4]
    "update_after_turned_deg": 3.0,       # degrees: ... or has turned this far (from the reported turn) since the last update. No update while standing still. [row NAV-4]
    "beam_stride": 6,                     # every 6th of the 360 beams: 60 beams per scan, evenly spaced. A count. [row NAV-4]
    "hit_sd_m": 0.04,                     # m: standard deviation of the Gaussian hit part of a beam's score, twice the lidar's 2 cm noise (AMCL's sigma_hit). [row NAV-4]
    "hit_weight": 0.9,                    # the hit part's share of each beam's score (AMCL's z_hit). A weight, no unit. PROVISIONAL. [row NAV-3]
    "baseline_floor_weight": 0.1,         # the baseline floor's share (AMCL's z_rand): every beam always gets a small score, even when its endpoint is far from the map (e.g. a beam hitting loose furniture, which the map leaves out). A weight, no unit. PROVISIONAL. [row NAV-3]
    "max_distance_m": 2.0,                # m: the distance value used for a beam endpoint outside the map (a maximum distance; the Gaussian is then almost zero). [row NAV-4]
    "resample_below_fraction": 0.5,       # resample only when the effective particle count falls below this share of the particle count (systematic resampling). A fraction. [row NAV-4]
    "believed_error_factor": 1.0,         # the filter believes this many times the injected realistic random error. 1 = the believed error equals the injected error (David, 2026-12-12, row NAV-50: the filter's assumed odometry noise equals the injected noise; this supersedes the Nov 25 factor 2 of row M329). Unit: a factor, no unit. Why 1: the 2-D position coverage check (Job 7C, 2026-12-12) found the filter over-cautious at factor 2. Decided by David 2026-12-14 (factor 1, the realistic level). [row NAV-50]
    "believed_cross_turn_position_m": 0.01,   # m: a 90 degree turn in place, done in updates of 3 degrees, adds this much believed position spread (cross term, PROVISIONAL). Re-derived at the update spacing 2026-12-08 (NAV-4 update). [row NAV-4]
    "believed_cross_drive_heading_deg": 0.5,  # degrees: a 1 m drive, done in updates of 5 cm, adds this much believed heading spread (cross term, PROVISIONAL). Re-derived at the update spacing 2026-12-08 (NAV-4 update). [row NAV-4]
    "cross_term_turn_deg": 90.0,              # degrees: the reference turn in place for the cross-term derivation (a quarter turn). A reference motion, not a tuning value. [row NAV-4]
    "cross_term_drive_m": 1.0,                # m: the reference drive for the cross-term derivation (1 metre). A reference motion, not a tuning value. [row NAV-4]
    "base_stop_linear_m_s": 0.002,        # m/s: the base counts as STOPPED when its reported forward speed is below this. PROPOSAL (NAV-9): the config has no measured base stop speed; the hand stall speed (0.002 m/s, M358) is the nearest value. David to confirm.
    "base_stop_angular_rad_s": 0.002,     # rad/s: ... and its reported turn rate is below this. PROPOSAL (NAV-9), as base_stop_linear_m_s.
    "base_stop_dwell_s": 0.5,             # s: the base must be stopped this long before the stop update (one filter update, on the next scan, after the robot was moving). David (2026-12-09) gave 0.5 s. [row NAV-9]
    # The confidence belt at the handover (N7, David 2026-12-11; row NAV-15). The drive starts only after the handover at rest, and only if the filter's spreads
    # are inside these limits; outside them the base does not drive and the staging stops and reports "not confident at handover".
    "drive_confident_pos_sd_m": 0.03,     # m: the belt's limit on the position spread (the larger axis of the x-y spread) at the handover. PROVISIONAL, unmeasured. 95 % within 5 cm (the confident state) implies a spread of about 2 cm; 3 cm gives room. [row NAV-15]
    "drive_confident_heading_sd_rad": 0.02,  # rad (about 1.1 degrees): the belt's limit on the heading spread at the handover. PROVISIONAL, unmeasured. 95 % within 2 degrees (the confident state) implies a spread of about 1 degree. [row NAV-15]
}

# The localization map (navigation stage 2; src/localization_map.py; design plan 13.1, two-maps rule). One horizontal slice of the fixed scene at the
# lidar's scan plane height (LIDAR_SPECS, read from the model: not typed in). The planner grid (src/nav_grid.py, 5 cm) is a different map and is unchanged.
LOCALIZATION_MAP_SPECS = {
    "cell_m": 0.01,                        # m: the edge of one cell of the localization map, 1 cm (David, 2026-11-29; decision row M350). At 2 cm the endpoint check failed: an endpoint on the edge of a thin object (a cart leg, the stool post) read the 2 cm cell diagonal, 0.0283 m. At 1 cm every lidar endpoint on a thin object sits within one cell of an obstacle, and the diagonal is 0.0141 m. The per-beam lookup cost does not change; the grid is 1256 x 1256 cells, the build a few seconds, and the cache a little larger. PROVISIONAL. [rows M345, M350]
    "margin_m": 0.2,                       # m: the map covers the outside faces of the four walls plus this much on every side (room for the particle guesses and for beams that run past the walls). PROVISIONAL. [row M345]
    "cache_dir": "data/localization_map",  # folder under the project root for the cached grids (git-ignored data); rebuilt by itself when its staleness key changes. [row M345]
    "field_rule": "two_sided_surface_depth",  # the distance grid the filter scores against. "two_sided_surface_depth": a beam whose end lands INSIDE an obstacle reads that cell's depth, so it is penalised, like a mapping drive's outline map (in words: beams that pass through walls cost the particle). "surface_distance_only": the old AMCL field, where inside an obstacle reads 0 (kept for comparison). Unit: none (a name). Why: the sideways lean (navigation stage 4) came from the zero inside obstacles; the two-sided field removes it (ea086ba, variant 6). The rule is part of the cache key. [row NAV-5]
}

# Self-orientation (navigation stage 5; src/self_orientation.py; decision rows NAV-7). Used when the start pose is NOT known. Every value
# PROVISIONAL unless its row says otherwise; the procedure itself is David's (2026-11-25).
SELF_ORIENTATION_SPECS = {
    "start_guess_count": 5000,            # count: guesses spread over the start mask at the start (a random point in a free cell, a random heading). The most guesses the filter ever holds. [row NAV-7]
    "kld_min_guesses": 500,               # count: the fewest guesses after a resampling (AMCL's min_particles). [row NAV-7]
    "kld_max_guesses": 2000,              # count: the most guesses after a KLD resampling (nav2_amcl's max_particles default, checked in NAV-8; was 5000 in NAV-7). The start count and the lost-while-searching count stay at start_guess_count. [row NAV-8]
    "kld_pf_err": 0.05,                   # no unit: AMCL's pf_err, the error bound of the KLD sample count (nav2_amcl default). [row NAV-7]
    "kld_pf_z": 0.99,                     # no unit: AMCL's pf_z, the confidence of the KLD bound (a normal quantile; AMCL default 0.99, as the brief states). [row NAV-7]
    "kld_bin_x_m": 0.5,                   # m: the width of one KLD histogram bin in x (Beluga's ROS 2 AMCL reference default; not checked against the nav2_amcl source file). [row NAV-7]
    "kld_bin_y_m": 0.5,                   # m: the width of one KLD histogram bin in y. [row NAV-7]
    "kld_bin_heading_deg": 10.0,          # degrees: the width of one KLD histogram bin in heading (Beluga's ROS 2 AMCL reference default; not checked against the nav2_amcl source file). [row NAV-7]
    "turn_rate_deg_s": 15.0,              # degrees per second: the in-place turn of a try (David's brief 2026-12-08). The filter updates every 3 degrees of it, as in stage 4. [row NAV-7]
    "clear_circle_margin_m": 0.05,        # m: added to the home sweep radius (the circle the arms and base sweep when turning in place, computed from the model) for the clear-circle check. [row NAV-7]
    "cluster_share": 0.95,                # no unit: the confidence test's tight cluster: this share of the guess weight within the cluster distance and angle of the best guess. [row NAV-7]
    "cluster_position_m": 0.05,           # m: the tight cluster's radius about the best guess. [row NAV-7]
    "cluster_heading_deg": 2.0,           # degrees: the tight cluster's heading half-width about the best guess. [row NAV-7]
    "good_fit_share": 0.80,               # no unit: the confidence test's good fit: this share of usable beams must match the scan predicted from the best guess. [row NAV-7]
    "good_fit_range_m": 0.10,             # m: a beam matches when its predicted and measured ranges differ by at most this. [row NAV-7]
    "confirm_scans": 10,                  # count: both confidence tests must hold on this many scans in a row (10 scans at 10 Hz is 1 s). [row NAV-7]
    "lost_scans": 10,                     # count: the good fit below good_fit_share on this many scans in a row (while tracking) means lost again. [row NAV-7]
    "max_tries": 3,                       # count: full turns in all; after the last one without confidence the procedure stops. [row NAV-7]
    "remembered_guess_sd_m": 0.20,        # m: standard deviation of the guesses in x and y around the REMEMBERED pose (the last known parked position). PROVISIONAL, navigation stage 6 task value (NAV-10).
    "remembered_guess_sd_deg": 10.0,      # degrees: standard deviation of the guesses' heading around the remembered pose. PROVISIONAL, navigation stage 6 task value (NAV-10).
    "open_check_drive_m": 0.5,            # m: the retry drive towards the most open direction. [row NAV-7]
    "open_check_margin_m": 0.10,          # m: the clearance added to the footprint's half-width (sideways) and to the drive's far end, for the open-direction check. [row NAV-7]
    "look_alike_bin_m": 0.3,              # m: the bin size used to report separate clusters of guesses during the turn (a report only; no decision uses it). [row NAV-7]
    "look_alike_min_share": 0.05,         # no unit: a cluster counts as separate when it holds this share of the guess weight (a report only). [row NAV-7]
    # ---- navigation stage 5 (NAV-8; the whole-map search is the only global start, NAV-9)
    "lost_hit_sd_m": 0.20,                # m: the hit standard deviation while LOST (AMCL's own default sigma_hit, 0.2 m, nav2_amcl amcl_node.cpp). Tracking keeps the stage 4
                                          # 0.04 m. Every other scoring term is unchanged. [row NAV-8]
    "located_share": 0.95,                # no unit: LOST -> LOCATED when this share of the guess weight is within the two limits below of the best guess. [row NAV-8]
    "located_position_m": 0.25,           # m: the located test's position limit about the best guess. [row NAV-8]
    "located_heading_deg": 10.0,          # degrees: the located test's heading limit about the best guess. [row NAV-8]
    "candidate_grid_m": 0.10,             # m: the whole-map search's grid of candidate positions (every 0.10 m, inside the start mask). [row NAV-8]
    "candidate_heading_step_deg": 5.0,    # degrees: the whole-map search's heading step (every 5 degrees). [row NAV-8]
    "candidate_chunk_poses": 20000,       # count: candidate poses scored at a time (keeps the search's memory well under 1 GB). [row NAV-8]
    "candidate_count": 20,                # count: how many best candidates seed the guesses. [row NAV-8]
    "candidate_min_separation_m": 0.30,   # m: two kept candidates must differ by at least this in position, or by candidate_min_separation_deg in heading. [row NAV-8]
    "candidate_min_separation_deg": 15.0, # degrees: see candidate_min_separation_m. [row NAV-8]
    "candidate_guesses_each": 250,        # count: guesses seeded around each candidate (20 times 250 is the 5000 guesses). [row NAV-8]
    "candidate_spread_m": 0.05,           # m: standard deviation of the guesses' position around their candidate. [row NAV-8]
    "candidate_spread_deg": 2.5,          # degrees: standard deviation of the guesses' heading around their candidate. [row NAV-8]
    "lost_drive_speed_mps": 0.15,         # m/s: every drive while lost, the creep to clear space and the retry drive (David, 2026-12-08). Was NAV_CFG's 0.3 m/s in NAV-7. [row NAV-8]
    "creep_step_m": 0.10,                 # m: the creep checks the next 0.10 m of forward travel (the footprint grown by creep_clearance_m, swept forward). [row NAV-8]
    "creep_clearance_m": 0.10,            # PROVISIONAL (David 2026-12-12, overnight brief item 16; row NAV-40): m: the margin around the footprint for the creep check (sideways and at the front). Not measured; the 0.10 m is the first guess. [row NAV-8, NAV-40]
    "creep_max_m": 1.0,                   # PROVISIONAL (David 2026-12-12, overnight brief item 16; row NAV-40): m: the most the robot creeps forward to find a clear circle; beyond it, stop "no clear space to turn". Not measured; 1.0 m is the first guess. [row NAV-8, NAV-40]
    # NAV-40 (David 2026-12-12, overnight brief item 16): the creep to clear space may run before the estimate is confident, while lost or relocalizing. It moves
    # only while the lidar alone shows clear space ahead (the creep re-checks the strip every scan and stops when it is blocked). True (the build). False stops the
    # start with "start not clear: N7 forbids the creep". Replaces the creep half of the NAV-15 switch below.
    "allow_creep_while_lost": True,
    # N7 (David, 2026-12-11; row NAV-15), now the retry drive only: no forward driving before the estimate is confident. False (the build): the retry drive after
    # a failed full turn is not made (the start stops with "full turn failed: N7 forbids the retry drive"). True allows it, for David's comparison.
    "allow_forward_before_confident": False,
    # NAV-70 (David, 2026-12-14, item 3g): while lost, a move (the creep, the retry drive, a turn) is allowed when the depth check and the lidar
    # check show it clear, upper body included (src/depth_check.py). True lets the retry drive run when a camera is given to the procedure
    # (the study and any run that supplies one); without a camera the retry gate is allow_forward_before_confident (False: the N7 rule).
    "allow_checked_moves_while_lost": True,
    # NAV-116 (David 2026-12-14, decision 2): with a camera the camera checks run only while the robot stands still. The turn in place is made in
    # steps; before each step, the creep step and the retry drive, the robot stops for look_dwell_s and the checks of that move run at the stop.
    "look_turn_step_deg": 5.0,            # deg: the turn in place per step (the arms' sweep of one step must lie in the view from the stop: at 10 and 20 deg the far-side arm points fall outside every sweep view). PROVISIONAL. [row NAV-116]
    "look_dwell_s": 0.5,                  # s: the stop before the checks of a move (the base comes to rest; the checks then see a still robot). PROVISIONAL. [row NAV-116]
}

# NAV-70 to NAV-73 (David, 2026-12-14, item 3g): the depth check on the neck camera (src/depth_check.py). Every value PROVISIONAL, not measured
# until the study and the calibration of item 3g say otherwise.
DEPTH_CHECK_SPECS = {
    "stride_px": 4,                       # px: the depth samples are every 4th pixel in each direction (160 x 90 per image). PROVISIONAL, a speed setting. [row NAV-70]
    "max_depth_m": 12.0,                  # m: a depth at or beyond this is no return (the background); the lidar's range is 12 m too. PROVISIONAL. [row NAV-70]
    "upper_band_low_m": 0.25,             # m above the floor: the depth check counts points from this height up. The lidar's scan plane is at 0.2217 m and
                                          # covers the band below. PROVISIONAL. [row NAV-70]
    "upper_check_pans_deg": (-90.0, 0.0, 90.0),  # deg: the neck pans of the circle check, level tilt. The neck reaches -90 to +90; the sector behind the
                                          # neck's reach is not seen (a recorded limit). PROVISIONAL. [row NAV-70]
    "aim_pans_deg": (-60.0, -30.0, 0.0, 30.0, 60.0),  # deg: the candidate pans for the camera confirmation's aim (level tilt). PROVISIONAL. [row NAV-72]
    "aim_jump_m": 0.10,                   # m: a depth jump between neighbouring samples that counts as depth structure for the aim. PROVISIONAL. [row NAV-72]
    "confirm_tol_m": 0.05,                # m: a measured and an expected depth agree when they differ by at most this. Chosen from the calibration of item 3g
                                          # (docs/reports, camera_confirm_calibration.py: 12 calibration poses, none of the study's starts). PROVISIONAL. [row NAV-71]
    "confirm_occlusion_m": 0.10,          # m: a measured depth nearer than the map's by more than this is an object in front of the fixture (loose furniture): not compared.
                                          # Without it the loose furniture lowers the share at the true pose (0.56 to 0.9 in the calibration). PROVISIONAL. [row NAV-71]
    "confirm_share": 0.90,                # no unit: the share of comparable samples that must agree for the camera to confirm ("most pixels"). 0.90 passes the
                                          # 12 calibration poses at the true pose (lowest 0.99) and catches a 10 cm along or heading error in all 12. PROVISIONAL. [row NAV-71]
    "confirm_min_samples": 300,           # count: fewest comparable samples; fewer means the view is not enough to confirm. PROVISIONAL. [row NAV-71]
    # NAV-115 to NAV-118 (David 2026-12-14, decision 2): the unseen check looks only at the points the ARMS cover in the planned move (not the whole clear
    # circle, which includes the sector behind the neck and the field below the camera's view). A covered point blocks when no sweep view sees it as
    # empty space; a point hidden by the robot's own arm in every view is not checked.
    "sweep_unseen_counts_as_blocked": True,   # True: an unseen point the arms cover blocks the move (the build). False: the band check only. [row NAV-115]
    "sweep_sample_m": 0.02,               # m: spacing of the sample points of the arm (boxes; meshes by their vertices) and of the drive's steps. PROVISIONAL. [row NAV-116]
    # NAV-118: the sweep views (pan deg, tilt deg below level), each inside the neck clamp table (src/neck_allowed_angles.json, the 30 mm
    # margin, NAV-81/82). Level (0): the arms sit at 1.07 to 1.37 m, so a level view misses the lower part (the vertical field reaches
    # down to about 1.26 m at 0.3 m); the views tilted 50 deg below level see it. Pan 0 at 50 deg is not in the table (not used).
    "sweep_views_deg": ((-90.0, 0.0), (0.0, 0.0), (90.0, 0.0), (-90.0, 50.0), (-70.0, 50.0), (70.0, 50.0), (90.0, 50.0)),
    "seen_tol_m": 0.05,                   # m: a point is seen as empty space when the nearest return at its pixel is at least this much beyond it (less the tolerance). PROVISIONAL. [row NAV-117]
    "own_neighbour_px": 1,                # px: a point is hidden by the robot's own body when an own-body pixel lies this many pixels from its pixel (the depth and own-body samples differ at the robot's edge; one point of 1282 at start pose). PROVISIONAL. [row NAV-117]
}

# NAV-81 to NAV-83 (David 2026-12-14): the neck's allowed (pan, tilt) while the base drives (src/neck_drive.py). The table is written by
# experiments/neck_allowed_angles.py (geometry only, zombie pose, the filter's shapes) into src/neck_allowed_angles.json. The variant in force is
# "without_pan_part_shoulder": the pair head_pan_part vs the shoulder mounts is left out because it is on the filter's never-close list
# (src/safety_filter/config.py, M470, source "decided") and its gap depends on pan only (docs/reports/20261214_2233_neck_geometry_checks.md).
# "with_pan_part_shoulder" (every pair counts) is kept in the table for comparison: it allows no pan at any tilt. The clamp uses the filter's
# shapes, so it is conservative against the real meshes (real mesh gaps 58.7 mm left, 66.3 mm right at the 82 deg pose). The live filter does
# NOT see the neck's real angles (RobotState has no neck; src/safety_filter/shapes.py): this clamp is the only geometric guard for the neck
# while driving. Every value PROVISIONAL. [rows NAV-81, NAV-82, NAV-83]
NECK_DRIVE_SPECS = {
    "table_file": "src/neck_allowed_angles.json",   # the table (per whole degree of tilt: pan intervals [lo, hi] in deg). [row NAV-82]
    "variant_in_force": "without_pan_part_shoulder",   # which table variant the clamp reads: "without_pan_part_shoulder" (in force, M470 never-close pair left out) or "with_pan_part_shoulder" (all pairs, comparison). [row NAV-81]
    "margin_m": 0.03,                               # m: the clearance the table keeps (the filter's robot_robot_m, 30 mm; copied here for the report, the table holds the value it was made with). PROVISIONAL. [row NAV-81]
}

# All camera poses are PLACEHOLDERS until mounting info arrives.
# - The eagle cam is on the neck's tilt link (HEAD_CFG, row M456; PROVISIONAL).
# - pos / look_at / up are in the parent body's frame.
# - The hand frame has the gripper along +Z (TCP at 0.08) and fingers along Y,
#   so the wrist cam sits off to +X and set back so the fingertips are in view.
CAMERA_SPECS = [  # the three policy cameras (eagle, left and right wrist): mounts, look-at points and up vectors in the parent body's frame, placeholders until the mounts are known [row M100]
    {
        "name": "eagle_cam",
        # The eagle camera is on the neck's tilt link (HEAD_CFG, row M456; PROVISIONAL): the colour sensor's optical centre is its body's origin
        # (head.py). pos / look_at / up are in the camera body's frame (x forward, y left, z up): the body is pitched 17 deg below the tilt link's level,
        # so the camera looks 17 deg below level at tilt zero. Colour field of view 100 x 67.67 degrees (16:9), rendered 640 x 360 (row M460).
        "parent": "eagle_cam_body",
        "pos": [0.0, 0.0, 0.0],        # m: the camera sits at its body's origin, the optical centre [row M456]
        "look_at": [1.0, 0.0, 0.0],    # the camera looks along the body's +x (forward) [row M456]
        "up": [0.0, 0.0, 1.0],
        "fovy": EAGLE_FOVY_DEG,
        "resolution": EAGLE_RESOLUTION,
        # Shadows make no visible difference in this view but cost ~10x the
        # render time on the VM; the wrist cams need them for finger contrast.
        "shadows": False,
    },
    {
        "name": "right_wrist_cam",
        "parent": "openarm_right_hand",
        "pos": [0.06, 0.0, -0.03],
        "look_at": [0.0, 0.0, 0.12],
        "up": [1.0, 0.0, 0.0],
        "fovy": ORBBEC_FOVY_DEG,
        "resolution": ORBBEC_RESOLUTION,
    },
    {
        "name": "left_wrist_cam",
        "parent": "openarm_left_hand",
        "pos": [0.06, 0.0, -0.03],
        "look_at": [0.0, 0.0, 0.12],
        "up": [1.0, 0.0, 0.0],
        "fovy": ORBBEC_FOVY_DEG,
        "resolution": ORBBEC_RESOLUTION,
    },
]
