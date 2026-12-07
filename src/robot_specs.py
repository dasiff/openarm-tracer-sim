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
    EAGLE_BODY_SPECS, HEAD_CFG, EAGLE_FOVY_DEG, EAGLE_RESOLUTION: the eagle camera, fixed to the torso (no neck, M153): its body and collision box (Orbbec Gemini 335 stand-in, M158),
        the colour sensor's optics; added by src/cameras.add_eagle_body on the tilt link of the head (HEAD_CFG, row M436).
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

# The eagle camera (David, 2026-10-22, M153, M158): fixed to the torso, no neck. STAND-IN: the Orbbec Gemini 335, values from Orbbec's page
# https://www.orbbec.com/products/stereo-vision-camera/gemini-335/ (read 2026-10-22): colour field of view H 86 x V 55 degrees (16:9), body W x H x D 90 x 25 x 30 mm, weight 97 g.
EAGLE_FOVY_DEG = 55.0   # vertical colour field of view, degrees [row M158]
EAGLE_RESOLUTION = (640, 360)   # (width, height): 640 px wide at the colour sensor's 16:9 aspect [row M158]
EAGLE_BODY_SPECS = {
    "name": "eagle_cam_body",          # the body fixed to the torso that carries the camera, its collision box and the head [row M158]
    "size": (0.015, 0.045, 0.0125),    # m: half sizes of the collision box along the body's x (forward: depth 30 mm), y (sideways: width 90 mm) and z (up: height 25 mm) [row M158]
    "mass": 0.097,                     # kg: 97 g [row M158]
}
# THE TORSO CAMERA ON A BRACKET WITH A PAN-TILT HEAD (David, 2026-12-07). PROVISIONAL: sim only until the hardware team confirms the design.
# It replaces the fixed mount EAGLE_MOUNT (row M166). Frames: the torso link openarm_body_link0 (x forward, y left, z up; parallel to the base's axes).
# The bracket is rigid on the torso (it rides with the pedestal). The head is a pan joint (vertical axis) then a tilt joint (horizontal axis);
# both axes pass through the camera's optical centre (the pivot), so neither motion moves the camera's position, only its direction.
# Every number below is a placeholder for the hardware, in plain words where it is given.
HEAD_CFG = {
    "parent": "openarm_body_link0",    # the torso link the bracket is fixed to [row M436]
    "pivot_pos": (-0.16004, 0.0, 0.99363),  # m: the optical centre, where the pan and the tilt axes cross, in the torso frame. It is the old camera's optical centre (0.03996, 0, 0.89363) moved 0.20 m toward the rear and 0.10 m up. The old optical centre is kept in the decisions log. [row M436]
    "pan_range_deg": (-90.0, 90.0),    # deg: pan limits. 0 = facing straight forward; positive turns the camera left (about the up axis). [row M437]
    "tilt_range_deg": (-10.0, 65.0),   # deg: tilt limits. Positive = down. -10 = 10 degrees above level, 65 = 65 degrees below level. [row M437]
    "home_pan_deg": 0.0,               # deg: the working ("home") pan: straight forward. [row M438]
    "home_tilt_deg": 50.0,             # deg: the working ("home") tilt: 50 degrees below level, the camera's pitch today. [row M438]
    "speed_limit_deg_s": 60.0,         # deg/s: the highest speed of a commanded head move, both joints (the move is a minimum-jerk curve with this peak). [row M439]
    "servo_kp": 1000.0,                # N m per rad: the position servo's stiffness (how hard it pulls toward its target). Stiff enough that gravity sags the tilt by under 0.01 deg at the working pose. Placeholder for a smart servo. [row M440]
    "servo_kv": 2.0,                   # N m s per rad: the servo's damping (resists speed); 2.0 is about critical damping for this stiffness. Placeholder. [row M440]
    "servo_force_limit_nm": 3.0,       # N m: the most torque each servo can give. Placeholder. [row M440]
    "encoder_counts_per_turn": 4096,   # counts: the joint sensor's resolution, 4096 per full turn (about 0.088 degrees per count), like a typical smart servo. The robot code reads joints only through this. [row M441]
    "encoder_noise_deg": 0.0,          # deg: standard deviation of Gaussian noise on each joint reading. 0 = no noise (the default). [row M441]
    "mass_kg": {                       # kg: the head's masses, total 0.80 kg (placeholder). The camera's own 0.097 kg is in EAGLE_BODY_SPECS.
        "bracket": 0.40,               # kg: the bracket on the torso (its plate 0.15 kg and its upright 0.25 kg)
        "pan_servo": 0.12,             # kg: the pan servo, in the pan link
        "pan_yoke": 0.063,             # kg: the arm that carries the tilt axle, in the pan link
        "tilt_servo": 0.12,            # kg: the tilt servo, in the tilt link
        "camera": 0.097,               # kg: the camera body (EAGLE_BODY_SPECS), in the tilt link
    },                                 # [row M442]
    # The bracket's and the head's box geoms (half sizes in m, centres in the torso frame for the bracket; in the pan link's frame for the pan parts
    # and the tilt link's frame for the tilt parts, both at the pivot, at the working pose). PLACEHOLDER shapes, visible in the viewer, with collision.
    # The bracket rises from the torso top (z 0.758 m) rearward, behind the shoulder mounts (30 mm clear of them: the plate's front edge is at x -0.14 m)
    # and out of the camera's view cone (the cone reaches 77.5 deg below level at the working pose: nothing forward of about 0.22 x |height below the pivot|
    # may be inside it); the upright carries the pan servo up to the pivot's height. (camera-head 2026-12-07, decision M450.) The pan servo hangs BELOW the pivot in the pan link (out of the camera's cone), the yoke carries the tilt axle on the
    # -y side and the tilt servo sits BESIDE the camera on the +y side, in the tilt link, so nothing stands in front of the lens (M451).
    "bracket_boxes": (                 # (name, centre, half sizes, mass kg)
        ("head_bracket_plate", (-0.19, 0.0, 0.768), (0.05, 0.02, 0.010), 0.15),      # the plate at the torso's top (z 0.758 m), from x -0.24 to -0.14 m: a standoff behind the torso's rear face (x -0.042 m); its front edge keeps out of the camera's view cone
        ("head_bracket_upright", (-0.20, 0.0, 0.854), (0.015, 0.02, 0.076), 0.25),   # the upright, z 0.778 to 0.930 m: carries the pan servo's underside to the pivot's height
    ),
    "head_boxes": (                    # the pan link and the tilt link, in each link's frame; the boxes are placeholders
        ("head_pan_servo", "pan", (-0.05, 0.0, -0.05), (0.025, 0.02, 0.02), 0.12),    # below the pivot and to the rear: its underside rests on the upright's top
        ("head_pan_yoke", "pan", (0.0, -0.052, 0.0), (0.02, 0.004, 0.03), 0.063),     # the yoke on the -y side of the camera, carrying the tilt axle
        ("head_tilt_servo", "tilt", (0.0, 0.067, 0.0), (0.015, 0.02, 0.02), 0.12),    # beside the camera on the +y side, on the tilt axis
    ),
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

# The localization map (navigation stage 2; src/localization_map.py; design plan 13.1, two-maps rule). One horizontal slice of the fixed scene at the
# lidar's scan plane height (LIDAR_SPECS, read from the model: not typed in). The planner grid (src/nav_grid.py, 5 cm) is a different map and is unchanged.
LOCALIZATION_MAP_SPECS = {
    "cell_m": 0.01,                        # m: the edge of one cell of the localization map, 1 cm (David, 2026-11-29; decision row M350). At 2 cm the endpoint check failed: an endpoint on the edge of a thin object (a cart leg, the stool post) read the 2 cm cell diagonal, 0.0283 m. At 1 cm every lidar endpoint on a thin object sits within one cell of an obstacle, and the diagonal is 0.0141 m. The per-beam lookup cost does not change; the grid is 1256 x 1256 cells, the build a few seconds, and the cache a little larger. PROVISIONAL. [rows M345, M350]
    "margin_m": 0.2,                       # m: the map covers the outside faces of the four walls plus this much on every side (room for the particle guesses and for beams that run past the walls). PROVISIONAL. [row M345]
    "cache_dir": "data/localization_map",  # folder under the project root for the cached grids (git-ignored data); rebuilt by itself when its staleness key changes. [row M345]
}

# All camera poses are PLACEHOLDERS until mounting info arrives.
# - The eagle cam is robot mounted on the head's tilt link (no neck; HEAD_CFG, row M436; PROVISIONAL).
# - pos / look_at / up are in the parent body's frame.
# - The hand frame has the gripper along +Z (TCP at 0.08) and fingers along Y,
#   so the wrist cam sits off to +X and set back so the fingertips are in view.
CAMERA_SPECS = [  # the three policy cameras (eagle, left and right wrist): mounts, look-at points and up vectors in the parent body's frame, placeholders until the mounts are known [row M100]
    {
        "name": "eagle_cam",
        # The eagle camera is FIXED to the torso (design plan 14, M153): the colour sensor of the Orbbec Gemini 335 stand-in (M158) on the front face of its body (EAGLE_BODY_SPECS,
        # on the head's tilt link, its optical centre on the pan and tilt axes, HEAD_CFG). pos / look_at / up are in the camera body's frame (x forward, y left, z up): 0.5 mm in front of the body's front face, looking straight
        # forward, level. The colour field of view is 86 x 55 degrees (16:9): 55 degrees vertical, rendered 640 x 360.
        "parent": "eagle_cam_body",
        "pos": [EAGLE_BODY_SPECS["size"][0] + 0.0005, 0.0, 0.0],
        "look_at": [EAGLE_BODY_SPECS["size"][0] + 1.0005, 0.0, 0.0],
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
