"""Reads the team's neck CAD (assets/neck/OstrichArm.STEP, SolidWorks, mm, Y up) and writes the neck's real geometry for src/head.py.

Frames (robot): forward = file +z, left = file +x, up = file +y (mm in the file). The neck frame is the one src/head.py has always used:
origin at the pan axis at the bottom of the mounting plate, x forward, y left, z up. In file coordinates the pan axis is at
(forward -9.5, left -10.0) and the plate's bottom face at up -3.0; the neck frame is the file frame minus that point (NECK_ORIGIN_CAD).

Bodies (the same three moving bodies as the box build, plus the camera):
  head_bracket  FIXED  the mounting plate (solid 20) and the pan servo: case, cap, base, pin, lugs (solids 0, 1, 2, 4, 5, 6)
  head_pan      PAN    the pan horn, the side frame, the tilt servo: case, cap, base, LED cap, lugs (solids 3, 17, 8, 9, 10, 12, 15, 16)
  head_tilt     TILT   the camera mount, the U-bracket, the tilt horn, the idle horn and cap (solids 7, 18, 11, 13, 14)
  eagle_cam_body  the camera: the ZED body (solid 19), in the camera body frame (origin at the optical centre, pitched by the camera)

Tilt-subassembly yaw: the tilt axis and the camera's axis are turned about up by PSI (about -0.745 deg) in the CAD. The tilt body's frame
carries this yaw (src/head.py), so its geometry here is written in that yawed frame: G = Rz(-PSI) (P - A) for a neck-frame point P, A the tilt
axis origin.

Outputs (all written atomically; a failed run leaves the old files):
  assets/neck/neck_cad.json            the solid table (group, body, volume, mass, hull file), the filter boxes, the check table, the lens
  assets/neck/head_<fixed|pan|tilt|camera>.stl  one simplified visual mesh per body, metres, in that body's frame (under 1 MB each)
  assets/neck/collision/<label>.stl    one convex hull per solid (metres, body frame); MuJoCo uses each as a convex collision geom

CAD tooling is NOT installed (David, 2026-12-09: no longer needed). To run this script again it needs its own
venv with cadquery-ocp and trimesh (OCP reads the STEP); do not install them into the simulation venv. The simulator
reads the committed assets/neck files and needs none of these packages.

Run (in that separate venv): python tools/neck_cad.py
"""

import hashlib
import json
import math
import os
import sys
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import head as H  # noqa: E402
from src import robot_specs  # noqa: E402

STEP_FILE = ROOT / "assets" / "neck" / "OstrichArm.STEP"
OUT_DIR = ROOT / "assets" / "neck"
JSON_FILE = OUT_DIR / "neck_cad.json"
COLLISION_DIR = OUT_DIR / "collision"

# The file's pan axis and plate bottom (robot frame, mm): the neck frame's origin. Measured from the pan cylinders (r 7 through
# (-9.5, -10.0)) and the plate's bottom plane (up -3.0).
NECK_ORIGIN_CAD = np.array([-9.5, -10.0, -3.0])
# The tilt axis in the neck frame at tilt zero (mm): on the pan axis, 56.5 mm above the plate bottom.
TILT_AXIS_MM = np.array([0.0, 0.0, 56.5])

# Solid index (the reader's order, 21 solids) -> (label, group, volume check in mm^3). The check guards against a different file.
SOLID_TABLE = {
    20: ("head_bracket_plate", "head_bracket", 14155.0),
    0: ("pan_servo_case_top", "head_bracket", 9546.0),
    2: ("pan_servo_case_base", "head_bracket", 2595.0),
    1: ("pan_servo_cap", "head_bracket", 2072.0),
    4: ("pan_servo_pin", "head_bracket", 32.0),
    5: ("pan_servo_lug_a", "head_bracket", 107.0),
    6: ("pan_servo_lug_b", "head_bracket", 107.0),
    3: ("pan_horn", "head_pan", 577.0),
    17: ("pan_side_frame", "head_pan", 1209.0),
    8: ("tilt_servo_case", "head_pan", 9546.0),
    9: ("tilt_servo_cap", "head_pan", 2072.0),
    10: ("tilt_servo_base", "head_pan", 2595.0),
    12: ("tilt_servo_led_cap", "head_pan", 32.0),
    15: ("tilt_servo_lug_a", "head_pan", 107.0),
    16: ("tilt_servo_lug_b", "head_pan", 107.0),
    7: ("camera_mount", "head_tilt", 2527.0),
    18: ("head_tilt_bracket", "head_tilt", 9108.0),
    11: ("tilt_horn", "head_tilt", 577.0),
    13: ("idle_horn", "head_tilt", 465.0),
    14: ("idle_cap", "head_tilt", 65.0),
    19: ("eagle_cam_body_box", "eagle_cam_body", 187211.0),
}
SERVO_SOLIDS = {"pan": (0, 1, 2, 4, 5, 6), "tilt": (8, 9, 10, 12, 15, 16)}   # servo mass is shared over the solids by volume
FILTER_BOXES = {                     # filter shape id -> (solid indices, body that carries it)
    "head_bracket_plate": ((20,), "head_bracket"),
    "head_pan_servo": (SERVO_SOLIDS["pan"], "head_bracket"),
    "head_pan_part": ((3, 17, 8, 9, 10, 12, 15, 16), "head_pan"),
    "head_tilt_bracket": ((7, 18, 11, 13, 14), "head_tilt"),
    "eagle_cam_body_box": ((19,), "eagle_cam_body"),
}
# The camera and tilt numbers this build replaces (rows M456 to M459 before this change), for the difference table.
BUILT_BEFORE = {
    "plate_fwd": (-27.0, 12.0), "plate_left": (-36.6, 36.6), "plate_up": (0.0, 26.0),
    "pan_part_fwd": (-10.2, 10.2), "pan_part_left": (-14.4, 14.4), "pan_part_up": (23.4, 66.0),
    "tilt_bracket_fwd": (-12.0, 23.2), "tilt_bracket_left": (-34.1, 34.0), "tilt_bracket_up": (48.5, 82.3),
    "camera_fwd": (-12.1, 33.8), "camera_left": (-82.1, 81.8), "camera_up": (72.5, 113.1),
    "tilt_axis_fwd": 0.0, "tilt_axis_up": 56.5, "lens_mid": (28.5, 0.0, 88.0), "lens_spacing": 120.0,
    "camera_pitch_deg": 17.0, "camera_yaw_deg": 0.0, "tilt_axis_yaw_deg": 0.0,
}
# Materials (decided in row M465; the frame and plate materials are not given by the team, so these are assumptions to confirm)
DENSITY_G_CM3 = {"aluminium": 2.70, "printed_pla": 1.24}
MATERIAL_OF = {"head_bracket_plate": "aluminium"}            # every other solid is a printed part, except the servos and the camera
SERVO_MASS_KG = 0.023                                         # each servo's mass, row M465 (the team's figure)
CAMERA_MASS_KG = 0.25                                         # the camera stays the placeholder mass (row M459)
DEFLECTION_STEPS_MM = (0.1, 0.15, 0.2, 0.3, 0.5)              # visual tessellation: the coarsest that keeps each body's STL under 1 MB
STL_LIMIT_BYTES = 1_000_000
VISUAL_NAME = {"head_bracket": "fixed", "head_pan": "pan", "head_tilt": "tilt", "eagle_cam_body": "camera"}


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def ry(a):
    """Rotation about +left (robot y): positive turns the forward axis down (src/head.py _rot_y)."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def file_to_robot(p):
    """File (x, y, z) mm -> robot (forward, left, up) mm: forward = z, left = x, up = y."""
    return np.stack([p[..., 2], p[..., 0], p[..., 1]], axis=-1)


def read_solids(path):
    """The STEP file's solids as lists of triangles (robot frame, mm) and volumes (mm^3), via OCP."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    rd = STEPControl_Reader()
    if rd.ReadFile(str(path)) != IFSelect_RetDone:
        raise SystemExit(f"cannot read {path}")
    rd.TransferRoots()
    shape = rd.OneShape()
    solids = []
    e = TopExp_Explorer(shape, TopAbs_SOLID)
    while e.More():
        solids.append(TopoDS.Solid(e.Current()))
        e.Next()
    if len(solids) != 21:
        raise SystemExit(f"expected 21 solids, found {len(solids)}: not the neck file this tool was written for")
    out = []
    for s in solids:
        gp = GProp_GProps()
        BRepGProp.VolumeProperties_s(s, gp)
        out.append({"volume_mm3": float(gp.Mass())})
    return solids, out


def tessellate(solids, defl_mm):
    """Triangles per solid (robot frame, mm): list of (vertices (n,3), faces (m,3))."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    result = []
    for s in solids:
        BRepMesh_IncrementalMesh(s, float(defl_mm), False, 0.5, True)
        verts, faces, base = [], [], 0
        fe = TopExp_Explorer(s, TopAbs_FACE)
        while fe.More():
            f = TopoDS.Face(fe.Current())
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(f, loc)
            if tri is not None:
                trsf = loc.Transformation()
                n = tri.NbNodes()
                pts = np.array([[tri.Node(i + 1).Transformed(trsf).X(), tri.Node(i + 1).Transformed(trsf).Y(),
                                 tri.Node(i + 1).Transformed(trsf).Z()] for i in range(n)], dtype=float)
                tf = np.array([[tri.Triangle(i + 1).Value(1), tri.Triangle(i + 1).Value(2), tri.Triangle(i + 1).Value(3)]
                               for i in range(tri.NbTriangles())], dtype=int) - 1 + base
                if f.Orientation() == TopAbs_REVERSED:
                    tf = tf[:, ::-1]
                verts.append(pts)
                faces.append(tf)
                base += n
            fe.Next()
        V = np.vstack(verts)
        F = np.vstack(faces)
        result.append((file_to_robot(V), F))
    return result


def body_transform(body):
    """Maps neck-frame points (mm) into the body's frame: (rotation 3x3, translation mm). The body's frame origin and orientation:
    FIXED and PAN: the neck frame; TILT: the tilt axis origin, yawed by PSI; the camera: its origin (the optical centre) in the TILT frame,
    pitched by the camera's pitch (rotation Ry(pitch) from the TILT frame)."""
    if body in ("head_bracket", "head_pan"):
        return np.eye(3), np.zeros(3)
    yaw_inv = rz(-PSI)
    if body == "head_tilt":
        return yaw_inv, -yaw_inv @ TILT_AXIS_MM
    if body == "eagle_cam_body":
        R_tilt, t_tilt = body_transform("head_tilt")
        optical_tilt = optical_in_tilt_frame()
        R_cam = ry(math.radians(CAMERA_PITCH_DEG))
        # point in camera frame: R_cam^T (G - optical_tilt) where G = R_tilt P + t_tilt
        return R_cam.T @ R_tilt, R_cam.T @ (t_tilt - optical_tilt)
    raise ValueError(body)


HC = robot_specs.HEAD_CFG                    # the neck's numbers (src/robot_specs.py); the camera and tilt frames come from src/head.py
PSI = math.radians(HC["tilt_subassembly_yaw_deg"])   # the tilt subassembly's yaw about up (row M465; CAD -0.745 deg)
CAMERA_PITCH_DEG = HC["camera_pitch_deg"]     # the design's camera pitch (row M463); the CAD gives 16.71 deg, within 0.5 deg


def optical_in_neck():
    """The optical centre in the neck frame at tilt zero, mm (the left lens; src/head.py camera_geometry)."""
    return H.camera_geometry(HC)["optical_neck"] * 1000.0


def optical_in_tilt_frame():
    """The optical centre in the tilt frame, mm (the camera body's origin; src/head.py camera_geometry)."""
    return H.camera_geometry(HC)["optical"] * 1000.0



def to_body(points_neck, body):
    if body == "eagle_cam_body":
        R, t = body_transform(body)
        return points_neck @ R.T + t
    R, t = body_transform(body)
    return points_neck @ R.T + t


def fit_check(verts_neck):
    """Axis-aligned extents of neck-frame points (mm): (fwd, left, up) ranges."""
    return {"fwd": [float(verts_neck[:, 0].min()), float(verts_neck[:, 0].max())],
            "left": [float(verts_neck[:, 1].min()), float(verts_neck[:, 1].max())],
            "up": [float(verts_neck[:, 2].min()), float(verts_neck[:, 2].max())]}


def oriented_box(points):
    """Minimum-volume oriented box of points (body frame, mm): (centre, rotation matrix, half sizes)."""
    import trimesh
    T, ext = trimesh.bounds.oriented_bounds(points)
    R = T[:3, :3].T
    centre_local = T[:3, 3]
    R_out = T[:3, :3]
    # trimesh returns the transform that maps the box to the origin: the box centre in the body frame is inverse(T) applied to 0
    centre = np.linalg.inv(T)[:3, 3]
    half = np.asarray(ext) / 2.0
    return centre, R_out.T, half


def rot_to_wxyz(R):
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return [float(w), float(x), float(y), float(z)]


def barrel_fronts(zed_solid):
    """The two lens barrels (cylinders of radius 10 mm on the ZED solid): their front end centres (robot frame, mm) and the lens axis
    (unit, robot frame, pointing forward). The front is the end with the larger forward coordinate."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    fronts, axes = [], []
    fe = TopExp_Explorer(zed_solid, TopAbs_FACE)
    while fe.More():
        ad = BRepAdaptor_Surface(TopoDS.Face(fe.Current()))
        if ad.GetType() == GeomAbs_Cylinder and abs(ad.Cylinder().Radius() - 10.0) < 1e-3:
            ax = ad.Cylinder().Axis()
            O = file_to_robot(np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()]))
            A = file_to_robot(np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()]))
            if A[0] < 0:
                A = -A
            ends = [O + ad.FirstVParameter() * A, O + ad.LastVParameter() * A]
            fronts.append(max(ends, key=lambda p: p[0]))
            axes.append(A / np.linalg.norm(A))
        fe.Next()
    # Each barrel is split into two cylinder faces that share the same end circle: keep one front per distinct end point
    uniq = {}
    for f in fronts:
        uniq.setdefault(tuple(np.round(f, 2)), f)
    fronts = list(uniq.values())
    if len(fronts) != 2:
        raise SystemExit(f"expected two lens barrels on the camera solid, found {len(fronts)}")
    axis = np.mean(axes, axis=0)
    return fronts, axis / np.linalg.norm(axis)


def write_atomic(path, data, binary=False):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    if binary:
        tmp.write_bytes(data)
    else:
        tmp.write_text(data, encoding="utf-8")
    os.replace(tmp, path)


def main():
    import trimesh

    raw = STEP_FILE.read_bytes()
    md5 = hashlib.md5(raw).hexdigest()
    solids, vols = read_solids(STEP_FILE)
    for i, sol in enumerate(solids):
        label, group, check = SOLID_TABLE[i]
        if abs(vols[i]["volume_mm3"] - check) > max(1.0, 0.005 * check):
            raise SystemExit(f"solid {i} ({label}): volume {vols[i]['volume_mm3']:.1f} mm3, expected {check}: not this file")

    # Tessellate: each solid's triangles in the robot frame (mm). Visual meshes per body use the coarsest step that fits the limit.
    tri_mm = None
    for step in DEFLECTION_STEPS_MM:
        tri_mm = tessellate(solids, step)
        ok = True
        visual_sizes = {}
        for body in ("head_bracket", "head_pan", "head_tilt", "eagle_cam_body"):
            idx = [i for i in range(21) if SOLID_TABLE[i][1] == body]
            F = sum(len(tri_mm[i][1]) for i in idx)
            size = 84 + 50 * F
            visual_sizes[body] = size
            if size >= STL_LIMIT_BYTES:
                ok = False
        if ok:
            break
    else:
        raise SystemExit("visual meshes do not fit under 1 MB even at the coarsest step")

    # Neck-frame vertices (mm) per solid
    neck = {}
    for i in range(21):
        V_robot, F = tri_mm[i]
        neck[i] = (V_robot - NECK_ORIGIN_CAD, F)

    # Mass per solid (kg): plate aluminium, printed parts PLA, servo mass shared by volume, camera placeholder
    mass = {}
    for servo, idx in SERVO_SOLIDS.items():
        tot = sum(vols[i]["volume_mm3"] for i in idx)
        for i in idx:
            mass[i] = SERVO_MASS_KG * vols[i]["volume_mm3"] / tot
    mass[19] = CAMERA_MASS_KG
    for i in range(21):
        if i in mass:
            continue
        label = SOLID_TABLE[i][0]
        dens = DENSITY_G_CM3[MATERIAL_OF.get(label, "printed_pla")]
        mass[i] = dens * vols[i]["volume_mm3"] / 1000.0 / 1000.0      # g/cm3 * cm3 = g; /1000 kg

    # Visual meshes (per body) and collision hulls (per solid), in each body's frame, metres
    COLLISION_DIR.mkdir(parents=True, exist_ok=True)
    visual_files, hull_files, solid_rows = {}, {}, []
    for body in ("head_bracket", "head_pan", "head_tilt", "eagle_cam_body"):
        parts_V, parts_F, base = [], [], 0
        for i in range(21):
            label, group, _ = SOLID_TABLE[i]
            if group != body:
                continue
            V_neck, F = neck[i]
            V_body = to_body(V_neck, body) / 1000.0
            parts_V.append(V_body)
            parts_F.append(F + base)
            base += len(V_body)
            hull = trimesh.convex.convex_hull(V_body)
            hpath = COLLISION_DIR / f"{label}.stl"
            hull.export(str(hpath.with_name(hpath.name + ".tmp")), file_type="stl")
            os.replace(str(hpath.with_name(hpath.name + ".tmp")), hpath)
            hull_files[label] = str(hpath.relative_to(ROOT))
        mesh = trimesh.Trimesh(vertices=np.vstack(parts_V), faces=np.vstack(parts_F), process=False)
        vpath = OUT_DIR / f"head_{VISUAL_NAME[body]}.stl"
        vpath.parent.mkdir(parents=True, exist_ok=True)
        tmp = vpath.with_name(vpath.name + ".tmp")
        mesh.export(str(tmp), file_type="stl")
        size = os.path.getsize(tmp)
        if size >= STL_LIMIT_BYTES:
            raise SystemExit(f"{vpath.name} is {size} bytes (limit {STL_LIMIT_BYTES})")
        os.replace(tmp, vpath)
        visual_files[body] = {"file": str(vpath.relative_to(ROOT)), "bytes": size, "triangles": int(len(mesh.faces)),
                              "deflection_mm": DEFLECTION_STEPS_MM[0]}

    for i in range(21):
        label, group, _ = SOLID_TABLE[i]
        solid_rows.append({"solid": i, "label": label, "body": group, "volume_cm3": round(vols[i]["volume_mm3"] / 1000.0, 4),
                           "mass_kg": round(float(mass[i]), 6),
                           "material": "servo" if i in SERVO_SOLIDS["pan"] + SERVO_SOLIDS["tilt"] else
                           ("camera" if i == 19 else MATERIAL_OF.get(label, "printed_pla")),
                           "hull_file": hull_files[label]})

    # Filter boxes: min-volume oriented box of each group's points in its body frame
    filter_boxes = {}
    for sid, (idx, body) in FILTER_BOXES.items():
        pts = np.vstack([to_body(neck[i][0], body) for i in idx])
        centre, R, half = oriented_box(pts)
        filter_boxes[sid] = {"body": body, "solids": [SOLID_TABLE[i][0] for i in idx], "centre_m": [float(v) / 1000.0 for v in centre],
                             "quat_wxyz": rot_to_wxyz(R), "half_m": [float(v) / 1000.0 for v in half]}

    # Check table: CAD values in the neck frame vs the build's numbers
    ext = {}
    for sid, (idx, body) in FILTER_BOXES.items():
        pts_neck = np.vstack([neck[i][0] for i in idx])
        ext[sid] = fit_check(pts_neck)
    # The pan axis and the tilt axis from the CAD cylinders (file frame, mm), relative to the neck frame
    lens = {"midpoint_cad_neck": None}
    check = {
        "plate_extents_cad": ext["head_bracket_plate"], "plate_built": {"fwd": BUILT_BEFORE["plate_fwd"],
                                                                         "left": BUILT_BEFORE["plate_left"], "up": BUILT_BEFORE["plate_up"]},
        "pan_part_extents_cad": ext["head_pan_part"], "tilt_bracket_extents_cad": ext["head_tilt_bracket"],
        "camera_extents_cad": ext["eagle_cam_body_box"],
        "camera_built": {"fwd": BUILT_BEFORE["camera_fwd"], "left": BUILT_BEFORE["camera_left"], "up": BUILT_BEFORE["camera_up"]},
        "tilt_axis_cad_neck_mm": {"fwd": -9.5 - NECK_ORIGIN_CAD[0], "up": 53.5 - NECK_ORIGIN_CAD[2]},
        "tilt_axis_yaw_deg_cad": math.degrees(math.atan2(0.013, 1.0)) * -1.0,
        "lens_midpoint_built_mm": list(BUILT_BEFORE["lens_mid"]), "camera_pitch_deg_built": BUILT_BEFORE["camera_pitch_deg"],
        "lens_spacing_cad_mm": 119.99,
    }
    # The CAD lens fronts: the two r 10 lens barrels' front end circles (their cylinder faces' end points), in the neck frame
    fronts, axis_cad = barrel_fronts(solids[19])
    fronts_neck = [f - NECK_ORIGIN_CAD for f in fronts]
    left_front = max(fronts_neck, key=lambda p: p[1])
    right_front = min(fronts_neck, key=lambda p: p[1])
    mid_front = 0.5 * (left_front + right_front)
    check["lens_cad"] = {"left_front_neck_mm": left_front.tolist(), "right_front_neck_mm": right_front.tolist(),
                         "midpoint_front_neck_mm": mid_front.tolist(), "spacing_mm": float(left_front[1] - right_front[1]),
                         "axis_cad": axis_cad.tolist()}
    check["camera_pitch_deg_cad"] = math.degrees(math.atan2(-axis_cad[2], math.hypot(axis_cad[0], axis_cad[1])))
    check["camera_yaw_deg_cad"] = math.degrees(math.atan2(axis_cad[1], axis_cad[0]))

    doc = {
        "schema": 1,
        "source": {"file": str(STEP_FILE.relative_to(ROOT)), "md5": md5, "units": "mm in the file; robot frame forward = z, left = x, up = y"},
        "tool": "tools/neck_cad.py",
        "neck_origin_cad_mm": NECK_ORIGIN_CAD.tolist(),
        "tilt_axis_neck_mm": TILT_AXIS_MM.tolist(),
        "tilt_subassembly_yaw_deg": math.degrees(PSI),
        "camera": {"pitch_deg": CAMERA_PITCH_DEG, "left_offset_mm": HC["camera_left_offset_mm"], "setback_mm": HC["optical_setback_mm"],
                   "optical_in_tilt_frame_m": (optical_in_tilt_frame() / 1000.0).tolist(),
                   "optical_in_neck_m": (optical_in_neck() / 1000.0).tolist()},
        "densities_g_cm3": DENSITY_G_CM3, "servo_mass_kg": SERVO_MASS_KG, "camera_mass_kg": CAMERA_MASS_KG,
        "solids": solid_rows, "visual": visual_files, "filter_boxes": filter_boxes,
        "masses_kg": {b: round(sum(r["mass_kg"] for r in solid_rows if r["body"] == b), 6)
                      for b in ("head_bracket", "head_pan", "head_tilt", "eagle_cam_body")},
        "check": check,
    }
    write_atomic(JSON_FILE, json.dumps(doc, indent=1) + "\n")
    print(f"wrote {JSON_FILE.relative_to(ROOT)}; visual meshes:")
    for b, v in visual_files.items():
        print(f"  {b:15s} {v['file']}  {v['bytes']} bytes  {v['triangles']} triangles")
    print("masses kg:", doc["masses_kg"])


if __name__ == "__main__":
    main()
