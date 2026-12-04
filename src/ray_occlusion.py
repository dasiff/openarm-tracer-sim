"""Ray occlusion test (DECIDED 2026-12-02, task aa62 follow-up Part 2; decisions-log row M419, PROVISIONAL): how much of a target object the robot
hides from the eagle camera, by straight rays. It replaces the segmentation render (src/stance_checks.py OcclusionMeter, kept as the oracle).

Pure numpy: no MuJoCo, no render, no live state. The caller (src/scratch_state.py, a door) gives the numbers: the camera pose and its field of view,
the target's shape, and the occluders' shapes (the robot's arm shapes at the sensed joint angles, the other objects and loose furniture from the world
model, the map's fixture boxes).

Method, for one target (the beaker or the hotplate):
  1. Sample RAY_CFG["points"] points spread over the camera-facing side of the target's shape (faces or lateral surface and top whose outward
     normal points at the camera). Points facing away are dropped before the sample is taken.
  2. (a) a point counts only when it projects inside the camera's image (resolution and field of view);
     (b) a straight segment from the camera to the point must not meet any occluder before the point (the target itself is never an occluder).
  3. visible fraction = points passing (a) and (b) / points sampled. The target is visible when this is at least
     STANCE_REQUIREMENTS["occlusion_min_visible"] (the 60 % rule, M382).

Occluder shapes: "box" (oriented: centre, axes R, half sizes) and "sphere" (centre, radius). The adapter turns a robot capsule or cylinder into a chain
of spheres along its axis and a mesh into its bounding sphere; these are the "simple shapes" of the test. RAY_CFG["inflate_mm"] grows every occluder
by that margin (0 for now: the hook for position uncertainty later).
"""

import numpy as np

EPS = 1e-9


def _points_on_box(centre, R, half, n_per_face, cam):
    """Grid points on the faces of an oriented box whose outward normal faces the camera. Returns (points, normals), unsampled."""
    pts, nrm = [], []
    for ax in range(3):
        u_ax, v_ax = [a for a in range(3) if a != ax]
        for sgn in (-1.0, 1.0):
            n = sgn * R[:, ax]
            face_c = centre + sgn * half[ax] * R[:, ax]
            if float(n @ (cam - face_c)) <= 0.0:
                continue                                   # the face points away from the camera
            g = (np.arange(n_per_face) + 0.5) / n_per_face
            uu, vv = np.meshgrid(g * 2 - 1, g * 2 - 1)
            P = (face_c[None, :] + uu.ravel()[:, None] * half[u_ax] * R[:, u_ax][None, :] + vv.ravel()[:, None] * half[v_ax] * R[:, v_ax][None, :])
            pts.append(P)
            nrm.append(np.repeat(n[None, :], P.shape[0], axis=0))
    if not pts:
        return np.zeros((0, 3)), np.zeros((0, 3))
    return np.vstack(pts), np.vstack(nrm)


def _points_on_cylinder(bottom, up, radius, height, n_side, cam):
    """Grid points on the lateral side (outward normal, camera-facing) and on the top cap (when the camera is above it)."""
    up = up / np.linalg.norm(up)
    a = np.cross(up, [1.0, 0.0, 0.0])
    if np.linalg.norm(a) < 1e-6:
        a = np.cross(up, [0.0, 1.0, 0.0])
    a /= np.linalg.norm(a)
    b = np.cross(up, a)
    pts, nrm = [], []
    th = np.linspace(0.0, 2.0 * np.pi, 4 * n_side, endpoint=False)
    zs = (np.arange(n_side) + 0.5) / n_side * height
    T, Z = np.meshgrid(th, zs)
    rad = np.outer(np.cos(th), a) + np.outer(np.sin(th), b)                  # (4 n_side, 3) outward normals
    side_p = bottom[None, None, :] + radius * np.stack([np.cos(T), np.sin(T)], -1) @ np.stack([a, b]) + Z[..., None] * up[None, None, :]
    side_p = side_p.reshape(-1, 3)
    side_n = np.repeat(rad[None, :, :], n_side, axis=0).reshape(-1, 3)
    facing = np.einsum("ij,ij->i", side_n, cam[None, :] - side_p) > 0.0
    pts.append(side_p[facing])
    nrm.append(side_n[facing])
    top = bottom + height * up
    if float(up @ (cam - top)) > 0.0:
        g = (np.arange(n_side) + 0.5) / n_side * 2 - 1
        uu, vv = np.meshgrid(g, g)
        m = (uu ** 2 + vv ** 2) <= 1.0
        cap = top[None, :] + radius * (uu[m][:, None] * a[None, :] + vv[m][:, None] * b[None, :])
        pts.append(cap)
        nrm.append(np.repeat(up[None, :], cap.shape[0], axis=0))
    return np.vstack(pts), np.vstack(nrm)


def target_surface_points(shape, cam, n_points):
    """n_points points spread over the camera-facing surface of a target, evenly chosen from the facing candidates (deterministic).

    Args:
        shape (dict): {"kind": "box", "centre", "R", "half"} or {"kind": "cylinder", "bottom", "up", "radius", "height"}.
        cam (numpy.ndarray): (3,) camera position, metres.
        n_points (int): How many points to return (fewer only when the object has fewer facing candidates).

    Returns:
        numpy.ndarray: (k, 3) points, k <= n_points.
    """
    if shape["kind"] == "box":
        P, _ = _points_on_box(np.asarray(shape["centre"], float), np.asarray(shape["R"], float), np.asarray(shape["half"], float), 12, cam)
    elif shape["kind"] == "cylinder":
        P, _ = _points_on_cylinder(np.asarray(shape["bottom"], float), np.asarray(shape["up"], float), float(shape["radius"]),
                                   float(shape["height"]), 12, cam)
    else:
        raise ValueError(f"target shape kind {shape['kind']!r} is not one of box, cylinder")
    if len(P) <= n_points:
        return P
    idx = np.round(np.linspace(0, len(P) - 1, n_points)).astype(int)
    return P[idx]


def project(points, cam_pos, cam_R, fovy_deg, width, height):
    """Image coordinates (u, v) and whether each point is in front of the camera and inside the image.

    The camera looks along its own -z axis (the MuJoCo convention); the focal length in pixels follows from the vertical field of view, square pixels.
    """
    pc = (np.asarray(points, float) - cam_pos[None, :]) @ cam_R                 # camera frame (columns of cam_R are its axes)
    depth = -pc[:, 2]
    f = 0.5 * height / np.tan(np.deg2rad(fovy_deg) / 2.0)
    with np.errstate(divide="ignore", invalid="ignore"):
        u = f * pc[:, 0] / depth + 0.5 * width
        v = -f * pc[:, 1] / depth + 0.5 * height
    inside = (depth > EPS) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return u, v, inside


def _hits_box(c, p, centre, R, half):
    """True when the open segment c-p meets the oriented box before p (entry strictly inside (0, 1))."""
    o = R.T @ (c - centre)
    d = R.T @ (p - c)
    tmin, tmax = -np.inf, np.inf
    for i in range(3):
        if abs(d[i]) < 1e-12:
            if abs(o[i]) > half[i]:
                return False
            continue
        t1, t2 = (-half[i] - o[i]) / d[i], (half[i] - o[i]) / d[i]
        lo, hi = min(t1, t2), max(t1, t2)
        tmin, tmax = max(tmin, lo), min(tmax, hi)
        if tmin > tmax:
            return False
    enter = max(tmin, 0.0)
    return enter < min(tmax, 1.0) - 1e-6 and enter < 1.0 - 1e-6


def _hits_sphere(c, p, centre, r):
    """True when the open segment c-p meets the sphere before p."""
    d = p - c
    L = float(d @ d)
    if L < EPS:
        return False
    f = c - centre
    b = 2.0 * float(f @ d)
    cc = float(f @ f) - r * r
    disc = b * b - 4.0 * L * cc
    if disc < 0.0:
        return False
    s = np.sqrt(disc)
    t_near = (-b - s) / (2.0 * L)
    t_far = (-b + s) / (2.0 * L)
    if t_far <= 1e-6:                                             # the sphere is behind the point, or the camera is past it
        return False
    enter = max(t_near, 0.0)
    return enter < 1.0 - 1e-6


def visible_fraction(shape, occluders, camera, n_points=50, inflate_m=0.0, width=None, height=None, fovy_deg=None):
    """The ray test of one target.

    Args:
        shape (dict): The target's shape (see target_surface_points).
        occluders (list of dict): {"kind": "box", "centre", "R", "half"} or {"kind": "sphere", "centre", "r"}. Each is grown by inflate_m.
        camera (dict): {"pos": (3,), "R": (3, 3) columns are the camera axes (MuJoCo convention), "fovy_deg": float, "width": int, "height": int}.
        n_points (int): How many points to sample on the camera-facing side.
        inflate_m (float): The margin added to each occluder (metres).

    Returns:
        dict: "fraction" (visible points / sampled points, float; nan when there are no points), "sampled", "in_image", "unblocked" (counts), and "points" (the sampled points).
    """
    cam = np.asarray(camera["pos"], float)
    R = np.asarray(camera["R"], float)
    P = target_surface_points(shape, cam, n_points)
    n = len(P)
    if n == 0:
        return {"fraction": float("nan"), "sampled": 0, "in_image": 0, "unblocked": 0, "points": P}
    _, _, inside = project(P, cam, R, camera["fovy_deg"], camera["width"], camera["height"])
    clear = np.ones(n, bool)
    for i, p in enumerate(P):
        for o in occluders:
            if o["kind"] == "box":
                if _hits_box(cam, p, np.asarray(o["centre"], float), np.asarray(o["R"], float), np.asarray(o["half"], float) + inflate_m):
                    clear[i] = False
                    break
            elif o["kind"] == "sphere":
                if _hits_sphere(cam, p, np.asarray(o["centre"], float), float(o["r"]) + inflate_m):
                    clear[i] = False
                    break
            else:
                raise ValueError(f"occluder kind {o['kind']!r} is not box or sphere")
    passing = inside & clear
    return {"fraction": float(passing.sum()) / n, "sampled": n, "in_image": int(inside.sum()), "unblocked": int(clear.sum()), "points": P}
