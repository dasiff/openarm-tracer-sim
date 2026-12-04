"""Safety filter, cylinder against cylinder (task aa62 Part 4, decisions row M427): no physics, no simulation.

The gap of a cylinder pair is the distance between the two cylinders' enclosing capsules (radius = the cylinder's radius, segment = its axis). Checks:
  1. no error is raised for a cylinder pair (either order), where the filter used to raise "cylinder against cylinder is not a checked pair";
  2. the capsule gap is never more than the true gap of the two solid cylinders (known pairs with exact answers; random pairs against a dense sample
     of the solids' surfaces, which is always at or above the true gap);
  3. the enclosing capsule holds the cylinder (every sampled point of the solid lies within the capsule's radius of its axis segment);
  4. the other pairs are unchanged: capsule against cylinder still gives the same answer as before (box against box still raises).

Run: python experiments/safety_filter_cylinder_test.py   (exit 0 = pass)
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.safety_filter.geometry import cylinder_capsule  # noqa: E402
from src.safety_filter.shapes import PlacedShape  # noqa: E402
from src.safety_filter.touch import gap_between, shape_of  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def cyl(centre, radius, half_h, rot=None):
    """A placed cylinder: the rotation's z column is the axis (default: world z)."""
    R = np.eye(3) if rot is None else np.asarray(rot, float)
    return shape_of("cyl_" + str(len(centre)), "cylinder", (radius, half_h), np.asarray(centre, float), R, "world", "world")


def solid_samples(s, n_ring=24, n_h=8, n_r=3):
    """Points on the solid cylinder: the lateral side, the two caps, and interior rings (a dense sample of the solid)."""
    ax = np.asarray(s.rot, float)[:, 2]
    u = np.asarray(s.rot, float)[:, 0]
    v = np.asarray(s.rot, float)[:, 1]
    pts = []
    th = np.linspace(0, 2 * np.pi, n_ring, endpoint=False)
    hs = np.linspace(-s.half[2], s.half[2], n_h)
    rs = np.linspace(0.0, s.r, n_r)
    for h in hs:
        for rr in rs:
            pts.append(s.centre + h * ax + rr * (np.cos(th)[:, None] * u + np.sin(th)[:, None] * v))
    return np.vstack(pts)


def dist_to_segment(p, a, b):
    ab = b - a
    t = np.clip(((p - a) @ ab) / (ab @ ab), 0.0, 1.0)
    return np.linalg.norm(p - (a[None, :] + t[:, None] * ab[None, :]), axis=1)


def capsule_of(s):
    ax = np.asarray(s.rot, float)[:, 2]
    return s.centre - s.half[2] * ax, s.centre + s.half[2] * ax, float(s.r)


def gap_true_upper(a, b):
    """An upper bound of the solids' true gap: the smallest distance between sampled surface-ish points of the two solids."""
    A = solid_samples(a)
    B = solid_samples(b)
    d = np.min(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2))
    return float(d)


def main():
    print("cylinder against cylinder through the enclosing capsules (M427)")

    # 1 and 4: no error, both orders; box against box still raises; capsule against cylinder unchanged
    a = cyl((0.0, 0.0, 0.1), 0.03, 0.1)
    b = cyl((0.1, 0.0, 0.1), 0.03, 0.1)
    ok_err = True
    try:
        g_ab = gap_between(a, b)[0]
        g_ba = gap_between(b, a)[0]
    except Exception as exc:  # noqa: BLE001
        ok_err = False
        g_ab = g_ba = None
        print("    raised", type(exc).__name__, exc)
    check("a cylinder pair raises no error (both orders)", ok_err, f"gap {g_ab} / {g_ba}")
    check("the gap is the same in both orders", ok_err and abs(g_ab - g_ba) < 1e-12)

    box_raises = False
    try:
        gap_between(PlacedShape(id="x", arm="world", part="world", kind="box", body="world", centre=np.zeros(3), rot=np.eye(3), half=np.full(3, 0.1)),
                    PlacedShape(id="y", arm="world", part="world", kind="box", body="world", centre=np.full(3, 0.5), rot=np.eye(3), half=np.full(3, 0.1)))
    except ValueError:
        box_raises = True
    check("box against box still raises (not a checked pair, unchanged)", box_raises)

    cap = shape_of("cap", "capsule", (0.02, 0.1), np.array([0.5, 0.0, 0.1]), np.eye(3), "world", "world")
    g_cc = gap_between(cap, a)[0]
    ref_cc = cylinder_capsule(a.centre, a.rot, a.r, a.half[2], cap.a, cap.b, cap.r).gap
    check("capsule against cylinder is unchanged (the cylinder-capsule rule)", abs(g_cc - ref_cc) < 1e-12, f"gap {g_cc:.6f} (rule {ref_cc:.6f})")

    # 2 known pairs with exact answers
    # side by side, equal heights: the axes are 0.10 apart, the solids 0.10 - 2 x 0.03 = 0.04 apart; the capsules' segments overlap, so the same
    exact_side = 0.04
    check("side by side: capsule gap equals the exact gap (0.04 m)", abs(g_ab - exact_side) < 1e-9, f"gap {g_ab:.6f}")

    # stacked, 5 cm apart along the axis (the solids: exact 0.05 m); the capsules reach 2 r past the flat ends, so the value is smaller
    s1 = cyl((0.0, 0.0, 0.1), 0.03, 0.1)
    s2 = cyl((0.0, 0.0, 0.35), 0.03, 0.1)                   # bottom 0.25, top 0.1 + 0.2 = 0.3; s1 top 0.2: 0.05 apart
    g_st = gap_between(s1, s2)[0]
    check("stacked 5 cm apart: capsule gap <= the true 0.05 m (conservative by 2 r)", g_st <= 0.05 + 1e-12, f"gap {g_st:.4f} (true 0.0500, conservative by {0.05 - g_st:.4f})")

    # tilted: the second cylinder lies across the first (axes perpendicular, 0.15 m apart in z, the solids are touching-free)
    rot_x = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])    # z column becomes -y ... axis along y
    s3 = cyl((0.0, 0.0, 0.1), 0.03, 0.1)
    s4 = cyl((0.0, 0.2, 0.1), 0.03, 0.1, rot=rot_x)          # its axis is along y, centre 0.2 m along y from s3
    g_perp = gap_between(s3, s4)[0]
    check("crossed cylinders: capsule gap not above the sampled bound of the solids' gap", g_perp <= gap_true_upper(s3, s4) + 1e-9,
          f"capsule {g_perp:.4f}, sampled upper {gap_true_upper(s3, s4):.4f}")

    # 3 containment: every sampled solid point lies within the enclosing capsule
    contained = True
    worst = 0.0
    for s in (a, s1, s3, s4):
        P = solid_samples(s)
        p0, p1, r = capsule_of(s)
        d = dist_to_segment(P, p0, p1)
        worst = max(worst, float(np.max(d - r)))
        contained = contained and bool(np.all(d <= r + 1e-12))
    check("the enclosing capsule holds the solid cylinder (no sampled point outside)", contained, f"largest excess {worst:.2e} m")

    # random pairs: the capsule gap never above the sampled upper bound of the true gap
    rng = np.random.default_rng(20261204)
    worst_excess = -np.inf
    n_bad = 0
    n = 40
    for _ in range(n):
        ca = rng.uniform(-0.2, 0.2, 3)
        cb = ca + rng.uniform(-0.3, 0.3, 3)
        ang = rng.uniform(0, np.pi)
        ax = rng.normal(size=3)
        ax /= np.linalg.norm(ax)
        R2 = np.eye(3)
        # a rotation taking z to ax
        z = np.array([0.0, 0.0, 1.0])
        v = np.cross(z, ax)
        c_ = float(z @ ax)
        if np.linalg.norm(v) > 1e-9:
            K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            R2 = np.eye(3) + K + K @ K * (1.0 / (1.0 + c_))
        ra, ha = rng.uniform(0.01, 0.05), rng.uniform(0.03, 0.12)
        rb, hb = rng.uniform(0.01, 0.05), rng.uniform(0.03, 0.12)
        A = cyl(ca, ra, ha, rot=np.eye(3))
        B = cyl(cb, rb, hb, rot=R2)
        g = gap_between(A, B)[0]
        ub = gap_true_upper(A, B)
        excess = g - ub
        worst_excess = max(worst_excess, excess)
        if excess > 1e-9:
            n_bad += 1
    check(f"random cylinder pairs ({n}): capsule gap never above the sampled upper bound of the true gap", n_bad == 0,
          f"{n_bad} above; largest excess {worst_excess:.2e} m")

    print("PASS" if not FAILS else f"FAIL: {len(FAILS)} check(s): {FAILS}")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
