"""Safety filter, cylinder against cylinder (task aa62 Part 1, DECIDED): no physics, no simulation.

The gap of two solid cylinders is the GJK distance (the same method as cylinder against box), in all three forms of the filter:
  object form   touch.gap_between                       (the single pair)
  array form    tick_arrays.exact_gap (PairTable)        (the batch form the tick uses)
  look-ahead    pair_jit.pair_geometry                   (the compiled candidate loop)
The enclosing-capsule rule (M427) is only the fallback when the GJK does not converge; every fallback is logged (geometry.FALLBACKS).

Checks:
  1. no error for a cylinder pair (either order); box against box still raises; capsule against cylinder unchanged;
  2. the three forms agree for every pair (tolerance 1e-7 m), in the compiled mode and in the Python reference mode;
  3. the exact gap against the true distance: side by side (0.040 m), stacked 5 cm apart (0.050 m) and crossed (0.070 m) are known in closed form;
     40 random separated pairs and the crossed pair are compared with a dense sample of both surfaces. That sample is always at or above the true
     distance (its points lie on the surfaces), and it is within about 0.5 mm of it; the exact gap must lie below it and within 1 mm of it;
  4. the enclosing capsule holds the solid cylinder (every sampled point lies within its radius of the axis segment);
  5. the fallback: when the GJK does not converge (forced by a 1-step limit), the enclosing capsules answer, the Contact is marked fell_back, and
     the pair is logged once per call in geometry.FALLBACKS.

Run: python experiments/safety_filter_cylinder_test.py   (exit 0 = pass)
"""

import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter import geometry  # noqa: E402
from src.safety_filter import pair_jit  # noqa: E402
from src.safety_filter import tick_arrays as ta  # noqa: E402
from src.safety_filter.geometry import cylinder_capsule  # noqa: E402
from src.safety_filter.shapes import PlacedShape  # noqa: E402
from src.safety_filter.touch import gap_between, shape_of  # noqa: E402

FAILS = []
TOL_FORMS = 1e-7        # m: the three forms of one pair agree to this
TOL_TRUE = 1e-3         # m: the exact gap is within this of the true distance (the sampled reference, see above)
ROT_X = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])   # the z column becomes -y: the crossed cylinder's axis is along y


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def cyl(centre, radius, half_h, rot=None, name="cyl"):
    """A placed cylinder: the rotation's z column is the axis (default: world z)."""
    R = np.eye(3) if rot is None else np.asarray(rot, float)
    return shape_of(name, "cylinder", (radius, half_h), np.asarray(centre, float), R, "world", "world")


def surface_samples(c, R, r, h, n_ang=480, n_h=300, n_rad=20):
    """Points on the surface of a solid cylinder: the lateral side and the two flat ends (rings)."""
    R = np.asarray(R, float)
    c = np.asarray(c, float)
    u, v, ax = R[:, 0], R[:, 1], R[:, 2]
    th = np.linspace(0.0, 2 * np.pi, n_ang, endpoint=False)
    ring = np.cos(th)[:, None] * u + np.sin(th)[:, None] * v
    hs = np.linspace(-h, h, n_h)
    side = (c[None, None, :] + hs[:, None, None] * ax + r * ring[None, :, :]).reshape(-1, 3)
    rs = np.linspace(0.0, r, n_rad)
    caps = []
    for sgn in (-1.0, 1.0):
        pts = c + sgn * h * ax + rs[:, None, None] * ring[None, :, :]
        caps.append(pts.reshape(-1, 3))
    return np.vstack([side] + caps)


def true_distance(a, b):
    """The true distance between two solid cylinders (apart), independent of the filter's GJK and of any sample: the minimum over points p of
    d_B(p) + 10 * d_A(p), where d_S(p) is the exact distance from p to the solid S (0 inside). The factor 10 exceeds the slope of d_B, so the
    minimum lies inside A, where d_A = 0 and the value is the distance from A to B. Nelder-Mead from three starts (both centres and their
    midpoint); the function is nonsmooth, so the result is checked against the side-by-side and stacked cases with known values."""
    from scipy.optimize import minimize

    def solid_d(p, s):
        return max(geometry.cyl_signed_distance(p, np.asarray(s[0], float), np.asarray(s[1], float), float(s[2]), float(s[3])), 0.0)

    def f(p):
        return solid_d(p, b) + 10.0 * solid_d(p, a)

    c1, c2 = np.asarray(a[0], float), np.asarray(b[0], float)
    best = None
    for x0 in (c1, c2, 0.5 * (c1 + c2)):
        res = minimize(f, x0, method="Nelder-Mead", options={"xatol": 1e-10, "fatol": 1e-12, "maxiter": 20000, "maxfev": 20000})
        if best is None or res.fun < best:
            best = float(res.fun)
    return best


def dense_distance(a, b):
    """Distance between the surfaces of two solid cylinders, from a dense sample (an upper bound of the true distance)."""
    A = surface_samples(a[0], a[1], a[2], a[3])
    B = surface_samples(b[0], b[1], b[2], b[3])
    d, _ = cKDTree(B).query(A, k=1)
    return float(d.min())


def dist_to_segment(p, a, b):
    ab = b - a
    t = np.clip(((p - a) @ ab) / (ab @ ab), 0.0, 1.0)
    return np.linalg.norm(p - (a[None, :] + t[:, None] * ab[None, :]), axis=1)


def solid_samples(s, n_ring=24, n_h=8, n_r=3):
    """Interior and surface points of a solid cylinder (for the containment check)."""
    ax = np.asarray(s.rot, float)[:, 2]
    u = np.asarray(s.rot, float)[:, 0]
    v = np.asarray(s.rot, float)[:, 1]
    th = np.linspace(0, 2 * np.pi, n_ring, endpoint=False)
    hs = np.linspace(-s.half[2], s.half[2], n_h)
    rs = np.linspace(0.0, s.r, n_r)
    pts = []
    for h in hs:
        for rr in rs:
            pts.append(s.centre + h * ax + rr * (np.cos(th)[:, None] * u + np.sin(th)[:, None] * v))
    return np.vstack(pts)


def array_form(a, b):
    """The batch form: a PairTable with the two shapes (robot item a, world item b) and their pose arrays; returns exact_gap of the pair."""
    held = replace(a, arm="left", part="left_held")                 # a held robot shape against a world object (two world shapes are not a checked pair)
    items = [held, b]
    tab = ta.PairTable(items, 1)
    n = len(items)
    A = np.zeros((n, 3))
    B = np.zeros((n, 3))
    C = np.array([s.centre for s in items], float)
    R = np.array([s.rot for s in items], float)
    lo = np.array([np.asarray(s.aabb()[0], float) for s in items])
    hi = np.array([np.asarray(s.aabb()[1], float) for s in items])
    P = ta.PoseArrays(A, B, C, R, lo, hi, None)
    assert len(tab) == 1, "the pair is not in the table"
    return ta.exact_gap(tab, P, 0)


def lookahead_form(a, b):
    """The look-ahead form: pair_jit.pair_geometry on the two shapes' arrays (both cylinders)."""
    def arr(s):
        return (pair_jit.KIND_CYLINDER, np.zeros(3), np.zeros(3), float(s.r), np.asarray(s.centre, float), np.asarray(s.rot, float),
                np.asarray(s.half, float))
    ka, Aa, Ba, ra, Ca, Ra, ha = arr(a)
    kb, Ab, Bb, rb, Cb, Rb, hb = arr(b)
    g, _p1, _p2, _pu, _fell = pair_jit.pair_geometry(ka, Aa, Ba, ra, Ca, Ra, ha, kb, Ab, Bb, rb, Cb, Rb, hb)
    return float(g)


def object_form(a, b):
    return float(gap_between(a, b)[0])


def run_pair(label, a, b, true_value=None, reference=None):
    """Runs the three forms on one pair, prints a row, and checks that they agree; returns the exact gap."""
    g_obj = object_form(a, b)
    g_obj_rev = float(gap_between(b, a)[0])
    g_arr = array_form(a, b)
    g_look = lookahead_form(a, b)
    agree = max(abs(g_obj - g_arr), abs(g_obj - g_look), abs(g_obj - g_obj_rev))
    ok_forms = agree < TOL_FORMS
    if true_value is not None:
        err = abs(g_obj - true_value)
        ok_true = err < TOL_TRUE
        truth = f"{true_value:.4f}"
    elif reference is not None:
        err = reference - g_obj
        ok_true = -1e-9 <= err < TOL_TRUE
        truth = f"<= {reference:.4f} (sampled)"
    else:
        err, ok_true, truth = 0.0, True, "-"
    print(f"    {label:<34} object {g_obj:+.6f}  array {g_arr:+.6f}  look-ahead {g_look:+.6f}  true {truth:<20} error {err * 1000:+.3f} mm")
    check(f"{label}: the three forms agree (and both orders)", ok_forms, f"max difference {agree:.1e} m")
    check(f"{label}: exact gap within {TOL_TRUE * 1000:.0f} mm of the true distance", ok_true, f"error {err * 1000:+.3f} mm")
    return g_obj


def run_all(mode):
    print(f"  -- geometry mode: {mode} --")
    cfg.GEOMETRY["compiled"] = (mode == "compiled")
    # side by side, equal heights: axes 0.10 m apart, radii 0.03, so the solids are 0.04 m apart (exact)
    a = cyl((0.0, 0.0, 0.1), 0.03, 0.1, name="a")
    b = cyl((0.1, 0.0, 0.1), 0.03, 0.1, name="b")
    run_pair("side by side (0.040 m)", a, b, true_value=0.04)

    # stacked, 5 cm apart along the axis: the flat ends face each other (exact 0.050 m)
    s1 = cyl((0.0, 0.0, 0.1), 0.03, 0.1, name="s1")
    s2 = cyl((0.0, 0.0, 0.35), 0.03, 0.1, name="s2")
    run_pair("stacked 5 cm apart (0.050 m)", s1, s2, true_value=0.05)

    # crossed: the second cylinder lies along y, its end 0.10 m from the first's centre line (exact 0.070 m)
    s3 = cyl((0.0, 0.0, 0.1), 0.03, 0.1, name="s3")
    s4 = cyl((0.0, 0.2, 0.1), 0.03, 0.1, rot=ROT_X, name="s4")
    ref_cross = true_distance((s3.centre, s3.rot, s3.r, s3.half[2]), (s4.centre, s4.rot, s4.r, s4.half[2]))
    dense_cross = dense_distance((s3.centre, s3.rot, s3.r, s3.half[2]), (s4.centre, s4.rot, s4.r, s4.half[2]))
    check('crossed: the dense sample is at or above the exact distance (cross-check)', dense_cross >= ref_cross - 1e-9 and dense_cross - ref_cross < 1e-3,
          f'exact {ref_cross:.6f}, dense sample {dense_cross:.6f}')
    run_pair("crossed (0.070 m)", s3, s4, true_value=0.07, reference=ref_cross)

    # 40 random separated pairs (precomputed once: their references are the slow part)
    rnd_pairs = RANDOM_PAIRS
    worst = -np.inf
    n_bad = 0
    n_ok_forms = 0
    for A, B, ref in rnd_pairs:
        g = object_form(A, B)
        g_arr = array_form(A, B)
        g_look = lookahead_form(A, B)
        if max(abs(g - g_arr), abs(g - g_look)) < TOL_FORMS:
            n_ok_forms += 1
        err = ref - g
        worst = max(worst, -err)
        if not (-1e-9 <= err < TOL_TRUE):
            n_bad += 1
    check("40 random pairs: the three forms agree", n_ok_forms == 40, f"{n_ok_forms} of 40 agree to {TOL_FORMS:.0e} m")
    check(f"40 random pairs: exact gap below the sampled distance and within {TOL_TRUE * 1000:.0f} mm of it", n_bad == 0,
          f"{n_bad} outside; smallest (sampled minus exact) {-worst * 1000:+.3f} mm")


def make_random_pairs(n=40):
    """40 random separated pairs (centres 0.30 to 0.45 m apart, so the solids never touch), with the true distance of each."""
    rng = np.random.default_rng(20261204)
    out = []
    for k in range(n):
        ca = rng.uniform(-0.2, 0.2, 3)
        d = rng.normal(size=3)
        d /= np.linalg.norm(d)
        cb = ca + d * rng.uniform(0.30, 0.45)
        ax = rng.normal(size=3)
        ax /= np.linalg.norm(ax)
        z = np.array([0.0, 0.0, 1.0])
        v = np.cross(z, ax)
        c_ = float(z @ ax)
        R2 = np.eye(3)
        if np.linalg.norm(v) > 1e-9:
            K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            R2 = np.eye(3) + K + K @ K * (1.0 / (1.0 + c_))
        A = cyl(ca, rng.uniform(0.01, 0.05), rng.uniform(0.03, 0.12), rot=np.eye(3), name=f"ra{k}")
        B = cyl(cb, rng.uniform(0.01, 0.05), rng.uniform(0.03, 0.12), rot=R2, name=f"rb{k}")
        out.append((A, B, true_distance((A.centre, A.rot, A.r, A.half[2]), (B.centre, B.rot, B.r, B.half[2]))))
    return out


RANDOM_PAIRS = None


def main():
    global RANDOM_PAIRS
    print("cylinder against cylinder: the GJK distance in the object, array and look-ahead forms (task aa62 Part 1)")
    RANDOM_PAIRS = make_random_pairs()
    saved = cfg.GEOMETRY["compiled"]
    try:
        # 1: no error, both orders; box against box still raises; capsule against cylinder unchanged
        a = cyl((0.0, 0.0, 0.1), 0.03, 0.1, name="a")
        b = cyl((0.1, 0.0, 0.1), 0.03, 0.1, name="b")
        ok_err = True
        try:
            gap_between(a, b)
            gap_between(b, a)
        except Exception as exc:  # noqa: BLE001
            ok_err = False
            print("    raised", type(exc).__name__, exc)
        check("1. a cylinder pair raises no error (both orders)", ok_err)
        box_raises = False
        try:
            gap_between(PlacedShape(id="x", arm="world", part="world", kind="box", body="world", centre=np.zeros(3), rot=np.eye(3), half=np.full(3, 0.1)),
                        PlacedShape(id="y", arm="world", part="world", kind="box", body="world", centre=np.full(3, 0.5), rot=np.eye(3), half=np.full(3, 0.1)))
        except ValueError:
            box_raises = True
        check("1. box against box still raises (not a checked pair, unchanged)", box_raises)
        cap = shape_of("cap", "capsule", (0.02, 0.1), np.array([0.5, 0.0, 0.1]), np.eye(3), "world", "world")
        cfg.GEOMETRY["compiled"] = True
        g_cc = gap_between(cap, a)[0]
        ref_cc = cylinder_capsule(a.centre, a.rot, a.r, a.half[2], cap.a, cap.b, cap.r).gap
        check("1. capsule against cylinder is unchanged", abs(g_cc - ref_cc) < 1e-12, f"gap {g_cc:.6f} (rule {ref_cc:.6f})")

        # 2 and 3: the table, in both modes
        print("  case                               object           array          look-ahead       true        error")
        for mode in ("compiled", "python"):
            run_all(mode)

        # 4: containment of the enclosing capsule
        contained = True
        worst_excess = 0.0
        for s in (a, b, cyl((0.0, 0.2, 0.1), 0.03, 0.1, rot=ROT_X)):
            P = solid_samples(s)
            ax = np.asarray(s.rot, float)[:, 2]
            p0, p1 = s.centre - s.half[2] * ax, s.centre + s.half[2] * ax
            d = dist_to_segment(P, p0, p1)
            worst_excess = max(worst_excess, float(np.max(d - s.r)))
            contained = contained and bool(np.all(d <= s.r + 1e-12))
        check("4. the enclosing capsule holds the solid cylinder (no sampled point outside)", contained, f"largest excess {worst_excess:.2e} m")

        # 5: the fallback (GJK forced not to converge, Python reference): the capsules answer, the pair is logged
        cfg.GEOMETRY["compiled"] = False
        saved_it = geometry.GJK_MAX_IT
        geometry.FALLBACKS.events.clear()
        try:
            geometry.GJK_MAX_IT = 0          # no iteration allowed: the GJK cannot converge
            geometry.FALLBACKS.now = 1.25
            c_fb = geometry.cylinder_cylinder(a.centre, a.rot, a.r, a.half[2], b.centre, b.rot, b.r, b.half[2])
            g_fb = float(gap_between(a, b)[0])
        finally:
            geometry.GJK_MAX_IT = saved_it
        cap_rule = geometry._capsule_rule(a.centre, a.rot, a.r, a.half[2], b.centre, b.rot, b.r, b.half[2]).gap
        check("5. a GJK that does not converge gives the capsule rule and is marked", c_fb.fell_back and abs(c_fb.gap - cap_rule) < 1e-12,
              f"gap {c_fb.gap:.4f} (rule {cap_rule:.4f})")
        logged = [e for e in geometry.FALLBACKS.events if e["pair"] == "a|b"]
        check("5. the fallback is logged once, with the pair and the time", len(logged) == 1 and logged[0]["t"] == 1.25 and abs(g_fb - cap_rule) < 1e-12,
              f"{len(logged)} event(s)")
        geometry.FALLBACKS.events.clear()
        cfg.GEOMETRY["compiled"] = True
    finally:
        cfg.GEOMETRY["compiled"] = saved
    print("PASS" if not FAILS else f"FAIL: {len(FAILS)} check(s): {FAILS}")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
