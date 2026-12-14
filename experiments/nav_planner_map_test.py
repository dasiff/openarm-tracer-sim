"""
Pure test of the route planner's obstacle list (navigation proposal N2; decision NAV-14): src/nav_footprint.planner_obstacles. No simulator and no scene: the lab map is read from
data/safety_filter/lab_map.json, the furniture is made-up world model entries.

    python experiments/nav_planner_map_test.py

Checks: the lab map's fixtures come out one each, found "map", and each box's outline (its eight corners seen from above) and height range are exact; a cylinder fixture becomes a
16-sided polygon whose edges touch its circle from outside (the circle and the inscribed polygon lie inside, the largest excess is the design's 2 %); a rotated box's z range; the furniture
entries come out found "world_model" with their own outline; the world model's bench and a furniture entry named like a map fixture are not listed (no duplicate bench); only furniture
entries are read (an object entry is left out); a furniture entry with no outline raises; a tilted cylinder raises; NAV_CFG planner_cylinder_sides is 16.
"""

import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src.fixture_map import FixtureMap  # noqa: E402
from src.nav_footprint import planner_obstacles  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def inside_convex(poly, pts, tol=1e-9):
    """True per point if it lies inside (or within tol of) the counter-clockwise convex polygon poly (K, 2)."""
    out = np.ones(len(pts), bool)
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        e = b - a
        cross = e[0] * (pts[:, 1] - a[1]) - e[1] * (pts[:, 0] - a[0])
        out &= cross >= -tol * np.linalg.norm(e)
    return out


def signed_area(poly):
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


class SyntheticFixtures:
    """A stand-in for FixtureMap with made-up fixtures (same methods)."""

    def __init__(self, fixtures):
        self._f = fixtures

    def names(self):
        return list(self._f)

    def centre(self, name):
        return np.asarray(self._f[name]["centre"], float)

    def half(self, name):
        return np.asarray(self._f[name]["half"], float)

    def rot(self, name):
        return np.asarray(self._f[name].get("rot", np.eye(3)), float)

    def shape(self, name):
        return self._f[name].get("shape", "box")


def rot_x(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])


def rot_z(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def entry(eid, kind, outline, height_range, found="sim_ground_truth"):
    pos = np.array([0.0, 0.0, 0.0])
    return Entry(eid, eid, (), kind, pos, None, {}, found, 0.0, None if outline is None else np.asarray(outline, float), height_range)


def world_with(entries):
    w = WorldModel([])
    for e in entries:
        w.upsert(e)
    return w


# ---- the lab map ----------------------------------------------------------------------------------------------------------------------------------
fm = FixtureMap()
obs = planner_obstacles(fm, WorldModel([]), NAV_CFG)
ids = [o["id"] for o in obs]
check("the lab map's fixtures come out one each (no world model entries)", ids == fm.names() and len(ids) == len(set(ids)) == 23, f"{len(ids)} obstacles")
check("every fixture is found 'map'", all(o["found"] == "map" for o in obs))

bad = []
for name in fm.names():
    c, half, R = fm.centre(name), fm.half(name), fm.rot(name)
    signs = np.array([[sx, sy, sz] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)])
    corners = c + (signs * half) @ R.T
    o = next(x for x in obs if x["id"] == name)
    P = np.asarray(o["outline"], float)
    if not (signed_area(P) > 0):
        bad.append(f"{name}: outline not counter-clockwise")
    if not inside_convex(P, corners[:, :2]).all():
        bad.append(f"{name}: a corner lies outside the outline")
    if not all(np.min(np.abs(corners[:, :2] - v).sum(axis=1)) < 1e-9 for v in P):
        bad.append(f"{name}: an outline vertex is not a box corner")
    dz = float(np.abs(R[2]) @ half)
    if abs(o["height_range"][0] - (c[2] - dz)) > 1e-12 or abs(o["height_range"][1] - (c[2] + dz)) > 1e-12:
        bad.append(f"{name}: height range {o['height_range']}")
check("every box fixture's outline is its eight corners seen from above and its height range is exact (rotated boxes included)", not bad, "; ".join(bad[:4]))

bt = next(x for x in obs if x["id"] == "bench_top")
xs, ys = np.asarray(bt["outline"])[:, 0], np.asarray(bt["outline"])[:, 1]
c, h = fm.centre("bench_top"), fm.half("bench_top")
check("the bench top: outline x +-2.2, y +-0.8 about its centre, height range 0.84 to 0.96 m",
      np.allclose([xs.min(), xs.max()], [c[0] - h[0], c[0] + h[0]], atol=1e-12) and np.allclose([ys.min(), ys.max()], [c[1] - h[1], c[1] + h[1]], atol=1e-12)
      and np.allclose(bt["height_range"], [0.84, 0.96], atol=1e-12), f"x {xs.min():.2f}..{xs.max():.2f}, y {ys.min():.2f}..{ys.max():.2f}, z {bt['height_range']}")

# ---- cylinders (made-up fixture, the map has none today) ------------------------------------------------------------------------------------------
sides = NAV_CFG["planner_cylinder_sides"]
check("NAV_CFG planner_cylinder_sides is 16 (PROVISIONAL, NAV-14)", sides == 16, f"{sides}")
r, hh = 0.30, 0.50
cyl = SyntheticFixtures({"post": {"centre": (1.0, 2.0, 0.5), "half": (r, hh), "shape": "cylinder"}})
co = planner_obstacles(cyl, WorldModel([]), NAV_CFG)[0]
P = np.asarray(co["outline"], float)
ang = np.linspace(0, 2 * np.pi, 720, endpoint=False)
circle = np.array([1.0, 2.0]) + r * np.column_stack([np.cos(ang), np.sin(ang)])
inscribed = np.array([1.0, 2.0]) + r * np.column_stack([np.cos(2 * np.pi * np.arange(sides) / sides), np.sin(2 * np.pi * np.arange(sides) / sides)])
excess = float(np.max(np.hypot(P[:, 0] - 1.0, P[:, 1] - 2.0)) - r)
design = r * (1.0 / math.cos(math.pi / sides) - 1.0)
check("a cylinder fixture becomes a polygon with planner_cylinder_sides corners, counter-clockwise, found 'map'",
      len(P) == sides and signed_area(P) > 0 and co["found"] == "map" and co["id"] == "post", f"{len(P)} corners")
check("the polygon contains its circle (every point of the circle is inside) and the inscribed polygon of the same circle",
      inside_convex(P, circle).all() and inside_convex(P, inscribed).all())
check("the largest excess over the circle is the design's radius x (1/cos(pi/sides) - 1), 2.0 % of the radius, i.e. under 6 mm at 0.30 m",
      abs(excess - design) < 1e-12 and excess <= 0.0201 * r and excess < 0.006, f"excess {excess * 1000:.2f} mm (design {design * 1000:.2f} mm)")
check("the cylinder's height range is the centre height +- the half height", np.allclose(co["height_range"], [0.0, 1.0], atol=1e-12), f"{co['height_range']}")
tilted = SyntheticFixtures({"post": {"centre": (0.0, 0.0, 0.5), "half": (r, hh), "shape": "cylinder", "rot": rot_x(30)}})
try:
    planner_obstacles(tilted, WorldModel([]), NAV_CFG)
    check("a tilted cylinder raises ValueError", False, "no error")
except ValueError:
    check("a tilted cylinder raises ValueError", True)

# ---- a rotated box (made-up) --------------------------------------------------------------------------------------------------------------------
rb = SyntheticFixtures({"tilted_box": {"centre": (0.0, 0.0, 0.5), "half": (0.2, 0.1, 0.3), "rot": rot_x(45)}})
ro = planner_obstacles(rb, WorldModel([]), NAV_CFG)[0]
s45 = math.sin(math.pi / 4)
dz = 0.1 * s45 + 0.3 * s45                       # the z half extent: |R[2,1]| * 0.1 + |R[2,2]| * 0.3
RO = np.asarray(ro["outline"], float)
# seen from above, the box's y span is 0.707 * (0.1 + 0.3) = 0.283 m each way and its x span is 0.2 each way: a rectangle of area 0.4 * 0.566 m^2
check("a box rotated 45 deg about x: its z range is the rotated extent (0.5 +- 0.283 m), and seen from above it is a 0.4 x 0.566 m rectangle",
      np.allclose(ro["height_range"], [0.5 - dz, 0.5 + dz], atol=1e-12) and len(RO) == 4
      and np.allclose([RO[:, 0].min(), RO[:, 0].max()], [-0.2, 0.2], atol=1e-12) and np.allclose([RO[:, 1].min(), RO[:, 1].max()], [-0.4 * s45, 0.4 * s45], atol=1e-12)
      and abs(signed_area(RO) - 0.4 * 0.8 * s45) < 1e-12, f"z {ro['height_range']}")

# ---- the world model's furniture ------------------------------------------------------------------------------------------------------------------
stool_outline = [[1.0, 1.0], [1.4, 1.0], [1.4, 1.4], [1.0, 1.4]]
w = world_with([
    entry("bench", "fixture", [[-2.2, -0.8], [2.2, -0.8], [2.2, 0.8], [-2.2, 0.8]], (0.0, 0.96), "map"),          # the world model's bench: a fixture, not read
    entry("lab_stool", "furniture", stool_outline, (0.0, 0.6)),                                               # loose furniture: read
    entry("wall_n", "furniture", [[-9.0, 9.0], [9.0, 9.0], [9.0, 10.0], [-9.0, 10.0]], (0.0, 3.0)),          # a furniture entry named like a map fixture: dropped
    entry("test_tube", "object", [[3.0, 3.0], [3.1, 3.0], [3.1, 3.1], [3.0, 3.1]], (0.0, 0.1)),                 # an object, not furniture: not read
])
wo = planner_obstacles(fm, w, NAV_CFG)
by_id = {}
for o in wo:
    by_id.setdefault(o["id"], []).append(o)
check("the world model's bench is not listed; the map's bench top is listed once (no duplicate bench)",
      "bench" not in by_id and len(by_id.get("bench_top", [])) == 1)
check("loose furniture comes out found 'world_model' with the world model's own outline and height range",
      [o["found"] for o in by_id.get("lab_stool", [])] == ["world_model"] and np.allclose(by_id["lab_stool"][0]["outline"], stool_outline)
      and by_id["lab_stool"][0]["height_range"] == (0.0, 0.6))
check("a furniture entry named like a map fixture is dropped (the map's wall_n stays, found 'map')",
      len(by_id.get("wall_n", [])) == 1 and by_id["wall_n"][0]["found"] == "map" and by_id["wall_n"][0]["outline"].max() < 6.1)
check("object entries (test_tube) are not read; the output is the 23 fixtures plus the one furniture entry", "test_tube" not in by_id and len(wo) == 24, f"{len(wo)} obstacles")
try:
    planner_obstacles(fm, world_with([entry("crate", "furniture", None, None)]), NAV_CFG)
    check("a furniture entry with no outline raises ValueError", False, "no error")
except ValueError:
    check("a furniture entry with no outline raises ValueError (no silent drop)", True)

print(f"\n{sum(results)} of {len(results)} checks passed")
sys.exit(0 if all(results) else 1)
