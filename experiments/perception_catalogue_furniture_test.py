"""PERCEPTION catalogue: stools and carts (Step 3a, David, Dec 20; rows M980 to M982; PROVISIONAL). Pure: no simulation, no rendering.

The sizes in src/task_config.py PERCEPTION_KIND_CATALOG are read here from the scene file models/scenes/chemistry_lab.xml (the body's geoms),
not typed in again from memory. The locator's catalogue lookup (src/perception/locator.py known_height, known_radius, locate) is checked on a
synthetic camera. OBJECT_CATALOG (the safety filter's) and PERCEPTION_CFG known_kinds must be unchanged.

Checks:
  1. lab_stool, from the XML: the lowest geom bottom is the post at body z 0.00 and the highest is the seat top at 0.49, so the height is 0.49;
     the seat radius is 0.22; the catalogue has height 2 x half_height_m = 0.49, radius_m 0.22, shape cylinder;
  2. rolling_cart, from the XML: the footprint (wheels included) is 0.61 by 0.41 m half size, the lowest geom bottom is the leg bottoms at
     0.00 m (the wheels' bottoms are at 0.03 m) and the top at 0.88 m, so the height is 0.88; the catalogue half_m equals (0.61, 0.41, 0.44), shape box;
  3. the geoms of both bodies have no rotation (the extents above are exact);
  4. the scene file has no chair (no chair body, no chair model), so there is no chair entry;
  5. the locator reads the entries: known_height and known_radius give 0.49 / 0.22 for the stool and 0.88 for the cart, and the beaker and the
     hotplate are 0.10 / 0.035 and 0.068 (the hotplate's height is the top of its flat plate since Dec 25, row M1052; it was 0.06);
  6. locate() on a synthetic camera aimed at a stool's centre (raised plane, row M700) gives the stool's base on the floor, to 1e-9 m; the
     same for a cart;
  7. OBJECT_CATALOG (safety filter) has no stool or cart, and PERCEPTION_CFG known_kinds is still ("beaker", "hotplate") (the known-kinds list
     is David's decision, row M924; nothing here changes what the detector reports).

Run: python experiments/perception_catalogue_furniture_test.py   (exit 0 = pass).
"""

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception.locator import known_height, known_radius, locate  # noqa: E402
from src.safety_filter.config import OBJECT_CATALOG  # noqa: E402
from src.task_config import PERCEPTION_CFG, PERCEPTION_KIND_CATALOG  # noqa: E402

SCENE = ROOT / "models" / "scenes" / "chemistry_lab.xml"
FAILS = []


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def body_geoms(root, name):
    """(body position, list of geoms) of the named body in the scene file."""
    for body in root.iter("body"):
        if body.get("name") == name:
            pos = np.array([float(v) for v in body.get("pos", "0 0 0").split()])
            return pos, list(body.findall("geom"))
    raise KeyError(name)


def extents(geoms):
    """Relative to the body origin (the body's own position is not added): the z range of all geoms, and the half size in x and y (the widest geom extent about the axis).
    A cylinder is size "r h" (axis z), a box "a b c" (half sizes), a capsule fromto + size r."""
    zlo, zhi, xh, yh = np.inf, -np.inf, 0.0, 0.0
    for g in geoms:
        assert not any(g.get(k) for k in ("quat", "euler", "axisangle", "xyaxes", "zaxis")), f"rotated geom {g.get('name')}"
        kind = g.get("type", "sphere")
        size = [float(v) for v in g.get("size", "0").split()]
        if kind == "cylinder":
            gp = np.array([float(v) for v in g.get("pos", "0 0 0").split()])
            r, h = size[0], size[1]
            lo, hi, ex, ey = gp[2] - h, gp[2] + h, abs(gp[0]) + r, abs(gp[1]) + r
        elif kind == "box":
            gp = np.array([float(v) for v in g.get("pos", "0 0 0").split()])
            lo, hi, ex, ey = gp[2] - size[2], gp[2] + size[2], abs(gp[0]) + size[0], abs(gp[1]) + size[1]
        elif kind == "capsule":
            a = np.array([float(v) for v in g.get("fromto").split()]).reshape(2, 3)
            r = size[0]
            lo, hi = a[:, 2].min() - r, a[:, 2].max() + r
            ex = np.abs(a[:, 0]).max() + r
            ey = np.abs(a[:, 1]).max() + r
        else:
            raise ValueError(f"unhandled geom type {kind}")
        zlo, zhi, xh, yh = min(zlo, lo), max(zhi, hi), max(xh, ex), max(yh, ey)
    return zlo, zhi, xh, yh


def look_at_pose(cam, target):
    """A MuJoCo-style camera pose (columns x right, y up, z back) aimed from cam at target."""
    z = -(np.asarray(target, float) - np.asarray(cam, float))
    z = z / np.linalg.norm(z)
    x = np.cross([0.0, 0.0, 1.0], z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack([x, y, z], axis=1)


def project(p, cam, R, fovy, w, h):
    """Pixel (u, v) of a world point seen from a MuJoCo-style camera."""
    rel = R.T @ (np.asarray(p, float) - np.asarray(cam, float))
    f = 0.5 * h / np.tan(np.radians(fovy) / 2.0)
    return w / 2.0 + f * rel[0] / -rel[2], h / 2.0 - f * rel[1] / -rel[2]


def main():
    print("catalogue: stool and cart from the scene file")
    # The scene has a comment with "--" inside (line 15, "Floorremoved--already"): MuJoCo accepts it, strict XML does not, so the comments are dropped first.
    text = re.sub(r"<!--.*?-->", "", SCENE.read_text(), flags=re.S)
    root = ET.fromstring(text)

    _, geoms = body_geoms(root, "lab_stool")
    zlo, zhi, _, _ = extents(geoms)
    seat = [g for g in geoms if g.get("name") == "stool_seat"][0]
    seat_r = float(seat.get("size").split()[0])
    st = PERCEPTION_KIND_CATALOG["lab_stool"]
    check("stool: the XML height (lowest bottom to highest top) is 0.49 m", abs((zhi - zlo) - 0.49) < 1e-9, f"(zlo {zlo:.3f}, zhi {zhi:.3f})")
    check("stool: the XML seat radius is 0.22 m", abs(seat_r - 0.22) < 1e-9, f"({seat_r})")
    check("stool: catalogue shape cylinder, radius 0.22, height 0.49 (2 x half_height_m)", st["shape"] == "cylinder" and abs(st["radius_m"] - seat_r) < 1e-9
          and abs(2.0 * st["half_height_m"] - (zhi - zlo)) < 1e-9, f"(half height {st['half_height_m']})")

    _, geoms = body_geoms(root, "rolling_cart")
    zlo, zhi, xh, yh = extents(geoms)
    ct = PERCEPTION_KIND_CATALOG["rolling_cart"]
    check("cart: the XML footprint half sizes (wheels included) are 0.61 and 0.41 m", abs(xh - 0.61) < 1e-9 and abs(yh - 0.41) < 1e-9, f"({xh:.3f}, {yh:.3f})")
    check("cart: the XML height (leg bottom 0.00 to top 0.88) is 0.88 m", abs((zhi - zlo) - 0.88) < 1e-9, f"(zlo {zlo:.3f}, zhi {zhi:.3f})")
    check("cart: catalogue shape box, half_m (0.61, 0.41, 0.44), height 0.88", ct["shape"] == "box" and tuple(ct["half_m"]) == (0.61, 0.41, 0.44)
          and abs(2.0 * ct["half_m"][2] - (zhi - zlo)) < 1e-9, "")

    print("scene file has no chair")
    names = {b.get("name", "").lower() for b in root.iter("body")} | {g.get("name", "").lower() for g in root.iter("geom")}
    check("no chair body or geom in the scene file", not any("chair" in n for n in names), "")

    print("locator reads the entries")
    check("known_height: stool 0.49, cart 0.88", abs(known_height("lab_stool") - 0.49) < 1e-12 and abs(known_height("rolling_cart") - 0.88) < 1e-12, "")
    check("known_radius: stool 0.22, cart 0 (a box has no radius)", abs(known_radius("lab_stool") - 0.22) < 1e-12 and known_radius("rolling_cart") == 0.0, "")
    check("beaker unchanged (0.10 / 0.035) and hotplate 0.068 (top of its flat plate, row M1052)", abs(known_height("beaker") - 0.10) < 1e-12 and abs(known_radius("beaker") - 0.035) < 1e-12
          and abs(known_height("hotplate") - 0.068) < 1e-12, "")

    print("locate() on a synthetic camera (row M700 raised plane)")
    w, h, fovy = 640, 480, 60.0
    for label, base, hgt, rad, box_half in (("lab_stool", (1.0, 0.3), 0.49, 0.22, None), ("rolling_cart", (-0.5, 1.2), 0.88, 0.0, (0.61, 0.41, 0.44))):
        base = np.array([base[0], base[1], 0.0])
        cam = np.array([base[0] - 1.6, base[1] - 0.9, 1.3])
        R = look_at_pose(cam, base + np.array([0.0, 0.0, 0.5 * hgt]))
        u, v = project(base + np.array([0.0, 0.0, 0.5 * hgt]), cam, R, fovy, w, h)
        hit = locate((u, v), 2.0, cam, R, fovy, w, h, 0.0, object_height_m=hgt, object_radius_m=rad)
        err = float(np.linalg.norm(hit[0][:2] - base[:2])) if hit is not None else np.inf
        check(f"{label}: the centre pixel located on the floor at the true base (error {err:.2e} m)", hit is not None and err < 1e-9
              and abs(hit[0][2]) < 1e-12, "")

    print("safety filter and known kinds unchanged")
    check("OBJECT_CATALOG has no stool and no cart (the safety filter is not changed)", "lab_stool" not in OBJECT_CATALOG and "rolling_cart" not in OBJECT_CATALOG, "")
    check("PERCEPTION_CFG known_kinds is still ('beaker', 'hotplate')", tuple(PERCEPTION_CFG["known_kinds"]) == ("beaker", "hotplate"), "")

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
