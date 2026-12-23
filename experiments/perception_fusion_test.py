"""PERCEPTION world-model fusion (design plan section 18.4; rows M479 to M483, M549). Pure numpy, no scene.

One group of checks per rule: (a) matching, (b) same viewpoint counts once and the floor, (c) tentative then confirmed,
(d) "moved" needs both conditions (kept and flagged uncertain until both hold), (e) held objects follow the gripper and release.

Run: python experiments/perception_fusion_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception.fusion import PerceptionFusion, Sighting  # noqa: E402
from src.task_config import PERCEPTION_CFG as CFG  # noqa: E402

FAILS = []
DOWN = np.array([0.0, 0.0, -1.0])
VP0 = np.array([0.0, 0.0, 1.0])
ALL_VISIBLE = lambda p: True  # noqa: E731
NEVER_VISIBLE = lambda p: False  # noqa: E731


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def S(label, x, y=0.0, z=0.0, sigma=0.01, floor=0.0):
    return Sighting(label=label, pos=np.array([x, y, z], dtype=float), sigma_m=sigma, floor_m=floor)


def beakers(fus):
    return [o for o in fus.objects.values() if o.label == "beaker"]


def main():
    print("(a) matching")
    fus = PerceptionFusion(CFG)
    fus.update([S("beaker", 0.5), S("beaker", 0.8)], 1.0, VP0, DOWN)
    check("two far sightings make two objects", len(fus.objects) == 2, str(sorted(fus.objects)))
    a_name = [n for n, o in fus.objects.items() if abs(o.estimate[0] - 0.5) < 1e-9][0]
    fus.update([S("beaker", 0.505)], 2.0, VP0, DOWN)
    check("a sighting 5 mm away is claimed by its object (no new object)", len(fus.objects) == 2 and fus.objects[a_name].last_seen == 2.0)
    fus.update([S("beaker", 0.9)], 3.0, VP0, DOWN)
    check("a sighting outside every zone is not claimed (a new object)", len(fus.objects) == 3)
    fus2 = PerceptionFusion(CFG)
    fus2.update([S("beaker", 0.5, sigma=0.03), S("beaker", 0.52, sigma=0.03)], 1.0, VP0, DOWN)
    fus2.update([S("beaker", 0.511, sigma=0.01)], 2.0, VP0, DOWN)
    seen = {n: o.last_seen for n, o in fus2.objects.items()}
    # zone sd: A 0.0316 (d 0.011, score 0.348); B 0.0316 (d 0.009, score 0.285): B is the best fit
    check("best fit: the sighting goes to the nearer object in zone units", seen["beaker_1"] == 2.0 and seen["beaker_0"] == 1.0, str(seen))
    fus3 = PerceptionFusion(CFG)
    fus3.update([S("beaker", 0.5)], 1.0, VP0, DOWN)
    fus3.update([S("cup", 0.5)], 2.0, VP0, DOWN)
    check("a sighting of another kind is not claimed by a beaker", len(fus3.objects) == 2 and fus3.objects["beaker_0"].last_seen == 1.0)

    print("(b) same viewpoint counts once; the steady floor")
    fus = PerceptionFusion(CFG)
    fus.update([S("beaker", 0.5, sigma=0.02, floor=0.005)], 1.0, VP0, DOWN)
    o = fus.objects["beaker_0"]
    s0, e0 = o.sigma_m, o.estimate.copy()
    check("first sighting: sigma 0.02 m (above the 0.005 floor)", abs(s0 - 0.02) < 1e-12, f"{s0:.5f}")
    fus.update([S("beaker", 0.51, sigma=0.02, floor=0.005)], 2.0, VP0, DOWN)
    check("same viewpoint: sigma not shrunk again", abs(o.sigma_m - s0) < 1e-12, f"{o.sigma_m:.5f}")
    check("same viewpoint: estimate not moved", np.allclose(o.estimate, e0))
    check("same viewpoint: evidence (viewpoints used) stays at 1, the sighting is still counted", len(o.viewpoints) == 1 and o.n_sightings == 2,
          f"viewpoints {len(o.viewpoints)}, sightings {o.n_sightings}")
    fus = PerceptionFusion(CFG)
    fus.update([S("beaker", 0.5, sigma=0.0001, floor=0.005)], 1.0, VP0, DOWN)
    o = fus.objects["beaker_0"]
    check("floor: sigma never below the steady part (0.005 m) from one viewpoint", abs(o.sigma_m - 0.005) < 1e-12, f"{o.sigma_m:.6f}")
    fus.update([S("beaker", 0.5, sigma=0.0001, floor=0.005)], 2.0, VP0, DOWN)
    check("floor: still 0.005 m after a sighting from the same viewpoint", abs(o.sigma_m - 0.005) < 1e-12)
    VP_MOVED = np.array([0.5, 0.0, 1.0])               # 0.5 m away: a new viewpoint
    fus.update([S("beaker", 0.5, sigma=0.0001, floor=0.005)], 3.0, VP_MOVED, DOWN)
    check("new viewpoint: the floor divides by sqrt(2) (0.0035 m)", abs(o.sigma_m - 0.005 / np.sqrt(2)) < 1e-9, f"{o.sigma_m:.6f}")
    fus = PerceptionFusion(CFG)
    fus.update([S("beaker", 0.5, sigma=0.02, floor=0.005)], 1.0, VP0, DOWN)
    fus.update([S("beaker", 0.52, sigma=0.02, floor=0.005)], 2.0, np.array([0.5, 0.0, 1.0]), DOWN)
    o = fus.objects["beaker_0"]
    check("new viewpoint: sigma shrinks (fused 0.0141 m)", abs(o.sigma_m - 0.02 / np.sqrt(2)) < 1e-9, f"{o.sigma_m:.5f}")
    check("new viewpoint: estimate is the precision-weighted mean (0.51 m)", abs(o.estimate[0] - 0.51) < 1e-9, f"{o.estimate[0]:.5f}")

    print("(c) tentative, then confirmed")
    fus = PerceptionFusion(CFG)
    fus.update([S("beaker", 0.5)], 1.0, VP0, DOWN)
    o = fus.objects["beaker_0"]
    check("an unclaimed sighting makes a tentative object", o.status == "tentative" and len(fus.objects) == 1)
    fus.update([S("beaker", 0.5)], 2.0, VP0, DOWN)
    check("second sighting (same viewpoint): tentative (2 of 3)", o.status == "tentative" and o.n_sightings == 2)
    fus.update([S("beaker", 0.5)], 3.0, VP0, DOWN)
    check("third sighting: confirmed (seen 3 times; the viewpoint rule limits only the uncertainty)", o.status == "confirmed" and o.n_sightings == 3)

    print("(d) moved: both conditions, both kept until then")
    def scene():
        f = PerceptionFusion(CFG)
        f.update([S("beaker", 0.5)], 1.0, VP0, DOWN, ALL_VISIBLE)       # the object at the old spot
        return f
    fus = scene()
    for k in range(1, 5):                              # frames 2 to 5: a sighting 0.4 m away, the old spot empty
        fus.update([S("beaker", 0.9)], 1.0 + k, VP0, DOWN, ALL_VISIBLE)
    old = fus.objects["beaker_0"]
    check("4 empty frames and a sighting elsewhere: both kept, flagged uncertain", len(beakers(fus)) == 2 and old.moved_flag == "uncertain",
          f"flag {old.moved_flag}, empty {old.empty_count}")
    check("both kept: the old object is still at its spot", abs(old.estimate[0] - 0.5) < 1e-9)
    fus.update([S("beaker", 0.9)], 6.0, VP0, DOWN, ALL_VISIBLE)     # the 5th empty frame: both hold
    check("both hold (5 empty frames, a sighting elsewhere): the object moves there, one object left",
          len(beakers(fus)) == 1 and abs(fus.objects["beaker_0"].estimate[0] - 0.9) < 1e-9 and fus.objects["beaker_0"].moved_flag == "moved")
    fus = PerceptionFusion(CFG)
    fus.update([S("beaker", 0.5), S("beaker", 0.9)], 1.0, VP0, DOWN, ALL_VISIBLE)   # two beakers seen together
    for k in range(1, 8):
        fus.update([S("beaker", 0.9)], 1.0 + k, VP0, DOWN, ALL_VISIBLE)   # then only the second; the first spot empty
    check("a second object seen alongside before is never merged: both kept, the first flagged uncertain",
          len(beakers(fus)) == 2 and fus.objects["beaker_0"].moved_flag == "uncertain" and abs(fus.objects["beaker_0"].estimate[0] - 0.5) < 1e-9,
          f"{len(beakers(fus))} objects, flag {fus.objects['beaker_0'].moved_flag}")
    fus = scene()
    for k in range(1, 8):
        fus.update([], 1.0 + k, VP0, DOWN, ALL_VISIBLE)              # empty spot, nothing elsewhere
    check("empty spot but no sighting elsewhere: not moved, flagged uncertain", len(beakers(fus)) == 1 and fus.objects["beaker_0"].moved_flag == "uncertain")
    fus = scene()
    for k in range(1, 8):
        fus.update([S("beaker", 0.9)], 1.0 + k, VP0, DOWN, NEVER_VISIBLE)   # a sighting elsewhere, the spot out of view
    check("spot out of view: never counted empty, not moved", len(beakers(fus)) == 2 and fus.objects["beaker_0"].moved_flag == "uncertain"
          and fus.objects["beaker_0"].empty_count == 0)
    fus = scene()
    for k in range(1, 8):
        fus.update([S("beaker", 0.5), S("beaker", 0.9)], 1.0 + k, VP0, DOWN, ALL_VISIBLE)   # the old spot still seen
    check("old spot still sighted: never moved (empty count resets on each match)", len(beakers(fus)) == 2 and fus.objects["beaker_0"].empty_count == 0
          and abs(fus.objects["beaker_0"].estimate[0] - 0.5) < 1e-9)

    print("(e) held objects and release")
    fus = PerceptionFusion(CFG)
    fus.update([S("beaker", 0.5)], 1.0, VP0, DOWN)
    fus.update([S("beaker", 0.5)], 2.0, np.array([0.5, 0.0, 1.0]), DOWN)
    fus.update([S("beaker", 0.5)], 3.0, np.array([1.0, 0.0, 1.0]), DOWN)
    o = fus.objects["beaker_0"]
    fus.set_held("beaker_0", (0.3, 0.2, 0.1))
    check("held: the estimate is the pad position", np.allclose(o.estimate, [0.3, 0.2, 0.1]))
    n_before, sig_before = o.n_sightings, o.sigma_m
    fus.update([S("beaker", 0.3, 0.2, 0.1)], 4.0, np.array([1.5, 0.0, 1.0]), DOWN)
    check("held: a detection at the pad claims nothing new and moves nothing", np.allclose(o.estimate, [0.3, 0.2, 0.1])
          and o.n_sightings == n_before and o.sigma_m == sig_before and len(fus.objects) == 1)
    fus.set_held("beaker_0", (0.4, 0.2, 0.1))
    check("held: follows the gripper on the next call", np.allclose(o.estimate, [0.4, 0.2, 0.1]))
    fus.release("beaker_0", (0.6, 0.0, 0.0))
    check("release: placed at the release position, no longer held", np.allclose(o.estimate, [0.6, 0.0, 0.0]) and not o.held)

    print("(f) one fusion state per kind (rows M921, M922): the other known kinds do not touch the beaker's state; a fixed kind has no 'moved' rule")
    one, beaker_only = PerceptionFusion(CFG), PerceptionFusion(CFG)
    kinds = {"hotplate": PerceptionFusion(CFG), "stool": PerceptionFusion(CFG)}
    for k in range(6):
        vp = np.array([0.4 * k, 0.0, 1.0])
        bs = [S("beaker", 0.5 + 0.001 * k, sigma=0.01, floor=0.004)]
        one.update(bs, float(k), vp, DOWN, ALL_VISIBLE)
        beaker_only.update(bs, float(k), vp, DOWN, ALL_VISIBLE)
        kinds["hotplate"].update([S("hotplate", 0.3, 0.2, sigma=0.02, floor=0.01)], float(k), vp, DOWN, None)
        kinds["stool"].update([S("stool", 1.0, -0.4, sigma=0.03, floor=0.01)], float(k), vp, DOWN, ALL_VISIBLE)
    b1, b2 = one.objects["beaker_0"], beaker_only.objects["beaker_0"]
    check("the beaker's state is identical whatever the other kinds do", np.array_equal(b1.estimate, b2.estimate) and b1.sigma_m == b2.sigma_m and b1.n_sightings == b2.n_sightings)
    h, st = kinds["hotplate"].objects["hotplate_0"], kinds["stool"].objects["stool_0"]
    check("names are '<label>_<k>' and each kind confirms after confirm_sightings sightings", h.status == "confirmed" and st.status == "confirmed" and h.n_sightings == 6)
    check("each new viewpoint shrinks the sigma (6 viewpoints: fused sigma below one sighting's)", h.sigma_m < 0.02 and st.sigma_m < 0.03, f"{h.sigma_m:.4f} {st.sigma_m:.4f}")
    fixed = PerceptionFusion(CFG)
    fixed.update([S("hotplate", 0.3, 0.2)], 0.0, VP0, DOWN, None)
    for k in range(1, 12):
        fixed.update([], float(k), VP0, DOWN, None)
    check("with no spot test (a fixed kind) an object missed 11 frames is never counted empty or moved", fixed.objects["hotplate_0"].empty_count == 0 and fixed.objects["hotplate_0"].moved_flag is None)

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
