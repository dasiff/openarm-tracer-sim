"""What hides the beaker and the hotplate at the transit run's occlusion stance (item 1c, step 3: explanation only, nothing is changed).

The transit run (experiments/transit_clearance_test.py, its episode with the carry post) reaches the occlusion check at one stance (transit_calls_20261214_000023.json).
This script takes that stance, places the robot with both arms at home (the zombie pose, as StanceChecks does), and reports:
  1. every stance requirement the check runs there (StanceChecks.requirements): the home clearance, the placed beaker, the view margin, the occlusion, and the
     limits they are compared with, so the failing one is named;
  2. for the beaker and the hotplate: the pixels visible without the robot (and without the unused object slots) that the robot hides, by the body that
     hides them in the scene render (the meter's own segmentation decode, OcclusionMeter._segmentation).
The post is in both renders (it is not a robot part), so it is never counted as hiding.

Usage (one simulator job, through the budget wrapper):
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/p1c/transit_hide_<stamp>.log python experiments/transit_hide_trace.py
"""

import copy
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import segfix_counts_study as S  # noqa: E402  (the occluder model of the full check, with the carry post, as the transit episode builds it)
from src.head import posed_data  # noqa: E402
from src.stance_checks import OcclusionMeter, StanceChecks  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_config import STANCE_REQUIREMENTS, TASK_CFG  # noqa: E402

STANCE = (1.1478533427043542, 0.9994655200000928, -2.4781872869647246, 0.20277231732376877)   # transit_calls_20261214_000023.json (the crash stance)
CAMERA = "eagle_cam"


def main():
    m, d = S.load_scene(copy.deepcopy(TASK_CFG), S.transit_post(), reduced=False)
    slots = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("fc_slot")]
    base_z = float(robot_geometry(m)["base_z"])
    chk = StanceChecks(m, d, base_z, occluders="all", extra_geoms=slots)
    req = chk.requirements(STANCE)
    print("## requirements at the transit occlusion stance\n")
    print(f"home clearance (arms) {1000 * req['home_clearance']['arms']:.1f} mm, limit {1000 * STANCE_REQUIREMENTS['home_min_clearance']:.1f} mm, closest {req['home_clearance']['arms_pair']}")
    print(f"placed beaker {req['placed_beaker_mm']} mm, limit {1000 * STANCE_REQUIREMENTS['placed_beaker_min_clearance']:.1f} mm")
    if req["view"] is not None:
        print(f"view margin {req['view']['margin']:.3f} (limit {STANCE_REQUIREMENTS['view_min_margin']}), smallest at {req['view']['limit']}")
    occ = req["occlusion"]
    if occ is not None:
        for name in ("beaker", "hotplate"):
            lim = STANCE_REQUIREMENTS["occlusion_max_hidden"][name]
            print(f"{name}: hidden {100 * occ[name + '_hidden_frac']:.1f} % (px {occ[name + '_px']} of {occ[name + '_px_free']} without the robot), limit {100 * lim:.1f} %")
        print(f"arm coverage of the image {100 * occ['arm_frac']:.2f} %, hand {100 * occ['hand_frac']:.2f} %")
    print(f"failed: {req['failed']}")

    # which body hides the target pixels: scene render (robot in) against the free render (robot out, slots out)
    meter = OcclusionMeter(m, occluders="all", extra_geoms=slots)
    chk.place(STANCE)
    mujoco.mj_forward(m, chk.d)
    r_s = meter._renderer("scene")
    r_s.update_scene(posed_data(m, chk.d), camera=CAMERA)
    ids_s, typ_s = meter._segmentation(r_s)
    r_f = meter._renderer("free")
    r_f.update_scene(posed_data(m, chk.d), camera=CAMERA)
    ids_f, typ_f = meter._segmentation(r_f)
    geom_body = np.asarray(m.geom_bodyid)
    is_s = typ_s == int(mujoco.mjtObj.mjOBJ_GEOM)
    is_f = typ_f == int(mujoco.mjtObj.mjOBJ_GEOM)
    bname = lambda g: m.body(int(geom_body[g])).name
    print("\n## target pixels hidden by the robot, by the body that covers them in the scene render\n")
    for name, body in (("beaker", "task_beaker"), ("hotplate", "task_hotplate")):
        b = m.body(body).id
        target = is_f & np.isin(ids_f, np.nonzero(geom_body == b)[0])
        seen = is_s & np.isin(ids_s, np.nonzero(geom_body == b)[0])
        hidden = target & ~seen
        covers = Counter()
        for y, x in zip(*np.nonzero(hidden)):
            g = int(ids_s[y, x]) if is_s[y, x] else -1
            covers[bname(g) if g >= 0 else "(no geom)"] += 1
        tot = int(hidden.sum())
        print(f"{name}: free {int(target.sum())} px, hidden {tot} px ({100 * tot / max(int(target.sum()), 1):.1f} %)")
        for bn, n in covers.most_common(12):
            print(f"  {n:6d} px  {100 * n / max(tot, 1):5.1f} %  {bn}")
        print()
    print(f"ngeom {m.ngeom}; slots {len(slots)}; stance {tuple(round(float(v), 4) for v in STANCE)}")


if __name__ == "__main__":
    main()
