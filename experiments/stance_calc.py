"""The pipeline's calculated checks as HARD rules for the stance optimizer (M532, PROPOSED 2026-12-09).

The checks are the full check's own groups (src/full_check.py FullCheck.check with only="clearance", "body", "view") and the creep-in path check
(src/stance_select.path_in_clear_at, the grid's path-in). Items: home clearance and placed-beaker clearance at the three heights (clearance), the body clearance
over the nine error stances (body), the eagle view margin with the gripper points (view), and the path-in.

Inputs: the layout's world model only (the layout's beaker and hotplate positions through the grid's environment, the same as stance_optimizer_exact.py) and the
candidate stance. No running simulation is read.

build(lj) -> env (one per layout, the environment is slow: about 5 s); calc_rules(env) -> calc(stance) -> (fails, detail), cached per stance.
"""

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NECK = Path(os.path.expanduser("~/runs/camera_study/neck"))
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(NECK))
import grid_neck as G  # noqa: E402  (the grid's environment: make_env, stance_of, sw.layout_cfg)
from src.stance_select import path_in_clear_at  # noqa: E402
from src.task_config import BENCH_STANCE_CFG  # noqa: E402

GROUPS = ("clearance", "body", "view")


def build(lj):
    """The layout's environment: the full check with the world model synced from the layout's own objects (as stance_optimizer_exact.py)."""
    env = G.make_env(G.sw.layout_cfg(tuple(lj["beaker_xy"]), tuple(lj["hotplate_xy"])))
    world_, q_sensed = env.fc._scene_world()
    env.fc.sync(world_, q_sensed)
    return env


def calc_rules(env):
    """calc(stance) -> (fails, detail). fails: one text per failing item (empty when the stance passes all calc checks); detail: the group results."""
    fc = env.fc
    cache = {}

    def calc(st):
        key = (round(float(st.x), 9), round(float(st.y), 9), round(float(st.heading), 9), round(float(st.pedestal), 9))
        if key in cache:
            return cache[key]
        tup = G.stance_of(env, st.x, st.y, st.heading, st.pedestal)
        fails, detail = [], {}
        for g in GROUPS:
            r = fc.check(tup, [], only=g, seed=1)
            detail[g] = bool(r["ok"])
            if not r["ok"]:
                fails.append(f"calc {g}: {r['reason']}")
        if env.path is not None:
            furn, foot, back = env.path
            ok = bool(path_in_clear_at(furn, foot, tup, back, BENCH_STANCE_CFG["path_in_margin_m"], BENCH_STANCE_CFG["path_in_heading_err_deg"]))
            detail["path_in"] = ok
            if not ok:
                fails.append("calc path_in: the creep-in path from the approach spot clips the furniture's base layer")
        cache[key] = (fails, detail)
        return cache[key]

    return calc
