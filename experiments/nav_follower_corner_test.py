"""
Test of the follower's stop-and-turn corners (src/nav_follower.py; navigation design N7: a route that cannot be smoothed is the A* polyline "with stop-and-turn-in-place corners").
Plain Python on a kinematic unicycle at the control tick (no simulator). A route with a corner of 45 or 90 degrees: the base must come to rest at the corner, turn in place
to the next leg, and go on with no cross-track error above the tolerance and no replan. Before this fix the base drove through the corner, left the route by more than
5 cm and replanned (the spawn route of nav_pipeline_follow_test, job 2d).

    python experiments/nav_follower_corner_test.py
"""

import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src.nav_follower import route_controller  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def polyline_route(points):
    """A route like nav_smooth._polyline_route: sample i carries the heading of segment i, the last sample repeats the last heading, curvature 0."""
    P = np.asarray(points, float)
    seg_h = [math.atan2(*(P[i + 1] - P[i])[::-1]) for i in range(len(P) - 1)]
    rows, s = [], 0.0
    for i in range(len(P) - 1):
        rows.append([P[i, 0], P[i, 1], seg_h[i], 0.0, s])
        s += float(np.hypot(*(P[i + 1] - P[i])))
    rows.append([P[-1, 0], P[-1, 1], seg_h[-1], 0.0, s])
    return {"ok": True, "reason": "", "samples": np.array(rows), "lead_in_m": 0.0, "lead_out_m": 0.0, "smoothed": False, "repairs": 0,
            "max_curvature": 0.0, "length": s, "turns": [], "astar": None}


def drive(points, start_yaw, cfg=NAV_CFG, dt=0.01, t_max=60.0):
    """Runs the follower on a kinematic base (the applied twist is the commanded one). Returns the status, the controller's record and the speeds near the corner."""
    P = np.asarray(points, float)
    final = {"S": {"final_turn": None, "reapproach": 0, "aim_missed": False, "twist": (0.0, 0.0), "fail": None}, "reset": lambda x, y, yaw: None,
             "step": lambda obs, t, dt: ([], "arrived")}
    ctl = route_controller(cfg, lambda x, y, yaw: polyline_route(P), final, None, max_ang=cfg["rotate_to_heading_angular_vel"])
    x, y, yaw = float(P[0, 0]), float(P[0, 1]), start_yaw
    ctl["reset"](x, y, yaw)
    tw, t, status = (0.0, 0.0), 0.0, "running"
    corners = [P[i] for i in range(1, len(P) - 1)]
    near_lin = []                                          # the speed while the base is within 2 cm of a corner
    while t < t_max and status == "running":
        cmds, status = ctl["step"]({"base_pose": (x, y, yaw), "applied": {"twist": tw}}, t, dt)
        if cmds:
            tw = cmds[0]["twist"]
        if status == "running":
            x += tw[0] * math.cos(yaw) * dt
            y += tw[0] * math.sin(yaw) * dt
            yaw += tw[1] * dt
            if any(math.hypot(x - c[0], y - c[1]) < 0.02 for c in corners):
                near_lin.append(abs(tw[0]))
        t += dt
    return status, ctl["S"], min(near_lin) if near_lin else None


def main():
    print("\n1. a corner of 45 degrees (the spawn route's first corners are 22 to 45 degrees)")
    status, S, slow = drive([[0.0, 0.0], [1.0, 0.0], [1.0 + 0.7071, -0.7071]], 0.0)
    check("the base arrives at the end of the route", status == "arrived", f"status {status}, fail {S['fail']}")
    check("no replan: the cross-track error stays under the tolerance at the corner", S["replans"] == 0 and S["cross_track_max"] < NAV_CFG["track_tol"],
          f"replans {S['replans']}, cross-track max {S['cross_track_max'] * 1000:.1f} mm")
    check("the base is at rest (speed under 0.02 m/s) within 2 cm of the corner before it turns", slow is not None and slow < 0.02, f"lowest speed near the corner {slow}")

    print("\n2. a corner of 90 degrees")
    status, S, slow = drive([[0.0, 0.0], [1.0, 0.0], [1.0, -1.0]], 0.0)
    check("the base arrives at the end of the route", status == "arrived", f"status {status}, fail {S['fail']}")
    check("no replan: the cross-track error stays under the tolerance at the corner", S["replans"] == 0 and S["cross_track_max"] < NAV_CFG["track_tol"],
          f"replans {S['replans']}, cross-track max {S['cross_track_max'] * 1000:.1f} mm")
    check("the base is at rest (speed under 0.02 m/s) within 2 cm of the corner before it turns", slow is not None and slow < 0.02, f"lowest speed near the corner {slow}")

    print("\n3. a straight route with no corner (unchanged: no stop)")
    status, S, slow = drive([[0.0, 0.0], [2.0, 0.0]], 0.0)
    check("it arrives with no replan and no stop (no corner in the route)", status == "arrived" and S["replans"] == 0 and slow is None, f"status {status}, replans {S['replans']}")

    print(f"\n{sum(results)}/{len(results)} checks passed")
    return all(results)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
