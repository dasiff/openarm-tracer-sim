"""Read-only diagnosis of the camera refusals and the upper-body refusals (navigation item 3g follow-up, Dec 14; rows NAV-70 to NAV-72).

Nothing in src/ or the config is changed. The script runs the study's own procedure (experiments/self_orientation_check.py: the same 30 starts,
the same seeds, the same procedure) for the starts given, with the camera, and wraps the checks to record, for each camera confirmation:

  * the aimed pan, the robot's state, the commanded turn rate (deg/s, signed), the tick and the time;
  * the believed pose (the reported pose the check uses) and the TRUE pose at the same tick (ORACLE: this script only), the errors;
  * the agreement share of the measured depth against four expected images: the believed pose (as the check does), the true pose, the true
    position with the believed heading, and the believed position with the true heading (which of the pose parts causes a mismatch);
  * the renderer's camera pose (the scratch copy the stand-in renders from, head.posed_data at the aimed pan) against the camera pose the
    expected depth uses at the true pose: a pan or pose mismatch shows here (position in mm, axes in degrees);
  * where the disagreeing samples are: a 3 by 3 grid over the image, the sign (measured farther or nearer than the map), how many lie on an
    expected depth edge, and how many expected hits the render left empty;
  * the age of the filter's last update and of the scan the check used (a stale pose shows here).

For each upper-body refusal (the circle, the creep strip, the retry corridor) it records the points that blocked: count, height and distance
range, and the scene geom each blocking pixel really hits (mujoco.mj_ray on the robot's posed scene at the same tick).

    python experiments/camera_refusal_diagnosis.py --out data/logs/camera_refusal_diag/<name> [--starts 1,10,25]

The procedure is the one in the code as it is when this runs (the study's defaults). Output: <out>/diagnosis.json (written to a temporary file,
then renamed) and a printed table. The JSON holds the oracle (true pose) fields: this is a diagnosis, not a result of the robot.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import self_orientation_check as SOC  # noqa: E402  (the study: starts, seeds, procedure, rig)
import lidar_test as lt  # noqa: E402
from experiments.depth_camera_standin import SimDepthCamera  # noqa: E402
from src import head, robot_specs  # noqa: E402
from src.depth_check import DepthChecker, agreement, camera_pose, expected_depth  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map, robot_body_ids  # noqa: E402
from src.odometry import wrap_angle  # noqa: E402

TICK_S = SOC.TICK_S
CTX = {"views": [], "rig": None, "records": [], "events": [], "last_update_t": None}


# ---- hooks (wrap the checks; the behaviour is unchanged: the original functions are called and their results returned)
_orig_measure = SimDepthCamera.measure


def _measure(self, pan_rad, tilt_rad):
    depth, mask = _orig_measure(self, pan_rad, tilt_rad)
    CTX["views"].append({"pan": float(pan_rad), "tilt": float(tilt_rad), "depth": np.array(depth, float), "mask": np.array(mask, bool),
                         "camera": self})
    return depth, mask


SimDepthCamera.measure = _measure


def _view(dc, depth):
    """The depth as the check uses it: no return at or beyond the range is NaN (DepthChecker._view)."""
    return np.where(np.asarray(depth, float) >= float(dc.s["max_depth_m"]), np.nan, depth)


def _ray_geoms(model, data, pos, R, dirs_flat, idx):
    """The scene object each sampled pixel really hits: mj_ray from the camera on the robot's posed scene, stepping past the robot's own geoms
    (the camera's housing and the arms, as the self mask does), so the first non-robot geom along the ray is named. Returns body names."""
    own = set(int(b) for b in robot_body_ids(model))
    names = []
    for i in idx:
        d = dirs_flat[i] @ R.T
        d = d / np.linalg.norm(d)
        origin = np.asarray(pos, float).copy()
        name = "none"
        for _ in range(12):
            gid = np.zeros(1, dtype=np.int32)
            dist = mujoco.mj_ray(model, data, origin, d, None, 1, -1, gid)
            if dist < 0 or int(gid[0]) < 0:
                break
            body = int(model.geom_bodyid[int(gid[0])])
            if body in own:
                origin = origin + d * (dist + 1e-3)
                continue
            gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(gid[0])) or "unnamed geom"
            bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or "unnamed body"
            name = f"{bname} / {gname}"
            break
        names.append(name)
    return names


def describe_check(kind, dc, rig, radius=None, x_lo=None, x_hi=None, half_width=None):
    """The points that block a check (circle or corridor), from the views the check took (CTX views, this check only)."""
    out = []
    for v in CTX["views"]:
        depth = _view(dc, v["depth"])
        keep = np.isfinite(depth) & ~v["mask"]
        pos, R = camera_pose(dc.model, (0.0, 0.0, 0.0), (v["pan"], v["tilt"]), dc.base_z)
        flat_idx = np.flatnonzero(keep)
        dirs_flat = dc.dirs.reshape(-1, 3)
        pts_cam = dirs_flat[flat_idx] * depth.reshape(-1)[flat_idx][:, None]
        pts = pts_cam @ R.T + pos
        heights = pts[:, 2] + dc.base_z
        band = heights >= float(dc.s["upper_band_low_m"])
        if kind == "circle":
            sel = band & (np.hypot(pts[:, 0], pts[:, 1]) <= radius)
        else:
            sel = band & (pts[:, 0] > x_lo) & (pts[:, 0] <= x_hi) & (np.abs(pts[:, 1]) <= half_width)
        n = int(np.count_nonzero(sel))
        if n == 0:
            out.append({"pan_deg": round(math.degrees(v["pan"]), 1), "points": 0})
            continue
        chosen = flat_idx[sel]
        sub = chosen[np.linspace(0, n - 1, min(n, 200)).astype(int)]
        pose_w = (rig.x, rig.y, rig.h)
        pw, Rw = camera_pose(dc.model, pose_w, (v["pan"], v["tilt"]), dc.base_z)
        data = head.posed_data(dc.model, v["camera"].data, readings=(v["pan"], v["tilt"]))
        names = _ray_geoms(dc.model, data, pw, Rw, dirs_flat, sub)
        vals, counts = np.unique(names, return_counts=True)
        order = np.argsort(-counts)[:6]
        p = pts[sel]
        rows, cols = np.divmod(chosen, dc.dirs.shape[1])
        out.append({"pan_deg": round(math.degrees(v["pan"]), 1), "points": n,
                    "height_m": [round(float(heights[sel].min()), 3), round(float(heights[sel].max()), 3)],
                    "forward_x_m": [round(float(p[:, 0].min()), 3), round(float(p[:, 0].max()), 3)],
                    "left_y_m": [round(float(p[:, 1].min()), 3), round(float(p[:, 1].max()), 3)],
                    "image_rows": [int(rows.min()), int(rows.max())], "image_cols": [int(cols.min()), int(cols.max())],
                    "hit_bodies_sampled": {str(vals[i]): int(counts[i]) for i in order}})
    return out


def edge_mask(e, jump):
    """Expected pixels next to an expected depth edge (a jump above jump_m, or a hit next to a miss)."""
    fin = np.isfinite(e)
    edge = np.zeros(e.shape, bool)
    for dy, dx in ((0, 1), (1, 0)):
        a, b = e[:e.shape[0] - dy, :e.shape[1] - dx], e[dy:, dx:]
        fa, fb = fin[:e.shape[0] - dy, :e.shape[1] - dx], fin[dy:, dx:]
        bad = (fa != fb) | (fa & fb & (np.abs(a - b) > float(jump)))
        edge[:e.shape[0] - dy, :e.shape[1] - dx] |= bad
        edge[dy:, dx:] |= bad
    return edge


def grid3(mask):
    """Counts of a boolean image in a 3 by 3 grid (rows top to bottom, cols left to right)."""
    r, c = mask.shape
    out = []
    for i in range(3):
        row = []
        for j in range(3):
            row.append(int(np.count_nonzero(mask[i * r // 3:(i + 1) * r // 3, j * c // 3:(j + 1) * c // 3])))
        out.append(row)
    return out


def diagnose_confirm(dc, believed, res, rig):
    """One camera confirmation: the attribution shares and the disagreement map at the aimed pan."""
    v = CTX["views"][-1]
    pan, tilt = v["pan"], v["tilt"]
    depth = _view(dc, v["depth"])
    mask = v["mask"]
    truth = (rig.x, rig.y, rig.h)
    tol, occl, jump = float(dc.s["confirm_tol_m"]), float(dc.s["confirm_occlusion_m"]), float(dc.s["aim_jump_m"])

    def expected_for(pose):
        pos, R = camera_pose(dc.model, pose, (pan, tilt), dc.base_z)
        return expected_depth(dc.names, pos, R, dc.dirs)

    exp_b = expected_for(believed)
    exp_t = expected_for(truth)
    shares = {"believed": agreement(exp_b, depth, mask, tol, occl),
              "truth": agreement(exp_t, depth, mask, tol, occl),
              "true_xy_believed_h": agreement(expected_for((truth[0], truth[1], believed[2])), depth, mask, tol, occl),
              "believed_xy_true_h": agreement(expected_for((believed[0], believed[1], truth[2])), depth, mask, tol, occl)}
    # the renderer's camera against the camera the expected depth uses at the true pose
    pos_t, R_t = camera_pose(dc.model, truth, (pan, tilt), dc.base_z)
    posed = head.posed_data(dc.model, v["camera"].data, readings=(pan, tilt))
    cid = dc.model.camera("eagle_cam").id
    pos_r = np.asarray(posed.cam_xpos[cid], float).copy()
    R_r = np.asarray(posed.cam_xmat[cid], float).reshape(3, 3).copy()
    axes_deg = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_t.T @ R_r) - 1.0) / 2.0))))
    # the disagreeing samples under the believed pose (the comparable ones, as agreement() counts them)
    e = exp_b
    hits = np.isfinite(e)
    comparable = hits & np.isfinite(depth) & ~mask & (depth >= e - occl)
    diff = depth - e
    disagree = comparable & (np.abs(diff) > tol)
    edge = edge_mask(e, jump)
    nd = int(np.count_nonzero(disagree))
    rec = {
        "t_s": round(rig.t * TICK_S, 3), "tick": rig.t, "state": rig.so.state, "aim_pan_deg": round(math.degrees(pan), 1),
        "passed": bool(res["passed"]), "share_reported": res["share"], "comparable": res["comparable"], "expected_hits": res["expected_hits"],
        "turn_rate_deg_s": round(math.degrees(rig.so.command()[1]), 2) if rig.so.command()[0] == "turn" else 0.0,
        "believed_xy_h": [round(believed[0], 4), round(believed[1], 4), round(math.degrees(believed[2]), 3)],
        "true_xy_h": [round(truth[0], 4), round(truth[1], 4), round(math.degrees(truth[2]), 3)],
        "err_cm": round(100 * math.hypot(believed[0] - truth[0], believed[1] - truth[1]), 3),
        "err_head_deg_signed": round(math.degrees(wrap_angle(believed[2] - truth[2])), 3),
        "shares": {k: {"share": None if s is None else round(s[0], 4), "n": s[1]} for k, s in shares.items()},
        "render_vs_true_pose": {"pos_mm": round(1000 * float(np.linalg.norm(pos_r - pos_t)), 3), "axes_deg": round(axes_deg, 4)},
        "disagree": {"n": nd, "farther_m": int(np.count_nonzero(disagree & (diff > 0))),
                     "nearer_m": int(np.count_nonzero(disagree & (diff < 0))),
                     "median_offset_m": None if nd == 0 else round(float(np.median(diff[disagree])), 4),
                     "on_expected_edge": int(np.count_nonzero(disagree & edge)),
                     "expected_hit_render_empty": int(np.count_nonzero(hits & ~np.isfinite(depth) & ~mask)),
                     "grid3_disagree": grid3(disagree), "grid3_comparable": grid3(comparable)},
        "last_update_age_s": None if CTX["last_update_t"] is None else round(rig.t * TICK_S - CTX["last_update_t"], 3),
        "scan_age_s": round(rig.so.loc.odometry_time - rig.so.loc.scan_time, 4) if rig.so.loc.scan_time is not None else None,
    }
    return rec


def run_start(sim, maps, base_z, index, level, pose, clear_radius):
    """The study's run for one start (the same seeds and loop as run_random), with the hooks on."""
    seeds = (7000 + index, 8000 + index, 9000 + index)
    rig = SOC.Rig(sim, maps, base_z, pose, seeds, level=level, so_specs=None, camera=True)
    CTX["rig"], CTX["records"], CTX["events"], CTX["last_update_t"] = rig, [], [], None
    dc = rig.so.depth
    orig_update = rig.so.loc.maybe_update

    def updated():
        record = orig_update()
        if record is not None:
            CTX["last_update_t"] = rig.t * TICK_S
        return record
    rig.so.loc.maybe_update = updated

    orig_confirm = DepthChecker.confirm
    orig_circle = DepthChecker.circle_blocked
    orig_forward = DepthChecker.forward_blocked

    def confirm(self, believed_pose):
        CTX["views"] = []
        res = orig_confirm(self, believed_pose)
        CTX["records"].append(diagnose_confirm(self, believed_pose, res, rig))
        return res

    def circle_blocked(self, radius_m, pans_deg=None, inner_m=0.0):
        CTX["views"] = []
        out = orig_circle(self, radius_m, pans_deg, inner_m=inner_m)
        if out[0]:
            CTX["events"].append({"t_s": round(rig.t * TICK_S, 3), "state": rig.so.state, "kind": "circle", "radius_m": round(radius_m, 3),
                                  "nearest_m": None if out[1] is None else round(out[1], 3),
                                  "views": describe_check("circle", self, rig, radius=radius_m)})
        return out

    def forward_blocked(self, x_lo, x_hi, half_width, footprint=None):
        CTX["views"] = []
        out = orig_forward(self, x_lo, x_hi, half_width, footprint=footprint)
        if out[0]:
            CTX["events"].append({"t_s": round(rig.t * TICK_S, 3), "state": rig.so.state, "kind": "corridor",
                                  "x_m": [round(x_lo, 3), round(x_hi, 3)], "half_width_m": round(half_width, 3),
                                  "views": describe_check("corridor", self, rig, x_lo=x_lo, x_hi=x_hi, half_width=half_width)})
        return out

    DepthChecker.confirm, DepthChecker.circle_blocked, DepthChecker.forward_blocked = confirm, circle_blocked, forward_blocked
    try:
        while rig.t < SOC.MAX_TICKS and rig.so.state not in ("confident", "stopped"):
            rig.step()
    finally:
        DepthChecker.confirm, DepthChecker.circle_blocked, DepthChecker.forward_blocked = orig_confirm, orig_circle, orig_forward
    return {"index": index, "level": level, "status": rig.so.status, "reason": rig.so.reason, "confident": rig.so.confident_time_s is not None,
            "camera_renders": dc.reads, "confirm_calls": CTX["records"], "upper_events": CTX["events"]}


def print_table(results):
    print(f"{'start':>5} {'t':>6} {'state':>6} {'pass':>4} {'share':>6} {'n':>5} {'err cm':>7} {'head':>6} {'turn':>6} {'aim':>5} "
          f"{'s_true':>6} {'s_trueXY':>8} {'s_trueH':>7} {'pos mm':>6} {'axes':>6} {'farther':>7} {'nearer':>6} {'onedge':>6}", flush=True)
    for r in results:
        for c in r["confirm_calls"]:
            s = c["shares"]
            g = lambda k: "-" if s[k]["share"] is None else f"{s[k]['share']:.3f}"  # noqa: E731
            print(f"{r['index']:>5} {c['t_s']:>6.2f} {c['state']:>6} {('yes' if c['passed'] else 'NO'):>4} {c['share_reported']!s:>6} "
                  f"{c['comparable']:>5} {c['err_cm']:>7.2f} {c['err_head_deg_signed']:>6.2f} {c['turn_rate_deg_s']:>6.1f} {c['aim_pan_deg']:>5.0f} "
                  f"{g('truth'):>6} {g('true_xy_believed_h'):>8} {g('believed_xy_true_h'):>7} {c['render_vs_true_pose']['pos_mm']:>6.2f} "
                  f"{c['render_vs_true_pose']['axes_deg']:>6.3f} {c['disagree']['farther_m']:>7} {c['disagree']['nearer_m']:>6} "
                  f"{c['disagree']['on_expected_edge']:>6}", flush=True)
        for ev in r["upper_events"]:
            print(f"  start {r['index']} upper-body {ev['kind']} at {ev['t_s']} s ({ev['state']}): "
                  + "; ".join(f"pan {v['pan_deg']}: {v['points']} pts" for v in ev["views"]), flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--starts", default="1,10,13,16,17,25,27,29,0,8",
                    help="start indices (the study's numbering): the refusals of the 28/30 run, and 0 and 8 as passing controls")
    ap.add_argument("--before-nav76", action="store_true",
                    help="run the procedure as the 28/30 build did: unseen_counts_as_blocked False (NAV-76 off; the same checks otherwise)")
    args = ap.parse_args()
    if args.before_nav76:
        robot_specs.DEPTH_CHECK_SPECS["unseen_counts_as_blocked"] = False
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    radius = SOC.clear_radius_report(sim.model)
    clear_radius = radius["clear_radius_m"]
    count = sum(n for _, n in SOC.LEVELS)
    accepted, refused = SOC.sample_starts_parking_rule(sim, base_z, maps, clear_radius, count, SOC.START_SEED)
    plan = []
    k = 0
    for level, n in SOC.LEVELS:
        for _ in range(n):
            plan.append((k, level, accepted[k]))
            k += 1
    wanted = [int(s) for s in args.starts.split(",") if s.strip()]
    results = []
    for k, level, s in plan:
        if k not in wanted:
            continue
        r = run_start(sim, maps, base_z, k, level, s["pose"], clear_radius)
        results.append(r)
        print(f"start {k} ({level}): {r['status']}; reason {r['reason']}; confirm calls {len(r['confirm_calls'])}; renders {r['camera_renders']}", flush=True)
    print_table(results)
    report = {"map_source": source, "clear_radius_m": clear_radius, "starts": args.starts, "config": {
        "depth_check": robot_specs.DEPTH_CHECK_SPECS, "before_nav76": bool(args.before_nav76)}, "results": results,
        "time_s": round(time.time() - t0, 1)}
    target = out / "diagnosis.json"
    tmp = target.with_suffix(".tmp.json")
    tmp.write_text(json.dumps(report, indent=1, default=float))
    tmp.replace(target)
    print(f"wrote {target} ({report['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
