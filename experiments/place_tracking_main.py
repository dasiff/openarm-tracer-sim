"""Place tracking on one main episode (job 12, read-only, 2026-12-11).

Question (docs/reports/20261209_1633_place_diagnosis.md): the old diagnosis found the pad centre 77.8 mm from the planned PLACE OVER point, 14.7 mm at DOWN and
62.7 mm at BACK, and left the cause open. This script measures the same thing on a fresh main episode and says what the log already shows.

Part 1, log only (default; reads episode_log.csv, episode_summary.json and the pipeline log; no MuJoCo):
  - every move of the pick (UP) and the place (OVER, DOWN, LIFT, BACK, HOME): the planned time and joint arc (log line), the time the move ended (the next
    phase in the CSV), the dwell after its planned end, and how it ended as far as the log shows: a printed stop tolerance (transit 15 mm, pick 5 mm), the
    landing (DOWN), or a silent end (3 mm and settled, or the 20 mm blend radius). The joint speed in the last 0.2 s before the end tells settled from moving.
  - joint command speed against the solver's and the bridge's 0.5 rad/s limit (share of the ticks at the limit), and the joint gap command minus measured
    at each move's end (joint space, no FK).
  - the landing line: the hand z against the DOWN target z, as the routine itself logged it.
  - safety filter holds (episode_summary "holds"), filter/hold/pair/SHAPE/KONG lines, stall, timeout and joint-limit messages.

Part 2, --fk (loads the MuJoCo model: run it through the memory queue, not from an agent's shell):
  forward kinematics of the logged joints (measured and commanded) to the pad centre, in the shoulder frame and the world frame.
  The place targets are rebuilt the way src/mpvi_modules.py plan_place builds them: over = hotplate xy + the pad-to-beaker offset turned by the place's
  hand turn th, at the measured pad z of the plan tick; down = the same xy at plate top + offset z + setdown_gap; lift and back from place_back_waypoints.
  th is not logged: it is fitted from the pad xy at the landing (the residual is printed as a check). Then per move: the measured pad error against the
  target (start, end, minimum, first time inside 20 mm and 3 mm), the commanded pad error, and the measured-minus-commanded lag at the end.
  Also: the pad-to-beaker offset through the hold (slip, mm and mm/s, still windows only), and the joint limit margins.

Usage:
  python3 experiments/place_tracking_main.py --run <episode folder> --log <pipeline log> [--out <json>]
  bash experiments/run_capped.sh <log> python experiments/place_tracking_main.py --run <episode folder> --log <pipeline log> --fk [--out <json>]

Changes nothing. Writes the JSON only (default data/place_tracking/<run folder name>.json; the --out file is written through a temporary file).
"""

import argparse
import csv
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]          # replaced by --root in main()

MOVE_RE = re.compile(r"^\[manipulation\] (\S+) \((move|close|open|joints)\) at t=([\d.]+) s(?:, ([\d.]+) s planned(?: \(joint arc ([\d.]+) rad, endpoint ([\d.]+) rad\))?)?")
STOP_RE = re.compile(r"^\[manipulation\] (\S+) \((\w+)\): stopped ([\d.]+) mm short of its waypoint, within the ([\d.]+) mm stop tolerance: accepted")
LAND_RE = re.compile(r"place DOWN: LANDED at t=([\d.]+) s, first cue: (\w+).*?hand z ([\d.]+) m, target z ([\d.]+) m")
PLACE_SUPPORT_RE = re.compile(r"chain \['hotplate', '\w+'\], target height ([\d.]+)")
FILTER_RE = re.compile(r"hold|stop|pair|SHAPE|KONG", re.IGNORECASE)
EVENT_RE = re.compile(r"did not stop within|not reached after|STALL|no landing within|mink found no solution|FAILED|open-catch wait timed out|joint limit|\[weigh\]|lift-weigh|recover \(")


def _float(x):
    return float(x)


def load_rows(run):
    rows = list(csv.DictReader(open(run / "episode_log.csv")))
    return rows


def phase_segments(rows):
    """[(phase label, first row, first row of the next phase)] for every phase run of the CSV."""
    segs = []
    cur = None
    for i, r in enumerate(rows):
        if r["phase"] != cur:
            if segs:
                segs[-1][2] = i
            segs.append([r["phase"], i, len(rows)])
            cur = r["phase"]
    return segs


def step_name(phase):
    """'3/3 PLACE: OVER [running]' -> ('PLACE', 'OVER'); other phases -> None."""
    m = re.match(r"^\d/3 (PICK|PLACE): (\S+)", phase)
    return (m.group(1), m.group(2)) if m else None


def read_log(path):
    if path is None:
        return []
    return Path(path).read_text(errors="replace").splitlines()


def log_part(run, rows, log_lines, summary, out):
    t = np.array([_float(r["sim_time"]) for r in rows])
    dt = float(np.median(np.diff(t)))
    meas = np.array([[_float(r[f"left_joint{j}"]) for j in range(1, 8)] for r in rows])
    cmd = np.array([[_float(r[f"cmd_left_joint{j}"]) for j in range(1, 8)] for r in rows])
    vmeas = np.r_[0.0, np.max(np.abs(np.diff(meas, axis=0)), axis=1) / dt]
    vcmd = np.r_[0.0, np.max(np.abs(np.diff(cmd, axis=0)), axis=1) / dt]
    try:
        from src.task_config import PICK_PLACE_CFG, MINK_CFG, COMMAND_BRIDGE_CFG, BEAKER_CFG
        limit = float(MINK_CFG["max_joint_speed"])
        bridge_limit = float(COMMAND_BRIDGE_CFG["max_joint_velocity_rad_s"])
        cfg = {"stop_tol_transit_m": PICK_PLACE_CFG["stop_tol_transit_m"], "stop_tol_pick_m": PICK_PLACE_CFG["stop_tol_pick_m"],
               "blend_radius_m": PICK_PLACE_CFG["blend_radius_m"], "tol_m": PICK_PLACE_CFG["tol_m"], "settle_speed_rad_s": PICK_PLACE_CFG["settle_speed_rad_s"],
               "timeout_factor": PICK_PLACE_CFG["timeout_factor"], "timeout_extra_s": PICK_PLACE_CFG["timeout_extra_s"],
               "setdown_gap_m": PICK_PLACE_CFG["setdown_gap_m"], "retreat_m": PICK_PLACE_CFG["retreat_m"], "back_lift_m": PICK_PLACE_CFG["back_lift_m"],
               "grasp_height_frac": PICK_PLACE_CFG["grasp_height_frac"], "beaker_height_m": BEAKER_CFG["height"]}
    except Exception as e:                                    # the config is read for the numbers printed; the log-only part does not need it to run
        limit, bridge_limit, cfg = 0.5, 0.5, {"unavailable": str(e)}

    moves = []
    for line in log_lines:
        m = MOVE_RE.match(line)
        if m:
            moves.append({"name": m.group(1), "kind": m.group(2), "t": _float(m.group(3)),
                          "planned": _float(m.group(4)) if m.group(4) else None, "arc": _float(m.group(5)) if m.group(5) else None})
    stops = []
    for line in log_lines:
        m = STOP_RE.match(line)
        if m:
            stops.append({"name": m.group(1), "class": m.group(2), "mm": _float(m.group(3)), "tol_mm": _float(m.group(4))})
    lands = []
    for line in log_lines:
        m = LAND_RE.search(line)
        if m:
            lands.append({"t": _float(m.group(1)), "cue": m.group(2), "hand_z": _float(m.group(3)), "target_z": _float(m.group(4))})

    # the place geometry from the log alone: the place target height is plate top + set-down gap + grasp offset (src/support.py); the landing line's
    # target z is the DOWN target; the difference is the pad-to-beaker height the place plans with (the measured one, after any grip shift)
    place_th = [_float(PLACE_SUPPORT_RE.search(ln).group(1)) for ln in log_lines if PLACE_SUPPORT_RE.search(ln)]
    geometry = None
    if place_th and lands and "grasp_height_frac" in cfg:
        grasp_off = cfg["grasp_height_frac"] * cfg["beaker_height_m"]
        plate_top = place_th[-1] - cfg["setdown_gap_m"] - grasp_off
        geometry = {"place_target_height_m": place_th[-1], "grasp_offset_m": round(grasp_off, 4), "implied_plate_top_m": round(plate_top, 4), "landings": []}
        for L in lands:
            off_z = L["target_z"] - plate_top - cfg["setdown_gap_m"]
            geometry["landings"].append({"t": L["t"], "down_target_z_m": L["target_z"], "pad_minus_beaker_z_at_plan_m": round(off_z, 4),
                                         "grip_shift_mm": round(1000 * (off_z - grasp_off), 1), "hand_minus_target_mm": round(1000 * (L["hand_z"] - L["target_z"]), 1)})
        print("[log] place geometry (log only): plate top %.4f m (implied), grasp offset %.4f m; landing: pad-beaker z at plan %s, grip shift mm %s"
              % (plate_top, grasp_off, [g["pad_minus_beaker_z_at_plan_m"] for g in geometry["landings"]], [g["grip_shift_mm"] for g in geometry["landings"]]))
    segs = phase_segments(rows)
    out_segs = []
    for phase, i0, i1 in segs:
        sn = step_name(phase)
        if sn is None or i1 <= i0:
            continue
        prim, name = sn
        t0 = t[i0]
        t1 = t[i1] if i1 < len(rows) else t[-1]
        mv = [m for m in moves if m["name"] == name and abs(m["t"] - t0) < 0.3]
        mv = mv[0] if mv else None
        planned = mv["planned"] if mv else None
        stop = next((s for s in stops if s["name"] == name and t0 - 0.1 <= t1 + 0.2 and s["name"] == name), None)
        i_end = min(i1, len(rows) - 1)
        settled_before_end = bool(np.max(vmeas[max(i_end - 2, i0):i_end]) < 0.02) if i_end - 2 >= i0 else None
        if stop:
            how = f"stop tolerance printed: stopped {stop['mm']:.1f} mm short, tolerance {stop['tol_mm']:.0f} mm, accepted"
        elif name == "DOWN" and prim == "PLACE":
            land = next((L for L in lands if abs(L["t"] - t1) < 0.25), None)
            how = "landing (LANDED line): hand z above target z by %.1f mm" % (1000 * (land["hand_z"] - land["target_z"])) if land else "landing: no LANDED line"
        elif name in ("OPEN", "CLOSE"):
            how = "gripper step"
        elif settled_before_end:
            how = "silent end, joints settled in the last 0.2 s: 3 mm / 2 deg reach, or the 20 mm blend with a settled hand"
        else:
            how = "silent end while moving (joints above 0.02 rad/s in the last 0.2 s): only the 20 mm blend radius explains it"
        seg = {"phase": phase.split(" [")[0], "name": name, "primitive": prim, "t_start": round(t0, 3), "t_end": round(t1, 3),
               "duration_s": round(t1 - t0, 3), "planned_s": planned, "joint_arc_rad": mv["arc"] if mv else None,
               "dwell_after_planned_end_s": round(t1 - (t0 + planned), 3) if planned is not None else None,
               "how_ended": how, "settled_in_last_0_2_s": settled_before_end,
               "max_joint_speed_meas_rad_s": round(float(np.max(vmeas[i0:i_end + 1])), 3),
               "max_joint_speed_cmd_rad_s": round(float(np.max(vcmd[i0:i_end + 1])), 3),
               "share_ticks_cmd_at_limit": round(float(np.mean(vcmd[i0:i_end + 1] >= 0.9 * limit)), 3),
               "joint_gap_cmd_minus_meas_end_rad": round(float(np.max(np.abs(cmd[i_end] - meas[i_end]))), 4),
               "joint_gap_cmd_minus_meas_max_rad": round(float(np.max(np.abs(cmd[i0:i_end + 1] - meas[i0:i_end + 1]))), 4)}
        out_segs.append(seg)

    # the beaker with the hand still (no FK): the hold from the grip's close to the open, in the windows where every joint is slower than 0.01 rad/s for 0.5 s;
    # the beaker's motion in those windows is the creep (the hand is still, the base is not moving in the place); world frame, the logged beaker position
    close_ev = [v for v in summary.get("verdicts", []) if v.get("event") == "gripper_closed"]
    i_hc = int(np.argmin(np.abs(t - _float(close_ev[0]["time"])))) if close_ev else None
    open_rows = [i for i, r in enumerate(rows) if r["phase"].startswith("3/3 PLACE: OPEN")]
    hold_still = []
    if i_hc is not None and open_rows:
        B = np.array([[_float(r["beaker_x"]), _float(r["beaker_y"]), _float(r["beaker_z"])] for r in rows])
        still_j = vmeas < 0.01
        k, i_o = i_hc + 1, open_rows[0]
        while k < i_o:
            if still_j[k]:
                j = k
                while j + 1 < i_o and still_j[j + 1]:
                    j += 1
                if t[j] - t[k] >= 0.5:
                    d = B[j] - B[k]
                    T = t[j] - t[k]
                    hold_still.append({"t0": round(float(t[k]), 2), "t1": round(float(t[j]), 2), "dt_s": round(float(T), 2),
                                       "beaker_mm": [round(1000 * float(x), 2) for x in d], "speed_mm_s": round(1000 * float(np.linalg.norm(d)) / T, 2),
                                       "dz_rate_mm_s": round(1000 * float(d[2]) / T, 2)})
                k = j + 1
            else:
                k += 1
    if hold_still:
        print("[log] hold, hand still (all joints < 0.01 rad/s, >= 0.5 s): %d windows; beaker speed mm/s %s; dz rate mm/s %s"
              % (len(hold_still), [w["speed_mm_s"] for w in hold_still], [w["dz_rate_mm_s"] for w in hold_still]))
    holds = summary.get("holds")
    filter_lines = [ln for ln in log_lines if not ln.startswith("  f=") and FILTER_RE.search(ln)]
    event_lines = [ln for ln in log_lines if EVENT_RE.search(ln) and not ln.startswith("  f=")]
    out["log"] = {
        "dt_s": round(dt, 4), "joint_speed_limit_rad_s": limit, "bridge_joint_velocity_limit_rad_s": bridge_limit,
        "config_read": cfg, "place_geometry": geometry, "hold_still_windows_beaker": hold_still, "segments": out_segs, "stop_lines": stops, "landing_lines": lands,
        "episode_holds_list_length": len(holds) if holds is not None else None,
        "filter_hold_stop_pair_shape_kong_lines": [ln[:200] for ln in filter_lines],
        "stall_timeout_limit_weigh_lines": [ln[:200] for ln in event_lines],
        "did_not_stop_within_lines": [ln[:200] for ln in log_lines if "did not stop within" in ln],
    }
    print(f"[log] dt {dt:.3f} s; solver/bridge joint speed limit {limit} / {bridge_limit} rad/s")
    print(f"{'phase':16s}{'t0':>8s}{'t1':>8s}{'dur':>6s}{'plan':>6s}{'dwell':>7s}{'cmdmax':>8s}{'cmd@lim':>8s}{'gap_end':>9s}  how ended")
    for s in out_segs:
        print(f"{s['phase'][:16]:16s}{s['t_start']:8.2f}{s['t_end']:8.2f}{s['duration_s']:6.2f}{(s['planned_s'] or 0):6.2f}"
              f"{(s['dwell_after_planned_end_s'] if s['dwell_after_planned_end_s'] is not None else float('nan')):7.2f}"
              f"{s['max_joint_speed_cmd_rad_s']:8.3f}{s['share_ticks_cmd_at_limit']:8.2f}{s['joint_gap_cmd_minus_meas_end_rad']:9.4f}  {s['how_ended']}")
    print(f"[log] episode holds list: {holds}; filter/hold/pair/SHAPE/KONG lines: {len(filter_lines)}; did-not-stop lines: {len(out['log']['did_not_stop_within_lines'])}")
    return rows, t, meas, cmd, vmeas, segs, lands


def fk_part(rows, t, meas, cmd, log_lines, summary, out):
    """Forward kinematics and the rebuilt place targets (MuJoCo model needed)."""
    sys.path.insert(0, str(ROOT / "experiments"))
    import stance_score_study as ST                           # noqa: E402  (the arm model the stance study uses)
    from src import stance_score as S                         # noqa: E402
    from src.task_beaker_hotplate import load_task            # noqa: E402  (loads the MuJoCo model)
    from src.arm_kinematics import arm_chain, batch_fk, shoulder_origin, LINKS   # noqa: E402
    from src.gripper_geometry import grasp_cfg                # noqa: E402
    from src.task_config import TASK_CFG, PICK_PLACE_CFG, BEAKER_CFG      # noqa: E402
    from src.task_beaker_hotplate import task_heights         # noqa: E402
    from src.mpvi_modules import place_back_waypoints         # noqa: E402
    from src.approach_angle import place_approach_xy          # noqa: E402

    sim = load_task(cameras=False)
    m = sim.model
    chain = arm_chain(m, "left")
    sh = shoulder_origin(chain)
    pad = np.array(grasp_cfg(m, "left")["pad_center_in_tcp"], float)
    arm = ST.load_arm()
    pm_t, _ = batch_fk(chain, meas, pad)
    pc_t, _ = batch_fk(chain, cmd, pad)
    pm_sf, pc_sf = pm_t - sh, pc_t - sh
    B = np.array([[_float(r["beaker_x"]), _float(r["beaker_y"]), _float(r["beaker_z"])] for r in rows])
    base = [(_float(r["base_x"]), _float(r["base_y"]), math.radians(_float(r["base_yaw_deg"])), _float(r["pedestal_m"])) for r in rows]

    def to_world(pts_sf):
        W = np.zeros_like(pts_sf)
        for k, (bx, by, yaw, ped) in enumerate(base):
            st = S.Stance(bx, by, yaw, ped)
            sh_w = S.shoulder_world(st, arm)
            c, s = math.cos(st.heading), math.sin(st.heading)
            x, y, z = pts_sf[k]
            W[k] = [sh_w[0] + c * x - s * y, sh_w[1] + s * x + c * y, sh_w[2] + z]
        return W

    pm_w, pc_w = to_world(pm_sf), to_world(pc_sf)
    # joint limits from the model (the 7 hinge joints of the left arm, in LINKS order)
    lims = []
    for n in LINKS:
        b = m.body(f"openarm_left_{n}")
        if b.jntnum[0] > 0:
            lo, hi = m.jnt_range[int(b.jntadr[0])]
            lims.append((n, float(lo), float(hi)))
    margin_meas = np.array([np.minimum(meas[:, j] - lo, hi - meas[:, j]) for j, (_, lo, hi) in enumerate(lims)]).T
    margin_cmd = np.array([np.minimum(cmd[:, j] - lo, hi - cmd[:, j]) for j, (_, lo, hi) in enumerate(lims)]).T
    out["fk_joint_limits"] = {"joints": [n for n, _, _ in lims], "min_margin_meas_rad": [round(float(v), 4) for v in margin_meas.min(axis=0)],
                              "min_margin_cmd_rad": [round(float(v), 4) for v in margin_cmd.min(axis=0)],
                              "rows_cmd_outside_range": int(np.sum(margin_cmd.min(axis=1) < 0))}

    segs = phase_segments(rows)
    first = {}
    for phase, i0, i1 in segs:
        sn = step_name(phase)
        if sn and sn[0] == "PLACE" and sn[1] not in first:
            first[sn[1]] = (i0, i1)
    i_over = first["OVER"][0]
    i_land_t = None
    sim_land = [ln for ln in log_lines if LAND_RE.search(ln)]
    if sim_land:
        i_land_t = _float(LAND_RE.search(sim_land[0]).group(1))
    i_land = int(np.argmin(np.abs(np.array([_float(r["sim_time"]) for r in rows]) - i_land_t))) if i_land_t is not None else first["DOWN"][1]
    hp_z = float(task_heights(TASK_CFG, BEAKER_CFG)["plate_top"])        # the hotplate entry's z in the world model (plan_place's hp[2])
    log_hp = [_float(PLACE_SUPPORT_RE.search(ln).group(1)) for ln in log_lines if PLACE_SUPPORT_RE.search(ln)]
    hp_xy = np.array(TASK_CFG["hotplate_xy"], float)
    pad_plan = pm_w[i_over]
    off = pad_plan - B[i_over]
    ang_land = math.atan2(pm_w[i_land, 1] - hp_xy[1], pm_w[i_land, 0] - hp_xy[0])
    ang_off = math.atan2(off[1], off[0])
    th = (ang_land - ang_off + math.pi) % (2 * math.pi) - math.pi
    co, si = math.cos(th), math.sin(th)
    Rz = np.array([[co, -si, 0.0], [si, co, 0.0], [0.0, 0.0, 1.0]])
    o = Rz @ off
    resid_mm = 1000 * float(np.linalg.norm(hp_xy + o[:2] - pm_w[i_land, :2]))
    over_t = np.array([hp_xy[0] + o[0], hp_xy[1] + o[1], pad_plan[2]])
    down_t = np.array([hp_xy[0] + o[0], hp_xy[1] + o[1], hp_z + o[2] + PICK_PLACE_CFG["setdown_gap_m"]])
    yaw0 = base[i_over][2]
    a = place_approach_xy(np.array([math.cos(yaw0), math.sin(yaw0), 0.0]), th)
    lift_t, back_t = place_back_waypoints(down_t, a, PICK_PLACE_CFG)
    targets = {"OVER": over_t, "DOWN": down_t, "LIFT": np.asarray(lift_t, float), "BACK": np.asarray(back_t, float)}
    log_down_z = [_float(LAND_RE.search(ln).group(4)) for ln in log_lines if LAND_RE.search(ln)]
    out["fk_targets"] = {"down_z_minus_log_target_z_mm": [round(1000 * (float(down_t[2]) - z_log), 2) for z_log in log_down_z[:1]],
                         "theta_deg": round(math.degrees(th), 2), "check_landing_xy_residual_mm": round(resid_mm, 2), "plate_top_z_m": hp_z, "log_place_target_height_m": log_hp,
                         "pad_minus_beaker_at_plan_m": [round(float(v), 4) for v in off], "rebuilt_targets_world_m": {k: [round(float(v), 4) for v in v_] for k, v_ in targets.items()},
                         "plan_tick_t_s": round(float(_float(rows[i_over]["sim_time"])), 3), "landing_tick_t_s": round(float(_float(rows[i_land]["sim_time"])), 3)}
    # the old diagnosis's planned points (stance-check geometry, S.move_targets), with the same metric as docs/reports/20261209_1633_place_diagnosis.md:
    # the closest approach of the pad over the phase to each point
    scene = ST.scene_for(list(TASK_CFG["beaker_xy"]), list(TASK_CFG["hotplate_xy"]))
    d_dir = S._horizontal_dir((base[i_over][0], base[i_over][1]), scene.beaker.centre[:2])
    planned_old = dict(S.move_targets(scene, d_dir)["place"])
    old = {}
    for old_name, key in (("above", "OVER"), ("set_down", "DOWN"), ("release_retreat", "BACK")):
        i0, i1 = first[key]
        idx = np.arange(i0, min(i1, len(rows) - 1) + 1)
        tg = np.asarray(planned_old[old_name], float)
        e = np.linalg.norm(pm_w[idx] - tg, axis=1)
        k = int(np.argmin(e))
        old[old_name] = {"phase": key, "closest_approach_mm": round(1000 * float(e[k]), 1), "t": round(float(_float(rows[idx[k]]["sim_time"])), 2),
                         "planned_world_m": [round(float(v), 4) for v in tg], "dz_mm": round(1000 * float(pm_w[idx[k], 2] - tg[2]), 1),
                         "dxy_mm": round(1000 * float(np.linalg.norm(pm_w[idx[k], :2] - tg[:2])), 1),
                         "controller_target_world_m": [round(float(v), 4) for v in targets[key]],
                         "controller_target_minus_move_targets_mm": [round(1000 * float(v), 1) for v in (targets[key] - tg)]}
    out["fk_old_metric_move_targets"] = old
    print("[fk] old metric (closest approach to S.move_targets points):", {k: v["closest_approach_mm"] for k, v in old.items()},
          "; controller target minus move_targets (mm):", {k: v["controller_target_minus_move_targets_mm"] for k, v in old.items()})
    res = {}
    for name in ("OVER", "DOWN", "LIFT", "BACK"):
        i0, i1 = first.get(name, (None, None))
        if i0 is None:
            continue
        i1 = min(i1, len(rows) - 1)
        idx = np.arange(i0, i1 + 1)
        tg = targets[name]
        em = np.linalg.norm(pm_w[idx] - tg, axis=1)
        ec = np.linalg.norm(pc_w[idx] - tg, axis=1)
        tt = np.array([_float(rows[k]["sim_time"]) for k in idx])
        below20 = tt[em < 0.020]
        below3 = tt[em < 0.003]
        k_min = int(np.argmin(em))
        res[name] = {"t_start": round(float(tt[0]), 3), "t_end": round(float(tt[-1]), 3),
                     "meas_err_start_mm": round(1000 * float(em[0]), 1), "meas_err_end_mm": round(1000 * float(em[-1]), 1),
                     "meas_err_min_mm": round(1000 * float(em[k_min]), 1), "t_at_min": round(float(tt[k_min]), 2),
                     "first_t_inside_20mm": round(float(below20[0]), 2) if below20.size else None,
                     "first_t_inside_3mm": round(float(below3[0]), 2) if below3.size else None,
                     "end_dz_mm": round(1000 * float(pm_w[i1, 2] - tg[2]), 1), "end_dxy_mm": round(1000 * float(np.linalg.norm(pm_w[i1, :2] - tg[:2])), 1),
                     "cmd_err_end_mm": round(1000 * float(ec[-1]), 1), "cmd_err_min_mm": round(1000 * float(ec.min()), 1),
                     "lag_meas_minus_cmd_end_mm": round(1000 * float(np.linalg.norm(pm_w[i1] - pc_w[i1])), 1)}
    out["fk_move_errors"] = res
    print(f"[fk] theta {math.degrees(th):.1f} deg; landing xy residual {resid_mm:.1f} mm; plate top {hp_z}; rebuilt DOWN z minus the logged target z (mm): {out['fk_targets']['down_z_minus_log_target_z_mm']}")
    for k, v in res.items():
        print(f"[fk] {k:5s} meas err start {v['meas_err_start_mm']:6.1f} end {v['meas_err_end_mm']:6.1f} min {v['meas_err_min_mm']:6.1f} "
              f"(t {v['t_at_min']}) first<20mm {v['first_t_inside_20mm']} first<3mm {v['first_t_inside_3mm']} | end dz {v['end_dz_mm']:+.1f} dxy {v['end_dxy_mm']:.1f} "
              f"| cmd err end {v['cmd_err_end_mm']:.1f} | lag {v['lag_meas_minus_cmd_end_mm']:.1f}")

    # pad-to-beaker offset through the hold (slip); still windows = all joints slower than 0.01 rad/s for at least 0.5 s
    closed_t = next((_float(v["time"]) for v in summary.get("verdicts", []) if v.get("event") == "gripper_closed"), None)
    closed_det = next((v.get("details", {}) for v in summary.get("verdicts", []) if v.get("event") == "gripper_closed"), {})
    ts = np.array([_float(r["sim_time"]) for r in rows])
    i_c = int(np.argmin(np.abs(ts - closed_t)))
    i_o = first["OPEN"][0]
    pdv = pm_w - B
    dt = float(np.median(np.diff(ts)))
    vj = np.r_[0.0, np.max(np.abs(np.diff(meas, axis=0)), axis=1) / dt]
    still = vj < 0.01
    windows = []
    k = i_c + 1
    while k < i_o:
        if still[k]:
            j = k
            while j + 1 < i_o and still[j + 1]:
                j += 1
            if ts[j] - ts[k] >= 0.5:
                d = pdv[j] - pdv[k]
                T = ts[j] - ts[k]
                windows.append({"t0": round(float(ts[k]), 2), "t1": round(float(ts[j]), 2), "dt_s": round(float(T), 2),
                                "slip_mm": [round(1000 * float(x), 2) for x in d], "speed_mm_s": round(1000 * float(np.linalg.norm(d)) / T, 2),
                                "dz_rate_mm_s": round(1000 * float(d[2]) / T, 2)})
            k = j + 1
        else:
            k += 1
    slip = pdv[i_c:i_o] - pdv[i_c]
    out["fk_hold_slip"] = {"closed_t_s": closed_t, "open_t_s": round(float(ts[i_o]), 2),
                           "pad_minus_beaker_at_close_mm": round(1000 * float(np.linalg.norm(pdv[i_c])), 2),
                           "verdict_beaker_to_pad_at_close_mm": round(1000 * float(closed_det.get("beaker_to_pad_m", float("nan"))), 2),
                           "max_slip_mm_over_hold": round(1000 * float(np.max(np.linalg.norm(slip, axis=1))), 2),
                           "slip_mm_at_open": [round(1000 * float(x), 2) for x in slip[-1]], "still_windows": windows,
                           "max_still_window_speed_mm_s": max([w["speed_mm_s"] for w in windows], default=None)}
    print(f"[fk] hold: pad-beaker at close {out['fk_hold_slip']['pad_minus_beaker_at_close_mm']} mm (verdict "
          f"{out['fk_hold_slip']['verdict_beaker_to_pad_at_close_mm']} mm); max slip {out['fk_hold_slip']['max_slip_mm_over_hold']} mm; "
          f"still windows {len(windows)}, max still speed {out['fk_hold_slip']['max_still_window_speed_mm_s']} mm/s")
    print("[fk] joint limits (min margin rad, meas / cmd):", dict(zip(out["fk_joint_limits"]["joints"], zip(out["fk_joint_limits"]["min_margin_meas_rad"], out["fk_joint_limits"]["min_margin_cmd_rad"]))))


def main():
    global ROOT
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=None, help="the checkout whose src/, models/, data/ are used (default: this file's checkout). The --fk run must use the code that made the episode.")
    ap.add_argument("--run", required=True, help="episode folder (episode_log.csv, episode_summary.json)")
    ap.add_argument("--log", default=None, help="the pipeline's log file (the [manipulation] lines)")
    ap.add_argument("--out", default=None, help="JSON output (default data/place_tracking/<run folder name>.json)")
    ap.add_argument("--fk", action="store_true", help="also forward kinematics and the rebuilt targets (loads the MuJoCo model)")
    args = ap.parse_args()
    if args.root:
        ROOT = Path(args.root).resolve()
    sys.path.insert(0, str(ROOT))
    run = Path(args.run)
    rows = load_rows(run)
    summary = json.loads((run / "episode_summary.json").read_text())
    log_lines = read_log(args.log)
    out = {"run": str(run), "log_path": str(args.log), "outcome": summary.get("outcome"), "seed": summary.get("seed")}
    rows_, t, meas, cmd, vmeas, segs, lands = log_part(run, rows, log_lines, summary, out)
    if args.fk:
        fk_part(rows, t, meas, cmd, log_lines, summary, out)
    dest = Path(args.out) if args.out else ROOT / "data" / "place_tracking" / f"{run.name}.json"
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = Path(str(dest) + ".tmp")
    tmp.write_text(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
    os.replace(tmp, dest)
    print("wrote", dest)


if __name__ == "__main__":
    main()
