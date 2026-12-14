"""
Item 3f (Dec 14 run): how fast the base can drive and turn with the arms out before the lean limit.

    MUJOCO_GL=egl python experiments/lean_speed_limits.py --pose zombie            # one arm pose (one simulator run)
    MUJOCO_GL=egl python experiments/lean_speed_limits.py --summarize              # tables from the saved runs

Poses (three runs, one per arm case; the arms are put there by the staging's ARMS phase at the spawn, in open space):
  zombie      both arms at the home pose (home_q_left / home_q_right), grippers empty. The DRIVE pose of today.
  out_empty   both arms at the carry pose of the task (above_plate_q for the left arm, its mirror for the right), grippers empty.
  out_beaker  as out_empty, and the beaker (0.2 kg with its liquid) welded to the left hand's TCP body, centred on the TCP.
              The weld is a simplification: the beaker is held rigidly, the grip force is not modelled.
The mirror of a left-arm pose is (-q1, -q2, -q3, q4, -q5, -q6, -q7), the rule the home pose uses (task_config comment).

Each run: the staging runs as usual up to DRIVE (the pedestal at the drive height). There a scripted twist player replaces the go-to-pose
controller, plays the profiles one after the other (each from rest, 2 s of rest between; the direction alternates so the robot stays in the
room) and reads the tilt every tick. Per profile it keeps the peak lean of four segments (ramp up, cruise, ramp down = the stop, tail = 1.5 s
after the end) and the tilt-sensor reading (src/tilt_sensor.py, sd 0.1 deg, seeded). The staging's own lean check is raised to 5 degrees for
these runs only (as experiments/nav_lean_sweep.py does); the limit of 1.0 degree (STAGING_CFG drive_max_lean_deg) is applied here, per tick,
to the sensor reading (the check's decision, lean_trips) and to the true lean.

Profiles (acceleration: the follower's NAV_CFG values where the distance allows, 0.1 m/s^2 and 0.15 m/s^2 decel; the faster ones 0.4 m/s^2;
hard stop = decel 1.0 m/s^2; spin and arc accelerations are the follower's 0.2 rad/s^2 or faster where needed). All values after "PROVISIONAL"
are my own choices for this sweep (not decided by David):
  straight  speed 0.3, 0.5, 0.8, 1.0 m/s, each with a hard stop; 0.3, 0.5, 0.8, 1.0 also at a gentle decel of 0.15
  spin      yaw rate 0.4, 0.8, 1.2 rad/s (0.4 = the follower's rotate_to_heading_angular_vel), each with a hard stop; 0.4 and 0.8 also at 0.2 rad/s^2 decel
  arc       speed x yaw rate: lateral acceleration v*w = 0.12, 0.2, 0.32, 0.4, 0.6, 0.64, 0.8, 1.0 m/s^2

Writes data/lean_speed_limits/<pose>_<UTC>.json (temporary file, then renamed). Logs go to data/logs/ through run_capped.sh.
"""

import argparse
import contextlib
import datetime
import glob
import io
import json
import math
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import base_pose_source as _base_pose_source  # noqa: E402
from src import staging_source  # noqa: E402
from src import robot_specs  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.task_beaker_hotplate import load_task, make_task  # noqa: E402
from src.task_config import BEAKER_CFG, NAV_CFG, STAGING_CFG, TASK_CFG  # noqa: E402
from src.tilt_sensor import TiltSensor, lean_trips  # noqa: E402

_base_pose_source.set_setting("sim_truth_stand_in")   # the same pinned setting as nav_lean_sweep.py (the staging's own check reads sim truth)

LIMIT_DEG = float(STAGING_CFG["drive_max_lean_deg"])  # 1.0 deg, the lean limit (the staging check's value)
SAFE_DEG = 0.8                                        # PROVISIONAL: "with margin" = peak under 80 % of the limit (the value nav_lean_sweep.py used)
REST_S, TAIL_S, CRUISE_S = 2.0, 1.5, 1.0             # PROVISIONAL: rest between profiles, tail after a profile, cruise time of a straight or arc
SPIN_TURN_RAD = math.radians(60.0)                    # PROVISIONAL: a spin profile turns about 60 degrees (as nav_lean_sweep.py)
HARD_DECEL = 1.0                                      # PROVISIONAL: hard stop decel, m/s^2 (or rad/s^2 for spins), about 7 times the follower's 0.15
WELD_NAME = "lean_beaker_weld"
POSES = ("zombie", "out_empty", "out_beaker")

# Distance budget: each profile is run forward then back (sign +1 then -1), so the robot returns to its start. The staging's base clearance
# (50 mm to anything) stopped the first full run when a forward straight of about 2.6 m was started (the free space ahead of the spawn is about 1 m);
# every profile below travels at most about 1.0 m in one direction (cruise times set per profile). Spins turn in place.
STRAIGHT = [  # (name, speed m/s, accel m/s^2, decel m/s^2, cruise s)
    ("straight v0.3 a0.1 dec0.15 (follower)", 0.3, 0.1, 0.15, 0.5),
    ("straight v0.3 a0.1 hard stop", 0.3, 0.1, HARD_DECEL, 0.5),
    ("straight v0.5 a0.4 dec0.4", 0.5, 0.4, 0.4, 0.3),
    ("straight v0.5 a0.3 hard stop", 0.5, 0.3, HARD_DECEL, 0.3),
    ("straight v0.8 a0.8 hard stop", 0.8, 0.8, HARD_DECEL, 0.2),
    ("straight v1.0 a1.0 hard stop", 1.0, 1.0, HARD_DECEL, 0.0),
]
SPIN = [  # (name, yaw rate rad/s, angular accel rad/s^2, angular decel rad/s^2)
    ("spin w0.4 alpha0.2 (follower)", 0.4, 0.2, 0.2),
    ("spin w0.4 alpha0.2 hard stop", 0.4, 0.2, HARD_DECEL),
    ("spin w0.8 alpha0.4 hard stop", 0.8, 0.4, HARD_DECEL),
    ("spin w0.8 alpha0.2 dec0.2", 0.8, 0.2, 0.2),
    ("spin w1.2 alpha0.8 hard stop", 1.2, 0.8, HARD_DECEL),
]
ARCS = [  # (name, v m/s, w rad/s, accel of v, decel of v, cruise s)
    ("arc v0.3 w0.4 (a_lat 0.12)", 0.3, 0.4, 0.1, 0.15, 0.5),
    ("arc v0.5 w0.4 (a_lat 0.20)", 0.5, 0.4, 0.3, 0.4, 0.3),
    ("arc v0.5 w0.8 (a_lat 0.40)", 0.5, 0.8, 0.3, 0.4, 0.3),
    ("arc v0.8 w0.4 (a_lat 0.32)", 0.8, 0.4, 0.8, 0.8, 0.0),
    ("arc v0.8 w0.8 (a_lat 0.64)", 0.8, 0.8, 0.8, 0.8, 0.0),
    ("arc v1.0 w1.0 (a_lat 1.00)", 1.0, 1.0, 1.0, 1.0, 0.0),
]


def mirror(q):
    """The right arm's pose from the left arm's (the rule of the home pose, task_config)."""
    return tuple(-float(v) if i != 3 else float(v) for i, v in enumerate(q))


def arm_targets(pose):
    """(home_q_left, home_q_right) for the staging's ARMS phase, and whether a beaker is held."""
    if pose == "zombie":
        return tuple(TASK_CFG["home_q_left"]), tuple(TASK_CFG["home_q_right"]), False
    carry = tuple(TASK_CFG["above_plate_q"])
    return carry, mirror(carry), pose == "out_beaker"


def segment_peak(kind, peak, a, dec, cruise):
    """The scalar magnitude s(t) of a trapezoid profile and its phase end times (ramp up, cruise, ramp down)."""
    t_up = peak / a
    t_c = t_up + cruise
    T = t_c + peak / dec
    return t_up, t_c, T


def scalar_at(t, peak, a, dec, t_up, t_c, T):
    if t < t_up:
        return a * t
    if t < t_c:
        return peak
    if t < T:
        return max(0.0, peak - dec * (t - t_c))
    return 0.0


def build_profiles():
    """All profiles of the sweep, in order: each straight, spin and arc forward (sign +1) then back (sign -1). Each: a dict with the name,
    kind, the scripted parameters, the segment end times (t_up, t_c, T) and the sign of the run."""
    base = []
    for name, v, a, dec, cr in STRAIGHT:
        t_up, t_c, T = segment_peak("straight", v, a, dec, cr)
        base.append(dict(name=name, kind="straight", v=v, w=0.0, a=a, dec=dec, a_lat=0.0, peak=v, t_up=t_up, t_c=t_c, T=T))
    for name, w, al, de in SPIN:
        ramp = w * w / (2 * al) + w * w / (2 * de)
        cruise = max(0.0, (SPIN_TURN_RAD - ramp) / w)
        t_up, t_c, T = segment_peak("spin", w, al, de, cruise)
        base.append(dict(name=name, kind="spin", v=0.0, w=w, a=al, dec=de, a_lat=0.0, peak=w, t_up=t_up, t_c=t_c, T=T))
    for name, v, w, a, dec, cr in ARCS:
        t_up, t_c, T = segment_peak("arc", v, a, dec, cr)
        base.append(dict(name=name, kind="arc", v=v, w=w, a=a, dec=dec, a_lat=v * w, peak=v, t_up=t_up, t_c=t_c, T=T))
    out = []
    for p in base:
        out.append(dict(p, sign=1.0))
        out.append(dict(p, sign=-1.0))
    return out


def twist_of(p, s, sign):
    """The (linear, angular) command for the scalar s of profile p (sign: the run's direction, +1 forward or -1 back)."""
    if p["kind"] == "straight":
        return (sign * s, 0.0)
    if p["kind"] == "spin":
        return (0.0, sign * s)
    f = s / p["peak"]
    return (sign * p["v"] * f, sign * p["w"] * f)


def find_key(obj, key):
    """The first value stored under key in a nested dict or list (None if absent)."""
    if isinstance(obj, dict):
        if key in obj:
            return obj[key]
        for v in obj.values():
            r = find_key(v, key)
            if r is not None:
                return r
    elif isinstance(obj, list):
        for v in obj:
            r = find_key(v, key)
            if r is not None:
                return r
    return None


def hold_hook(spec):
    """Spec hook: a weld between the beaker and the left hand's TCP body, off until the beaker case switches it on."""
    eq = spec.add_equality()
    eq.name = WELD_NAME
    eq.type = mujoco.mjtEq.mjEQ_WELD
    eq.objtype = mujoco.mjtObj.mjOBJ_BODY
    eq.name1, eq.name2 = "task_beaker", "openarm_left_hand_tcp"
    eq.active = False


def hold_beaker(model, data):
    """Puts the beaker upright with its centre on the left TCP (between the open fingers) and welds it there. The weld's relative pose is taken now."""
    k = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, WELD_NAME)
    if k < 0:
        raise ValueError("the model has no beaker-hand weld (load_task(extra_hooks=[hold_hook]))")
    tcp = data.body("openarm_left_hand_tcp").xpos.copy()
    jadr = model.body("task_beaker").jntadr[0]
    qadr, dadr = model.jnt_qposadr[jadr], model.jnt_dofadr[jadr]
    data.qpos[qadr:qadr + 3] = [tcp[0], tcp[1], tcp[2] - BEAKER_CFG["height"] / 2.0]
    data.qpos[qadr + 3:qadr + 7] = [1.0, 0.0, 0.0, 0.0]
    data.qvel[dadr:dadr + 6] = 0.0
    mujoco.mj_forward(model, data)
    b1, b2 = model.body("task_beaker").id, model.body("openarm_left_hand_tcp").id
    q1inv, q_rel = np.zeros(4), np.zeros(4)
    mujoco.mju_negQuat(q1inv, data.xquat[b1])
    mujoco.mju_mulQuat(q_rel, q1inv, data.xquat[b2])
    model.eq_data[k, :] = 0.0
    model.eq_data[k, 3:6] = data.xmat[b1].reshape(3, 3).T @ (data.xpos[b2] - data.xpos[b1])
    model.eq_data[k, 6:10] = q_rel
    model.eq_data[k, 10] = 1.0
    data.eq_active[k] = 1
    mujoco.mj_forward(model, data)
    return float(model.body_mass[b1])


def arm_trace_hook(rec, home_l, home_r, model, every=75):
    """Diagnostic loop hook (cfg["tick_dump"], read only): every `every` ticks, the arms' joint errors against the ARMS targets and the contacts count."""
    ids = {"left": arm_ids(model, "left"), "right": arm_ids(model, "right")}
    targets = {"left": np.array(home_l), "right": np.array(home_r)}

    def hook(frame, info):
        if frame % every:
            return
        d = info["data"]
        row = {"tick": int(frame), "t": round(float(d.time), 2), "ncon": int(d.ncon)}
        for sd in ("left", "right"):
            q = np.array([d.qpos[a] for a in ids[sd]["qadr"]])
            row[sd + "_err_rad"] = [round(float(v), 3) for v in q - targets[sd]]
        rec["trace"].append(row)
    return hook


def contact_pairs(model, data, limit=12):
    """Body-name pairs in contact right now (arm bodies only, first few), for the diagnostics."""
    out = []
    for i in range(data.ncon):
        c = data.contact[i]
        b1 = model.body(model.geom_bodyid[c.geom1]).name
        b2 = model.body(model.geom_bodyid[c.geom2]).name
        if "openarm" in b1 or "openarm" in b2:
            pair = [b1, b2]
            if pair not in out:
                out.append(pair)
        if len(out) >= limit:
            break
    return out


def run_pose(pose, smoke=False, trace=False):
    """One simulator run for one arm pose. Returns the result dict."""
    home_l, home_r, beaker = arm_targets(pose)
    task_cfg = dict(TASK_CFG, home_q_left=home_l, home_q_right=home_r)
    sim = load_task(cameras=False, extra_hooks=[hold_hook])
    model, data = sim.model, sim.data
    base_body = model.body("base_link").id
    tilt_sensor = TiltSensor(model, seed=20261214)
    plist = build_profiles()
    if smoke:
        plist = [plist[0], plist[len(STRAIGHT)]]
    rec = {"pose": pose, "beaker_held": beaker, "home_q_left_rad": list(home_l), "home_q_right_rad": list(home_r),
           "results": [], "finished": False, "beaker_mass_kg": None, "ticks": 0, "sensor_sd_deg": tilt_sensor.sd_deg, "trace": []}

    def true_tilt():
        return math.degrees(math.acos(max(-1.0, min(1.0, float(data.xmat[base_body][8])))))

    def fake_pose_controller(cfg, goal, *a, **k):
        S = {"leg": "LEAN_SWEEP", "twist": (0.0, 0.0), "ok_since": None, "reapproach": 0, "line": None, "first_turn": None, "final_turn": None,
             "fail": None, "aim_missed": False}
        st = {"i": 0, "t0": None, "phase": "rest", "placed": False, "seg": None}

        def reset(x, y, yaw):
            st.update(i=0, t0=None, phase="rest")

        def start_profile(t):
            p = plist[st["i"]]
            st.update(phase="run", t0=t)
            st["seg"] = {"up": 0.0, "cruise": 0.0, "down": 0.0, "tail": 0.0}
            st["sensor"] = {"up": 0.0, "cruise": 0.0, "down": 0.0, "tail": 0.0}
            st["n_true_trip"] = 0
            st["n_sensor_trip"] = 0

        def step(obs, t, dt):
            rec["ticks"] += 1
            if st["t0"] is None:
                st["t0"] = t
                if beaker and not st["placed"]:
                    rec["beaker_mass_kg"] = hold_beaker(model, data)
                    st["placed"] = True
            if st["i"] >= len(plist):
                rec["finished"] = True
                S["fail"] = "lean sweep finished"
                return [], "failed"
            p = plist[st["i"]]
            if st["phase"] == "rest":
                if t - st["t0"] >= REST_S:
                    start_profile(t)
                return [{"mode": "base", "twist": (0.0, 0.0)}], "running"
            el = t - st["t0"]
            if el >= p["T"] + TAIL_S:
                done = {k: v for k, v in p.items() if k in ("name", "kind", "v", "w", "a", "dec", "a_lat")}
                done.update(peak_lean_true_deg=st["seg"], peak_lean_sensor_deg=st["sensor"], ticks_over_limit_true=st["n_true_trip"],
                            ticks_over_limit_sensor=st["n_sensor_trip"], duration_s=p["T"], sign=p["sign"])
                rec["results"].append(done)
                print(f"  {pose} {p['name']}: true peak {max(st['seg'].values()):.3f} deg (stop {st['seg']['down']:.3f}), "
                      f"sensor peak {max(st['sensor'].values()):.3f} deg, ticks over 1.0 deg: true {st['n_true_trip']} sensor {st['n_sensor_trip']}",
                      file=sys.__stdout__, flush=True)
                st["i"] += 1
                st["phase"] = "rest"
                st["t0"] = t
                return [{"mode": "base", "twist": (0.0, 0.0)}], "running"
            if el < p["t_up"]:
                seg = "up"
            elif el < p["t_c"]:
                seg = "cruise"
            elif el < p["T"]:
                seg = "down"
            else:
                seg = "tail"
            s = scalar_at(el, p["peak"], p["a"], p["dec"], p["t_up"], p["t_c"], p["T"])
            tw = twist_of(p, s, p["sign"])
            # per tick: true lean and the tilt sensor's reading
            tl = true_tilt()
            sr = tilt_sensor.read(data)
            st["seg"][seg] = max(st["seg"][seg], tl)
            st["sensor"][seg] = max(st["sensor"][seg], sr)
            if tl > LIMIT_DEG:
                st["n_true_trip"] += 1
            if lean_trips(sr, LIMIT_DEG):
                st["n_sensor_trip"] += 1
            return [{"mode": "base", "twist": tw}], "running"

        return {"reset": reset, "step": step, "S": S}

    orig = staging_source._pose_controller
    staging_source._pose_controller = fake_pose_controller
    cfg = dict(STAGING_CFG, drive_max_lean_deg=5.0, drive_timeout=3000.0)   # the staging's own check is raised for this run only (see the docstring)
    if pose != "zombie":
        # MEASUREMENT ONLY (not a staging change): with the carry pose the left arm stops about 0.24 rad short of its target (joints 1, 3, 4, 5;
        # no arm contact at the stop; the right arm reaches it). The ARMS phase then times out at its 0.03 rad tolerance. For these runs the tolerance is
        # 0.3 rad, so the stage moves on with the arms where they stop; the arm joints are then held at the same stopped pose for the whole run.
        cfg["arms_tol"] = 0.3
    try:
        task = make_task(None, task_cfg=task_cfg, staging_cfg=cfg)
        with contextlib.redirect_stdout(io.StringIO()):
            loop_cfg = {"tick_dump": arm_trace_hook(rec, home_l, home_r, model)} if trace else None
            s = run_episode(task, model, data, stop_after_handoff_s=0.5, loop_cfg=loop_cfg)
    finally:
        staging_source._pose_controller = orig
    # diagnostics (arm tracking at the end of the run): the joints against the arm targets of the ARMS phase, and the joint limits
    diag = {}
    for sd, target in (("left", home_l), ("right", home_r)):
        ids = arm_ids(model, sd)
        q = np.array([data.qpos[a] for a in ids["qadr"]])
        lo = np.array([model.jnt_range[j][0] for j in ids["jnt"]])
        hi = np.array([model.jnt_range[j][1] for j in ids["jnt"]])
        diag[sd] = {"q_rad": [round(float(v), 4) for v in q], "target_rad": [round(float(v), 4) for v in target],
                    "err_rad": [round(float(v), 4) for v in q - np.array(target)], "at_limit": [bool(v) for v in (np.abs(q - lo) < 0.01) | (np.abs(q - hi) < 0.01)]}
    rec["arm_diag"] = diag
    rec["ncon_end"] = int(data.ncon)
    rec["arm_contacts_end"] = contact_pairs(model, data)
    rec["episode_outcome"] = s.get("outcome")
    rec["staging_error"] = s.get("staging_error")
    rec["oracle_max_drive_lean_deg_staging_check"] = find_key(s, "max_base_lean_deg_by_phase")
    rec["home_pose_used_rad"] = find_key(s, "home_pose_rad")
    rec["arms_tol_used_rad"] = cfg["arms_tol"]
    rec["limit_deg"] = LIMIT_DEG
    rec["safe_deg"] = SAFE_DEG
    rec["smoke"] = smoke
    rec["utc"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M")
    return rec



def save(rec):
    out_dir = PROJECT_ROOT / "data" / "lean_speed_limits"
    out_dir.mkdir(parents=True, exist_ok=True)
    tag = "smoke" if rec["smoke"] else "full"
    out = out_dir / f"{rec['pose']}_{tag}_{rec['utc']}.json"
    tmp = out.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(rec, indent=1))
    tmp.replace(out)
    return out


def summarize():
    """Prints the tables for the report from the newest finished run of each pose (a run with more than the 2 smoke profiles)."""
    rows = {}
    for pose in POSES:
        files = sorted(glob.glob(str(PROJECT_ROOT / "data" / "lean_speed_limits" / f"{pose}_*.json")))   # full runs and the traced runs (their profiles are the same)
        if not files:
            print(f"{pose}: no full run")
            continue
        done = [f for f in files if json.loads(Path(f).read_text())["finished"] and len(json.loads(Path(f).read_text())["results"]) > 2]
        if not done:
            print(f"{pose}: no finished full run (newest: {Path(files[-1]).name}, {json.loads(Path(files[-1]).read_text())['staging_error']})")
            continue
        rows[pose] = json.loads(Path(done[-1]).read_text())
        print(f"{pose}: {Path(done[-1]).name} outcome={rows[pose]['episode_outcome']} finished={rows[pose]['finished']} "
              f"beaker_mass={rows[pose]['beaker_mass_kg']} staging_error={rows[pose]['staging_error']} arms_tol={rows[pose].get('arms_tol_used_rad')}")
    print()
    print("| pose | profile | peak true lean deg | stop (ramp down) deg | tilt sensor peak deg | ticks > 1.0 true | ticks > 1.0 sensor |")
    print("|---|---|---|---|---|---|---|")
    for pose, rec in rows.items():
        for r in rec["results"]:
            t, sn = r["peak_lean_true_deg"], r["peak_lean_sensor_deg"]
            print(f"| {pose} | {r['name']} | {max(t.values()):.3f} | {t['down']:.3f} | {max(sn.values()):.3f} | {r['ticks_over_limit_true']} | {r['ticks_over_limit_sensor']} |")
    print()
    print("Largest profile with peak true lean under SAFE_DEG (per pose, per family):")
    for pose, rec in rows.items():
        for kind, key in (("straight", "v"), ("spin", "w"), ("arc", "a_lat")):
            ok = [r for r in rec["results"] if r["kind"] == kind and max(max(r["peak_lean_true_deg"].values()), 0.0) < SAFE_DEG]
            ok_sensor = [r for r in rec["results"] if r["kind"] == kind and max(r["peak_lean_sensor_deg"].values()) < SAFE_DEG]
            best = max(ok, key=lambda r: r[key]) if ok else None
            best_s = max(ok_sensor, key=lambda r: r[key]) if ok_sensor else None
            print(f"  {pose} {kind}: by true lean {best and (best['name'], best[key])}; by sensor {best_s and (best_s['name'], best_s[key])}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", choices=POSES)
    ap.add_argument("--smoke", action="store_true", help="two profiles only (a timing and wiring check)")
    ap.add_argument("--summarize", action="store_true")
    ap.add_argument("--trace", action="store_true", help="diagnostic: record the arm errors every 0.5 s during the run (tick_dump hook)")
    args = ap.parse_args()
    if args.summarize:
        summarize()
        return 0
    if not args.pose:
        ap.error("--pose or --summarize")
    rec = run_pose(args.pose, smoke=args.smoke, trace=args.trace)
    if args.trace:
        rec["smoke"] = True                 # a diagnostic run is never a full result (the summary reads only *_full_*)
    out = save(rec)
    print(f"saved {out}")
    print(f"episode {rec['episode_outcome']} staging_error={rec['staging_error']} finished={rec['finished']} results={len(rec['results'])}")
    expected = 2 if args.smoke else len(build_profiles())
    return 0 if rec["finished"] and len(rec["results"]) == expected else 1


if __name__ == "__main__":
    sys.exit(main())
