"""
Camera-head task (DECIDED by David 2026-12-07; PROVISIONAL, sim only): one default-layout episode end to end with the scripted MPVI
pipeline (experiments/layouts30_episode.py --layout default: stance search, pick, place, outcome), with a monitor added to the control loop.

    MUJOCO_GL=egl python experiments/camera_head_episode_test.py [--out DIR]

The monitor (a loop source, read only; it never commands anything) takes a measurement every few ticks and stores it with its simulation time.
After the run, each measurement is given its staging phase from the episode log (episode_log.csv, the phase column, joined by simulation time).
The loop's observation carries no phase, so the phase is never read from it. The measurements:
  wobble      the camera's pose in the torso frame (openarm_body_link0) against its pose at the episode's first tick: the largest
              translation (mm) and rotation (deg). The torso frame moves with the pedestal and the base, so this is the head's own motion
              (the joints' deflection under load); the camera pose comes from the encoder readings through the model (src/head.py).
  readings    the largest difference of the head's encoder readings from the working pose (deg), pan and tilt.
  lean        the base's tilt from the vertical (base_link), the peak over the episode and during the drive phase (deg).
  clearance   the smallest distance (mm) of each arm's moving parts (its links, its shoulder mount and its hand) to the bracket and to the head
              (pan and tilt links and the camera body), per staging phase.

Exit code 0 when the episode runs to an outcome, the head never touches an arm (every clearance above zero), the arms at home clear the head
and the lean stays under the drive limit (STAGING_CFG drive_max_lean_deg). The numbers are printed and written to DIR/head_monitor.json.
The default output is data/camera_head/episode_default (git-ignored data).
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import head as H                     # noqa: E402
from src import robot_specs as rs             # noqa: E402
from src import episode_runner as ER          # noqa: E402
from src.task_config import STAGING_CFG, TASK_CFG   # noqa: E402

EVERY = 3                                     # ticks between two measurements (the loop runs at 150 Hz)


def _angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def RobotSimulator_for_home():
    """A fresh simulator with the camera and the pedestal at its default height, for the home pose measures."""
    from src.simulator import RobotSimulator
    sim = RobotSimulator(cameras=rs.CAMERA_SPECS, pedestal_lift=rs.PEDESTAL_SPECS, face=False, battery=True)
    sim.data.ctrl[sim.model.actuator(rs.PEDESTAL_SPECS["actuator_name"]).id] = rs.PEDESTAL_SPECS["target_height"]
    return sim


def make_head_monitor(model, data, every=EVERY):
    """A loop source that measures the head's wobble, the readings, the base lean and the arms' clearances, one row per measurement.
    Its rows carry the simulation time; summarise() gives them their phases from the episode log. Never commands anything."""
    body = lambda g: model.body(int(model.geom_bodyid[g])).name
    col = [g for g in range(model.ngeom) if model.geom_contype[g] or model.geom_conaffinity[g]]
    head_groups = {"bracket": [g for g in col if body(g) == "head_bracket"],
                   "head": [g for g in col if body(g) in ("head_pan", "head_tilt", rs.EAGLE_BODY_SPECS["name"])]}
    moving = {sd: [g for g in col if body(g).startswith(f"openarm_{sd}_")] for sd in ("left", "right")}
    torso, base = model.body("openarm_body_link0").id, model.body("base_link").id
    state = {"n": 0, "ref": None, "ticks": 0}
    rows = []                                 # one dict per measurement: t, wobble_mm, wobble_deg, lean_deg, readings_deg, clearance
    ft = np.zeros(6)

    def step(obs):
        """Measures on every `every`-th call. Never commands anything."""
        state["n"] += 1
        if state["n"] % every:
            return None
        state["ticks"] += 1
        Rt, pt = data.xmat[torso].reshape(3, 3), data.xpos[torso].copy()
        cam_pos, cam_R = H.camera_state(model, data)
        p_rel, R_rel = Rt.T @ (cam_pos - pt), Rt.T @ cam_R
        if state["ref"] is None:
            state["ref"] = (p_rel, R_rel)
        p0, R0 = state["ref"]
        mm = 1000.0 * float(np.linalg.norm(p_rel - p0))
        deg = _angle_deg(R0.T @ R_rel)
        rd = np.degrees(H.read_encoders(model, data)) - np.degrees(H.home_readings())
        Rb = data.xmat[base].reshape(3, 3)
        lean = math.degrees(math.acos(max(-1.0, min(1.0, float(Rb[2, 2])))))
        cl = {}
        for sd in ("left", "right"):
            beyond_best = None                         # INFORMATION: links beyond the shoulder base (link1 and up, the hand) against the neck
            for name, targets in head_groups.items():
                best, link0_best = None, None
                for a in moving[sd]:
                    link0 = body(a).endswith("_link0")
                    for b in targets:
                        if model.geom_bodyid[a] == model.geom_bodyid[b]:
                            continue
                        d = mujoco.mj_geomDistance(model, data, a, b, 0.3, ft)
                        if link0 and name == "bracket":        # the plate against the shoulder mounts: a decided never-close pair (row M464)
                            if link0_best is None or d < link0_best[0]:
                                link0_best = (float(d), a, b)
                            continue
                        if best is None or d < best[0]:
                            best = (float(d), a, b)
                        if not link0 and (beyond_best is None or d < beyond_best[0]):
                            beyond_best = (float(d), a, b)
                if best is not None:
                    cl[f"{sd}|{name}"] = (round(1000.0 * best[0], 3), model.geom(best[1]).name, body(best[2]))
                if link0_best is not None:
                    cl[f"info|{sd}|bracket vs shoulder base (never-close, row M464)"] = (round(1000.0 * link0_best[0], 3), model.geom(link0_best[1]).name, body(link0_best[2]))
            if beyond_best is not None:
                cl[f"info|{sd}|links beyond the base vs neck"] = (round(1000.0 * beyond_best[0], 3), model.geom(beyond_best[1]).name, body(beyond_best[2]))
        rows.append({"t": float(data.time), "wobble_mm": mm, "wobble_deg": deg, "lean_deg": lean,
                     "readings_deg": [float(rd[0]), float(rd[1])], "clearance": cl})
        return None

    return {"name": "camera_head_monitor", "step": step, "rows": rows, "ticks": state}


def summarise(rows, log_rows):
    """The measurements joined to the episode log's phases by simulation time (the log's row at or before the measurement's time).

    Returns the per-phase and overall numbers (mm, deg, deg of lean)."""
    lt = np.array([float(r["sim_time"]) for r in log_rows])
    lp = [r["phase"] for r in log_rows]
    phases, clear, overall = {}, {}, {"wobble_mm": 0.0, "wobble_deg": 0.0, "lean_deg": 0.0, "lean_drive_deg": 0.0, "readings_deg": [0.0, 0.0]}
    for r in rows:
        i = int(np.searchsorted(lt, r["t"], side="right") - 1)
        phase = lp[i] if i >= 0 else "none"
        rec = phases.setdefault(phase, {"wobble_mm": 0.0, "wobble_deg": 0.0, "lean_deg": 0.0})
        rec["wobble_mm"], rec["wobble_deg"] = max(rec["wobble_mm"], r["wobble_mm"]), max(rec["wobble_deg"], r["wobble_deg"])
        rec["lean_deg"] = max(rec["lean_deg"], r["lean_deg"])
        overall["wobble_mm"], overall["wobble_deg"] = max(overall["wobble_mm"], r["wobble_mm"]), max(overall["wobble_deg"], r["wobble_deg"])
        overall["lean_deg"] = max(overall["lean_deg"], r["lean_deg"])
        if "DRIVE" in phase.upper():                  # the log names the phase "NAV: DRIVE" (the phase prefix is the stage number)
            overall["lean_drive_deg"] = max(overall["lean_drive_deg"], r["lean_deg"])
        overall["readings_deg"] = [max(overall["readings_deg"][k], abs(r["readings_deg"][k])) for k in (0, 1)]
        for key, (mm_, gname, bname) in r["clearance"].items():
            ck = f"{phase}|{key}"
            if ck not in clear or mm_ < clear[ck][0]:
                clear[ck] = (mm_, gname, bname)
    return phases, clear, overall


def home_pose_clearance(model, data):
    """The arms at their home pose (TASK_CFG home_q_left / home_q_right, the zombie pose), at rest: the smallest distance (mm) of each arm's
    moving parts to the bracket and to the head. Kinematics only; the caller's data is changed (its arm joints are set to home)."""
    col = [g for g in range(model.ngeom) if model.geom_contype[g] or model.geom_conaffinity[g]]
    body = lambda g: model.body(int(model.geom_bodyid[g])).name
    groups = {"bracket": [g for g in col if body(g) == "head_bracket"],
              "head": [g for g in col if body(g) in ("head_pan", "head_tilt", rs.EAGLE_BODY_SPECS["name"])]}
    for side in ("left", "right"):
        for i, v in enumerate(TASK_CFG[f"home_q_{side}"], start=1):
            data.qpos[model.jnt_qposadr[model.joint(f"openarm_{side}_joint{i}").id]] = v
    mujoco.mj_forward(model, data)
    out = {}
    ft = np.zeros(6)
    for side in ("left", "right"):
        moving = [g for g in col if body(g).startswith(f"openarm_{side}_")]
        beyond = (float("inf"), "", "")               # INFORMATION: links beyond the shoulder base against the neck
        for name, targets in groups.items():
            best, link0 = (float("inf"), "", ""), (float("inf"), "", "")
            for a in moving:
                is_link0 = body(a).endswith("_link0")
                for b in targets:
                    if model.geom_bodyid[a] == model.geom_bodyid[b]:
                        continue
                    d = mujoco.mj_geomDistance(model, data, a, b, 0.3, ft)
                    if is_link0 and name == "bracket":        # the plate against the shoulder mounts: a decided never-close pair (row M464)
                        if d < link0[0]:
                            link0 = (float(d), model.geom(a).name, body(b))
                        continue
                    if d < best[0]:
                        best = (float(d), model.geom(a).name, body(b))
                    if not is_link0 and d < beyond[0]:
                        beyond = (float(d), model.geom(a).name, body(b))
            out[f"{side}|{name}"] = (round(1000.0 * best[0], 2), best[1], best[2])
            if link0[0] < float("inf"):
                out[f"info|{side}|bracket vs shoulder base (never-close, row M464)"] = (round(1000.0 * link0[0], 2), link0[1], link0[2])
        out[f"info|{side}|links beyond the base vs neck"] = (round(1000.0 * beyond[0], 2), beyond[1], beyond[2])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "data" / "camera_head" / "episode_default"))
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    holder = {}
    orig = ER.run_loop

    def with_monitor(model, data, sources, cfg, viewer=None, logger=None):
        mon = make_head_monitor(model, data)
        holder["mon"] = mon
        return orig(model, data, {**dict(sources), "camera_head_monitor": mon}, cfg, viewer=viewer, logger=logger)   # sources is a dict (name -> source)

    ER.run_loop = with_monitor
    import importlib.util
    spec = importlib.util.spec_from_file_location("layouts30_episode", ROOT / "experiments" / "layouts30_episode.py")
    L = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(L)
    sys.argv = ["layouts30_episode.py", "--layout", "default", "--out", str(out)]
    try:
        L.main()
    except SystemExit:
        pass
    finally:
        ER.run_loop = orig

    mon = holder.get("mon")
    res = json.loads((out / "result.json").read_text()) if (out / "result.json").exists() else {}
    if mon is None or not mon["rows"]:
        print("no monitor measurements (the stance search stopped before the loop)")
        sys.exit(1)
    logs = sorted(out.rglob("episode_log.csv"))
    if not logs:
        print("no episode_log.csv under", out)
        sys.exit(1)
    log_rows = list(csv.DictReader(open(logs[0], newline="")))
    phases, clear, overall = summarise(mon["rows"], log_rows)
    sim_for_home = RobotSimulator_for_home()
    home = home_pose_clearance(sim_for_home.model, sim_for_home.data)
    clear_min = min((v[0] for k, v in clear.items() if "|info|" not in k), default=None)     # the info keys are not the rule
    summary = {"outcome": res.get("outcome"), "success_check": res.get("success_check"), "plan_finished": res.get("plan_finished"),
               "wobble_mm": round(overall["wobble_mm"], 3), "wobble_deg": round(overall["wobble_deg"], 4),
               "readings_dev_deg": [round(v, 3) for v in overall["readings_deg"]],
               "lean_peak_deg": round(overall["lean_deg"], 4), "lean_drive_peak_deg": round(overall["lean_drive_deg"], 4),
               "clearance_min_mm": clear_min,
               "clearance_by_phase_mm": {k: [round(v[0], 2), v[1], v[2]] for k, v in sorted(clear.items())},
               "phases": {k: {kk: round(vv, 4) for kk, vv in v.items()} for k, v in phases.items()},
               "ticks": mon["ticks"]["ticks"], "measurements": len(mon["rows"]), "episode_log": str(logs[0].relative_to(out))}
    summary["home_pose_clearance_mm"] = home
    (out / "head_monitor.json").write_text(json.dumps(summary, indent=1, default=str))
    print(json.dumps({k: v for k, v in summary.items() if k != "clearance_by_phase_mm"}, indent=1, default=str))
    limit = STAGING_CFG["drive_max_lean_deg"]          # deg: the drive's lean limit (task_config STAGING_CFG)
    home_min = min(v[0] for k, v in home.items() if not k.startswith("info|"))
    info_beyond = [(k, v[0]) for k, v in list(clear.items()) + list(home.items()) if "links beyond the base" in k]
    print("INFO (not the rule) links beyond the shoulder base vs the neck: " + "; ".join(f"{k} {v} mm" for k, v in info_beyond) +
          f"; the 30 mm rule {'met' if min((v for _, v in info_beyond), default=99) >= 30.0 else 'NOT met'}")
    ok = (res.get("outcome") is not None and clear_min is not None and clear_min > 0.0
          and home_min > 0.0 and summary["lean_peak_deg"] <= limit)
    print("EPISODE MONITOR", "PASS" if ok else "FAIL",
          f"(outcome {res.get('outcome')}, min clearance {clear_min} mm, home min {home_min} mm, lean peak {summary['lean_peak_deg']} deg, limit {limit})")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
