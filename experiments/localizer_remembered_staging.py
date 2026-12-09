"""Navigation stage 6 physics run (NAV-10): the staging drive on the robot's OWN estimate, from a remembered start.

    MUJOCO_GL=egl python experiments/localizer_remembered_staging.py --level none|realistic|harsh --seed S --out <run folder> [--kidnap] [--sim-truth]

What runs: the beaker task's staging with NAV_CFG base_pose_source "localizer" (set for this run only; the config default is unchanged). The robot
starts from its stored parked pose: the true start plus a seeded error (sd 0.10 m, 5 degrees; TESTS ONLY, NAV_CFG remembered_test_error_*). The
robot's localizer (src/localizer_runtime.py) runs the remembered start (turn in place until confident), then drives on the estimate, and keeps
watching for lost-again. The world model, the drive, the creep, the clearance and lean checks all read the estimate.

    --sim-truth   the same staging with the stand-in (sim truth), no localizer: the baseline for the same run.
    --kidnap      test only: while driving, when the true base is half way from the drive start to the staging pose, the base is moved 0.5 m to its
                  left and turned 30 degrees (the simulator only: the odometry is told nothing, so it sees no motion). The lost-again rule must fire,
                  the full self-orientation must relocate the robot, and the drive must continue to the same target.

The ORACLE (this script only) reads the true pose for the log and the scores. Seeds: lidar = S+1, odometry = S+2, filter = S+3, stored pose = S+4.

Writes, in --out: the episode files of run_episode; runtime_log.npz (every control tick of the localizer: phase, procedure state, estimate, spreads,
reported motion, scan flag, and the truth); truth_log.npz (every tick: the true base pose, the oracle); events.json (every occurrence); meta.json; summary.json.
Pass: the staging reaches the handoff (STAGING_COMPLETE). The numbers are reported; no threshold is applied here.
"""

import argparse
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

from src import base_pose_source, oracle, robot_specs  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import load_or_build_localization_map  # noqa: E402
from src.localizer_runtime import LocalizerRuntime, TRACKING  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src.task_beaker_hotplate import load_task, make_task  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402
from experiments.episode_test_sources import make_cheat_arm_stage  # noqa: E402

KIDNAP_SIDEWAYS_M = 0.5        # m: to the robot's left, test only
KIDNAP_TURN_DEG = 30.0         # degrees: test only


def write_json(path, obj):
    """Writes a JSON file through a temporary name, so an interrupted write leaves the old file intact."""
    tmp = f"{path}.tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True, default=str)
    os.replace(tmp, path)


def write_npz(path, arrays):
    """Writes arrays to a compressed npz through a temporary name."""
    tmp = f"{path}.tmp.npz"
    np.savez_compressed(tmp, **arrays)
    os.replace(tmp, path)


def make_kidnap(model, data, odometry, goal_xy, state):
    """Test-only source: moves the base once, half way along the drive (see the module docstring). state records what was done."""
    gx, gy = goal_xy

    def step(obs):
        if state["done"]:
            return None
        x, y, h = oracle.base_pose(model, data)                       # ORACLE: the test's trigger and the teleport
        if "d0" not in state:
            state["d0"] = math.hypot(gx - x, gy - y)
            return None
        if math.hypot(gx - x, gy - y) > 0.5 * state["d0"]:
            return None
        nx = x - KIDNAP_SIDEWAYS_M * math.sin(h)
        ny = y + KIDNAP_SIDEWAYS_M * math.cos(h)
        nh = wrap_angle(h + math.radians(KIDNAP_TURN_DEG))
        data.qpos[0], data.qpos[1] = nx, ny
        data.qpos[3:7] = (math.cos(nh / 2), 0.0, 0.0, math.sin(nh / 2))
        mujoco.mj_forward(model, data)
        odometry.reference = (nx, ny, nh)                              # the sensor is told nothing: no motion is reported for the jump
        state.update(done=True, t=float(obs["time"]), before=[round(x, 4), round(y, 4), round(h, 4)], after=[round(nx, 4), round(ny, 4), round(nh, 4)])
        return None

    return step


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", required=True, choices=sorted(robot_specs.ODOMETRY_SPECS["levels"]), help="the odometry error level")
    ap.add_argument("--seed", type=int, required=True, help="the run's seed (lidar S+1, odometry S+2, filter S+3, stored pose S+4)")
    ap.add_argument("--out", required=True, help="the run folder (created)")
    ap.add_argument("--kidnap", action="store_true", help="test only: move the base half way along the drive (lost-again test)")
    ap.add_argument("--sim-truth", action="store_true", help="the baseline: the stand-in (sim truth), no localizer")
    ap.add_argument("--diagnose-scans", action="store_true",
                    help="test only: record every lidar scan with the true pose and the hit geoms (ORACLE), stop after 300 scans (diagnosis of the good fit)")
    ap.add_argument("--arm-stage", choices=["cheat"], default=None,
                    help="pick-and-place (test only): the task's arm stage 'cheat' (the beaker is teleported onto the hotplate 2 s after the handoff; "
                         "NOT the arm policy). Runs the episode to its end (SUCCESS expected). Default: stop 0.5 s after the handoff (staging only).")
    ap.add_argument("--pipeline", action="store_true",
                    help="the real end-to-end pick-and-place: the scripted MPVI pipeline (src/mpvi_pipeline.py: the fixed plan with the scripted pick and "
                         "place skills; no cheat stage). The stance search runs first (seeded with --seed). Runs to the end (SUCCESS expected).")
    args = ap.parse_args()
    if args.pipeline and args.arm_stage:
        sys.exit("--pipeline and --arm-stage cheat are different tests; pick one")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if NAV_CFG.get("follow"):
        sys.exit("NAV_CFG follow is on; this test is the scripted staging (follow off)")

    seeds = {"lidar": args.seed + 1, "odometry": args.seed + 2, "filter": args.seed + 3, "remembered": args.seed + 4}
    sim = load_task(cameras=True)
    # the arm stage factory (test only): the cheat stage from the test helpers, or none (the staging only)
    if args.pipeline:
        from src.mpvi_pipeline import make_pipeline_task
        from src.stance_select import StanceSelectionError
        try:
            task = make_pipeline_task(task_cfg=TASK_CFG, run_dir=out / "search", stance_seed=args.seed)
        except StanceSelectionError as e:
            write_json(out / "summary.json", {"level": args.level, "seed": args.seed, "outcome": "no_stance", "stop": str(e)})
            print(f"FAIL  no stance: {e}", flush=True)
            return False
    else:
        task = make_task((lambda m, d: make_cheat_arm_stage(m, d)) if args.arm_stage == "cheat" else None)
    maps, map_source, _ = load_or_build_localization_map(sim.model, sim.data)
    x0, y0 = TASK_CFG["spawn_xy"]                                        # the true start: the designed spawn (TASK_CFG); the first tick's truth is checked against it below
    h0 = TASK_CFG["spawn_yaw"]
    rng = np.random.default_rng(seeds["remembered"])
    xy_err, deg_err = NAV_CFG["remembered_test_error_xy_m"], NAV_CFG["remembered_test_error_deg"]
    remembered = (x0 + rng.normal(0.0, xy_err), y0 + rng.normal(0.0, xy_err), wrap_angle(h0 + math.radians(rng.normal(0.0, deg_err))))
    lidar = Lidar(sim.model, seed=seeds["lidar"], noise=True)
    scan_rec = []
    if args.diagnose_scans:
        scan_once = lidar.scan

        def recording_scan(data):
            sc = scan_once(data)
            x, y, h = oracle.base_pose(sim.model, data)[:3]              # ORACLE: diagnosis only
            scan_rec.append((float(data.time), x, y, h, np.asarray(sc.ranges, float), np.asarray(sc.states), np.asarray(sc.hit_geom)))
            if len(scan_rec) >= 300:
                np.savez_compressed(out / "scan_diagnosis.npz", t=np.array([r[0] for r in scan_rec]), pose=np.array([r[1:4] for r in scan_rec]),
                                    ranges=np.stack([r[4] for r in scan_rec]), states=np.stack([r[5] for r in scan_rec]),
                                    hit_geom=np.stack([r[6] for r in scan_rec]), geom_body=np.array([sim.model.body(int(sim.model.geom_bodyid[g])).name
                                                                                                  for g in range(sim.model.ngeom)]),
                                    geom_name=np.array([sim.model.geom(g).name for g in range(sim.model.ngeom)]),
                                    mount=np.asarray(lidar.mount, float), beam_angles=np.asarray(lidar.beam_angles, float))
                raise SystemExit("diagnostic stop after 300 scans")
            return sc
        lidar.scan = recording_scan
    odometry_specs = dict(robot_specs.ODOMETRY_SPECS)
    odometry_specs["odometry_error_level"] = args.level
    odometry = OdometrySensor(sim.model, seed=seeds["odometry"], specs=odometry_specs)
    runtime = None
    if not args.sim_truth:
        runtime = LocalizerRuntime(sim.model, sim.data, maps, odometry, lidar, remembered, seed=seeds["filter"],
                                   truth=lambda: oracle.base_pose(sim.model, sim.data)[:3])
        base_pose_source.set_setting("localizer")
        base_pose_source.register(runtime)
    else:
        base_pose_source.set_setting("sim_truth_stand_in")      # --sim-truth: the stand-in, pinned (NAV-11), not the config default
    kidnap = {"done": False}
    truth_rows = []

    def extra(model, data):
        def log_truth(obs):
            x, y, h = oracle.base_pose(model, data)[:3]                  # ORACLE: the log only
            truth_rows.append((float(obs["time"]), x, y, h))
        sources = {"truth log": {"name": "truth log", "step": log_truth}}
        if args.kidnap:
            if runtime is None:
                raise SystemExit("--kidnap needs the localizer (not --sim-truth)")
            sources["kidnap"] = {"name": "kidnap", "step": make_kidnap(model, data, odometry, TASK_CFG["staging_xy"], kidnap)}
        return sources

    try:
        summary = run_episode(task, sim.model, sim.data, out_dir=out, extra_sources=extra,
                              stop_after_handoff_s=None if (args.arm_stage or args.pipeline) else 0.5)
    finally:
        base_pose_source.clear()

    handoff = summary.get("handoff_time")
    # the goal is the stance the staging drove to: the pipeline's stance selection draws it (task["stance_selection"]); the test task's TASK_CFG stance otherwise
    chosen = (task.get("stance_selection") or {}).get("chosen") if args.pipeline else None
    if chosen:
        gx, gy = chosen["xy"]
        gyaw = chosen["yaw"]
    else:
        gx, gy = TASK_CFG["staging_xy"]
        gyaw = TASK_CFG["staging_yaw"]
    truth = np.asarray(truth_rows, float) if truth_rows else np.zeros((0, 4))
    report = {"level": args.level, "seed": args.seed, "seeds": seeds, "outcome": summary["outcome"], "handoff_time_s": handoff,
              "map_source": map_source, "remembered_pose": [round(v, 4) for v in remembered],
              "start_truth_at_first_tick": [round(float(v), 4) for v in truth[0, 1:4]] if truth.size else None,
              "start_error_mm": None, "kidnap": kidnap if args.kidnap else None}
    if truth.size:
        report["start_error_mm"] = round(1000 * math.hypot(truth[0, 1] - x0, truth[0, 2] - y0), 3)
    if handoff is not None and truth.size:
        k = int(np.argmin(np.abs(truth[:, 0] - handoff)))
        tx, ty, th = truth[k, 1], truth[k, 2], truth[k, 3]
        ex, ey = gx - tx, gy - ty                                         # the goal minus the true base: + along the heading = still to go
        report["parking_truth"] = {"along_cm": round(100 * (ex * math.cos(gyaw) + ey * math.sin(gyaw)), 3),
                                   "across_cm": round(100 * (-ex * math.sin(gyaw) + ey * math.cos(gyaw)), 3),
                                   "position_cm": round(100 * math.hypot(ex, ey), 3),
                                   "heading_deg": round(math.degrees(wrap_angle(th - gyaw)), 3)}
    if runtime is not None:
        rows = runtime.rows
        keys = ["t", "phase", "state", "x", "y", "h", "sd_xy_m", "sd_heading_rad", "odo_forward_m", "odo_turn_rad", "scanned", "tx", "ty", "th",
                "err_xy_m", "err_heading_deg", "held", "located", "fit_cluster", "fit_good"]
        arrays = {k: np.asarray([r[k] for r in rows], dtype=float) for k in keys if k not in ("phase", "state", "scanned", "held", "located")}
        arrays["phase"] = np.asarray([r["phase"] for r in rows], dtype="U12")
        arrays["state"] = np.asarray([r["state"] for r in rows], dtype="U12")
        arrays["scanned"] = np.asarray([r["scanned"] for r in rows], bool)
        arrays["held"] = np.asarray([r["held"] for r in rows], bool)
        arrays["located"] = np.asarray([r["located"] for r in rows], bool)
        write_npz(out / "runtime_log.npz", arrays)
        tracking = [r for r in rows if r["phase"] == TRACKING]
        errs = np.asarray([r["err_xy_m"] for r in tracking], float)
        herr = np.asarray([r["err_heading_deg"] for r in tracking], float)
        start_ev = [e for e in runtime.events if e[1] == "start"]
        hand = [e for e in runtime.events if e[1] == "handover (start)"]
        report["remembered_start"] = {"start_t": start_ev[0][0] if start_ev else None, "handover_t": hand[0][0] if hand else None,
                                      "turn_at_handover_deg": hand[0][2]["turn_deg"] if hand else None,
                                      "fallback": any(e[1] == "fallback" for e in runtime.events)}
        report["estimate_error_tracking"] = {"ticks": int(errs.size), "mean_cm": round(100 * float(errs.mean()), 3) if errs.size else None,
                                             "worst_cm": round(100 * float(errs.max()), 3) if errs.size else None,
                                             "heading_mean_deg": round(float(herr.mean()), 3) if herr.size else None,
                                             "heading_worst_deg": round(float(herr.max()), 3) if herr.size else None}
        report["lost_again"] = len(runtime.relocations)
        report["relocations"] = runtime.relocations
        report["procedures"] = runtime.procedures
        report["fail_reason"] = runtime.fail_reason
        write_json(out / "events.json", runtime.events)
    if truth.size:
        write_npz(out / "truth_log.npz", {"t": truth[:, 0], "x": truth[:, 1], "y": truth[:, 2], "h": truth[:, 3]})
    meta = {"test": "navigation stage 6 (NAV-10): the staging on the robot's own estimate, remembered start", "level": args.level,
            "base_pose_source": "sim_truth_stand_in" if runtime is None else "localizer", "seeds": seeds, "arm_stage": args.arm_stage or ("pipeline" if args.pipeline else None),
            "localizer_specs": None if runtime is None else dict(robot_specs.LOCALIZER_SPECS), "kidnap": bool(args.kidnap),
            "outcome": summary["outcome"]}
    write_json(out / "meta.json", meta)
    write_json(out / "summary.json", report)

    print(f"run folder: {out}", flush=True)
    print(f"level {args.level}, seed {args.seed}, outcome {summary['outcome']}, handoff at {handoff} s, source "
          f"{meta['base_pose_source']}, kidnap {kidnap if args.kidnap else 'no'}", flush=True)
    if "parking_truth" in report:
        p = report["parking_truth"]
        print(f"  parking (sim truth at the handoff): along {p['along_cm']:+.3f} cm, across {p['across_cm']:+.3f} cm, position "
              f"{p['position_cm']:.3f} cm, heading {p['heading_deg']:+.3f} deg", flush=True)
    if runtime is not None:
        rs_ = report["remembered_start"]
        print(f"  remembered start: handover at {rs_['handover_t']} s (turn {rs_['turn_at_handover_deg']} deg), fallback {rs_['fallback']}", flush=True)
        e = report["estimate_error_tracking"]
        print(f"  estimate error while tracking: mean {e['mean_cm']} cm, worst {e['worst_cm']} cm; heading worst {e['heading_worst_deg']} deg", flush=True)
        print(f"  lost again {report['lost_again']}, procedures {report['procedures']}, fail {report['fail_reason']}", flush=True)
        for r in report["relocations"]:
            print(f"    relocation: lost at {r.get('lost_t')} s, relocated at {r.get('relocated_t')} s ({r.get('duration_s')} s), "
                  f"pose {r.get('relocated_pose')}", flush=True)
    if args.pipeline:
        orch = task["pipeline"]["orchestrator"]["state"]
        ok_check, diag = task["check_success"](sim.model, sim.data)
        report["pipeline"] = {"plan_finished": bool(orch.get("finished")), "success_check": bool(ok_check),
                              "success_diag": {k: v for k, v in diag.items() if k != "plan_finished"},
                              "stance_search_dir": task.get("stance_search_dir"), "chosen_stance": chosen}
        write_json(out / "summary.json", report)
        ok = summary["outcome"] == "SUCCESS" and bool(ok_check)
    else:
        ok = summary["outcome"] == ("SUCCESS" if args.arm_stage else "STAGING_COMPLETE") and handoff is not None
    print(f"{'PASS' if ok else 'FAIL'}  {'the pick-and-place episode succeeds (scripted pipeline)' if args.pipeline else 'the pick-and-place episode succeeds (arm stage cheat, test only)' if args.arm_stage else 'the staging reaches the handoff'}", flush=True)
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
