"""Run-to-run spread of localizer replays (NAV-30 measurement; the numbers that set the PROVISIONAL REPLAY_TOL values in src/task_config.py).

The run is the minimal pipeline with the robot's own localizer and NAV_CFG["follow"] on (experiments/nav_pipeline_follow_localizer_test.py).

    live LIVE_DIR            one live localizer episode (seed as the pipeline test): LIVE_DIR/recording (replayable), LIVE_DIR/live.json,
                             LIVE_DIR/trace.npz (generalised coordinates after every control tick; row 0 = the state after the settle).
    replay LIVE_DIR K        replay of LIVE_DIR/recording with src/replay.py, the localizer rebuilt with the run's seed and registered for the
                             replay (the same setting the test asks for), verify OFF (so a mismatch does not stop the trace). Writes LIVE_DIR/replay_K.npz.
    compare REF OTHER...     per-tick maximum differences against REF (a trace directory): base position (m), heading (rad), arm joints (rad),
                             object positions (m), event timing (ticks, from the recording's phase labels). Prints a table and writes compare.json in REF's parent.

Run through experiments/run_capped.sh (one simulator at a time on this VM). Units: metres, radians, ticks.

    MUJOCO_GL=egl python experiments/replay_spread.py live data/replay_spread/<stamp>/A
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

ARM_JOINTS = [f"openarm_{s}_joint{i}" for s in ("left", "right") for i in range(1, 8)]


def decode(model, qpos):
    """Splits a qpos history (rows = ticks) into the quantities compared: base xy (m), base yaw (rad), arm joints (rad), object positions (m)."""
    import mujoco
    free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    base_adr = int(model.jnt_qposadr[free[0]])                       # the robot's base is the first free joint (src/world_model.robot_base_pose)
    objects = [int(model.jnt_qposadr[j]) for j in free[1:]]
    arm_adr = [int(model.jnt_qposadr[model.joint(n).id]) for n in ARM_JOINTS]
    q = np.asarray(qpos)
    qw, qx, qy, qz = q[:, base_adr + 3], q[:, base_adr + 4], q[:, base_adr + 5], q[:, base_adr + 6]
    yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    base_xy = q[:, base_adr:base_adr + 2]
    arms = q[:, arm_adr]
    obj = np.stack([q[:, a:a + 3] for a in objects], axis=1) if objects else np.zeros((len(q), 0, 3))
    return base_xy, yaw, arms, obj


def cmd_live(live_dir):
    import mpvi_pipeline_test as T                                   # pins sim truth at import (NAV-11); undone below, as the localizer test does
    from src import base_pose_source
    from src.task_config import NAV_CFG
    from src.task_beaker_hotplate import load_task
    from src.mpvi_pipeline import make_pipeline_task
    from src.episode_runner import run_episode
    from src.elbow_clearance_log import make_elbow_clearance_monitor
    from episode_test_sources import make_clearance_monitor

    base_pose_source.clear()
    NAV_CFG["follow"] = True
    out = Path(live_dir)
    for sub in ("episode", "recording"):
        import shutil
        shutil.rmtree(out / sub, ignore_errors=True)
    out.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    task = make_pipeline_task()
    mon = {}

    def extra(m, d):
        mon["m"] = make_clearance_monitor(m, d)
        mon["elbow"] = make_elbow_clearance_monitor(m, d)
        return {"clearance": mon["m"], "elbow": mon["elbow"]}

    rows = []

    def tick_dump(frame, info):
        rows.append(info["data"].qpos.copy())

    t0 = time.time()
    s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", record_dir=out / "recording", extra_sources=extra,
                    loop_cfg={"tick_dump": tick_dump})
    rec_meta = json.loads((out / "recording" / "meta.json").read_text())
    settle_buf = np.load(out / "recording" / "initial_state.npy")      # state vector: time, then qpos (the layout of src/run_record.state_layout)
    nq = int(rec_meta["nq"])
    qpos = np.vstack([settle_buf[1:1 + nq][None, :], np.array(rows)])
    np.savez(out / "trace.npz", qpos=qpos)
    labels = [{"tick": int(l["tick"]), "label": str(l["label"])} for l in rec_meta.get("labels", [])]
    info = {"localizer_seed": task.get("localizer_seed"), "outcome": (s or {}).get("outcome"), "ticks": len(rows), "labels": labels,
            "wall_s": round(time.time() - t0, 1), "base_pose_source": "localizer", "n_recorded": rec_meta.get("n_ticks")}
    (out / "live.json").write_text(json.dumps(info, indent=1, default=str))
    print(f"live: outcome {info['outcome']}, {info['ticks']} ticks, seed {info['localizer_seed']}, {info['wall_s']} s wall", flush=True)
    base_pose_source.clear()


def cmd_replay(live_dir, k):
    import src.replay as R
    from src import base_pose_source
    from src.localizer_setup import make_localizer_runtime
    from src.replay import replay_run

    live = Path(live_dir)
    info = json.loads((live / "live.json").read_text())
    seed = info["localizer_seed"]
    captured = {"settle": None, "rows": [], "spt": None}
    orig_build, orig_get = R.build_model, R.get_state

    def build(meta):
        model, data, reset = orig_build(meta)
        captured["spt"] = meta["steps_per_tick"]

        def reset_and_localize(m, d):
            reset(m, d)                                              # what the live run did to data before its loop (the recipe's reset)
            previous = base_pose_source.swap(make_localizer_runtime(m, d, seed=seed))
            captured["previous"] = previous
            base_pose_source.set_setting(base_pose_source.LOCALIZER)
            captured["prev_setting"] = base_pose_source.setting()
        return model, data, reset_and_localize

    def get_wrapped(model_, data_, buf):
        out = orig_get(model_, data_, buf)
        if captured["settle"] is None:                               # the first call is on_start (the state after the settle)
            captured["settle"] = out.copy()
        return out

    def step_hook(step_count, data_):
        if step_count % captured["spt"] == 0:
            captured["rows"].append(data_.qpos.copy())

    R.build_model, R.get_state = build, get_wrapped
    try:
        report = replay_run(live / "recording", out_dir=live / f"replay_{k}_tmp", video="none", verify=False, quiet=True, step_hook=step_hook)
    finally:
        R.build_model, R.get_state = orig_build, orig_get
        base_pose_source.swap(captured.get("previous"))
        if "prev_setting" in captured:
            base_pose_source.set_setting(captured["prev_setting"])
    nq = int(json.loads((live / "recording" / "meta.json").read_text())["nq"])
    qpos = np.vstack([captured["settle"][1:1 + nq][None, :], np.array(captured["rows"])])
    np.savez(live / f"replay_{k}.npz", qpos=qpos)
    print(f"replay {k}: ticks {report['ticks']}, rows {len(captured['rows'])}, wall {report['wall_seconds']:.0f} s", flush=True)


def cmd_compare(ref_dir, others):
    from src.replay import build_model
    ref = Path(ref_dir)
    meta = json.loads((ref / "recording" / "meta.json").read_text())
    model, _, _ = build_model(meta)
    ref_q = np.load(ref / "trace.npz")["qpos"]
    ref_dec = decode(model, ref_q)
    ref_info = json.loads((ref / "live.json").read_text())
    table = {}
    for name in others:
        p = Path(name)
        if p.name.startswith("replay_"):
            q = np.load(p)["qpos"]
            label = p.stem
        else:
            q = np.load(p / "trace.npz")["qpos"]
            label = p.name
        n = min(len(q), len(ref_q))
        bxy, yaw, arms, obj = decode(model, q[:n])
        rxy, ryaw, rarms, robj = (a[:n] for a in ref_dec)
        d = {"ticks_compared": n, "length_ref": len(ref_q), "length_other": len(q)}
        d["base_pos_m"] = float(np.max(np.abs(bxy - rxy)))
        d["base_pos_m_at_tick"] = int(np.argmax(np.max(np.abs(bxy - rxy), axis=1)))
        dyaw = np.abs(np.arctan2(np.sin(yaw - ryaw), np.cos(yaw - ryaw)))
        d["heading_rad"] = float(np.max(dyaw))
        d["heading_rad_at_tick"] = int(np.argmax(dyaw))
        d["arm_joints_rad"] = float(np.max(np.abs(arms - rarms)))
        d["arm_joints_rad_at_tick"] = int(np.argmax(np.max(np.abs(arms - rarms), axis=1)))
        d["objects_m"] = float(np.max(np.abs(obj - robj))) if obj.size else 0.0
        if p.name.startswith("replay_"):
            d["event_timing_ticks"] = 0       # a replay takes its phase labels from the recording: no event of its own to time
        else:
            other_labels = json.loads((p / "live.json").read_text())["labels"]
            ref_labels = ref_info["labels"]
            pairs = [(a, b) for a, b in zip(ref_labels, other_labels) if a["label"] == b["label"]]
            d["event_timing_ticks"] = int(max((abs(a["tick"] - b["tick"]) for a, b in pairs), default=0))
            d["event_count_ref_other"] = [len(ref_labels), len(other_labels)]
            d["event_labels_same_order"] = [a["label"] for a in ref_labels] == [b["label"] for b in other_labels]
        table[label] = d
    out = ref.parent / "compare.json"
    out.write_text(json.dumps(table, indent=1))
    print(f"{'run':<12}{'base m':>10}{'heading rad':>13}{'arms rad':>11}{'objects m':>11}{'events ticks':>14}{'ticks':>8}")
    for k, d in table.items():
        print(f"{k:<12}{d['base_pos_m']:>10.2e}{d['heading_rad']:>13.2e}{d['arm_joints_rad']:>11.2e}{d['objects_m']:>11.2e}{d['event_timing_ticks']:>14}{d['ticks_compared']:>8}")
    print("wrote", out)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "live":
        cmd_live(sys.argv[2])
    elif cmd == "replay":
        cmd_replay(sys.argv[2], sys.argv[3])
    elif cmd == "compare":
        cmd_compare(sys.argv[2], sys.argv[3:])
    else:
        raise SystemExit(__doc__)
