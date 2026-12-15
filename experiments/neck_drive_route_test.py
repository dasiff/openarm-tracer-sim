"""
The neck route while the base drives (NAV-106 to NAV-108, David 2026-12-14 item 3): the staging DRIVE phase sends the neck command, the loop
clamps it to the allowed-angle table, the neck moves only while the arms are still, and the safety filter gets the neck's commanded pose once,
when the arms start to move after it.

    MUJOCO_GL=egl python experiments/neck_drive_route_test.py            (run through experiments/run_capped.sh, CAP_GB=4)
    MUJOCO_GL=egl python experiments/neck_drive_route_test.py --no-sim   (the pure checks only)

Part A (no simulator): the filter's shapes take a fixed neck pose (the eagle camera's box moves, the arm capsules do not, the working pose
gives back the default placement), the plugin forwards it to its shapes, the command validation accepts and refuses neck commands, and the
clamp of the working pose is (-59, 50).

Part B (simulator, one staging episode, safety filter on, the arms held at the zombie pose after the handoff): every tick is recorded (the
phase, the commands, the neck joints). Checks: the neck commands come only in PEDESTAL (the exit) and DRIVE; each command is a one-cell step
from the last; consecutive moves respect the rate limit (NAV-111); every commanded cell is inside the table except the exit in PEDESTAL; no neck
command and no neck motion in ARMS and START; the ACTUAL joint angles on every DRIVE tick (first turn included) are inside the table with the 0.1 deg
settling tolerance; the neck reaches the last cell, which is the bench aim; the filter's set_neck is called once, with that pose, after the last command.

Pass: every check PASS (exit 0).
"""

import argparse
import contextlib
import io
import math
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import gc  # noqa: E402

import numpy as np  # noqa: E402

from src import commands, neck_drive, robot_specs  # noqa: E402
from src.head import PAN_JOINT, TILT_JOINT, tilt_below_level_from_joint, tilt_joint_from_below_level  # noqa: E402
from src.safety_filter.robot_model import shared_robot_only_model  # noqa: E402
from src.safety_filter.shapes import RobotShapes  # noqa: E402
from src.safety_filter import config as sfcfg  # noqa: E402
from src.safety_filter_plugin import SafetyFilterPlugin  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""), flush=True)


# ---------------------------------------------------------------- Part A: pure checks (filter shapes, plugin, commands, clamp)

class _Rec:
    """A stand-in shapes object that records the neck poses it is given."""
    def __init__(self):
        self.calls = []

    def set_neck(self, pan_rad, tilt_joint_rad):
        self.calls.append((pan_rad, tilt_joint_rad))


def part_a():
    print("\nPart A: filter shapes, plugin, command, clamp", flush=True)
    shapes = RobotShapes(shared_robot_only_model(), PROJECT_ROOT / sfcfg.SHAPES_FILE)
    state = _state()
    base = shapes.place(state)
    base_by_id = {s.id: s for s in base}
    home_pan, home_tilt = 0.0, math.radians(tilt_joint_from_below_level(robot_specs.HEAD_CFG["home_tilt_below_level_deg"]))   # rad, the joint convention
    cl = neck_drive.clamp(robot_specs.HEAD_CFG["home_pan_deg"], robot_specs.HEAD_CFG["home_tilt_below_level_deg"])
    check("the clamp of the working pose is not a hold and gives (-59, 50)", not cl["hold"] and cl["pan_deg"] == -59.0 and cl["tilt_below_level_deg"] == 50.0,
          f"{cl}")
    shapes.set_neck(math.radians(cl["pan_deg"]), math.radians(tilt_joint_from_below_level(cl["tilt_below_level_deg"])))
    moved = shapes.place(state)
    by_id = {s.id: s for s in moved}
    cam_id = "eagle_cam_body_box"
    shift = float(np.linalg.norm(np.asarray(by_id[cam_id].centre) - np.asarray(base_by_id[cam_id].centre))) if cam_id in base_by_id else 0.0
    check("the fixed neck pose moves the eagle camera's box", shift > 0.01, f"shift {shift * 1000:.1f} mm")
    caps_same = all(np.array_equal(np.asarray(by_id[k].a), np.asarray(base_by_id[k].a)) and np.array_equal(np.asarray(by_id[k].b), np.asarray(base_by_id[k].b))
                    and by_id[k].r == base_by_id[k].r for k in base_by_id if base_by_id[k].kind == "capsule")
    check("every arm capsule is placed exactly as before (link1_2 and link2 unchanged)", caps_same)
    shapes.set_neck(home_pan, home_tilt)
    back = {s.id: s for s in shapes.place(state)}
    same_back = all(np.array_equal(np.asarray(back[k].a if back[k].kind == "capsule" else back[k].centre),
                                   np.asarray(base_by_id[k].a if base_by_id[k].kind == "capsule" else base_by_id[k].centre)) for k in base_by_id)
    check("the working pose given with set_neck gives back the default placement exactly", same_back)
    rec1, rec2 = _Rec(), _Rec()
    stub = type("Stub", (), {"neck_shapes": [rec1, rec2]})()
    SafetyFilterPlugin.set_neck(stub, 0.5, 0.6)
    check("the plugin forwards the neck pose to every shapes object it uses", rec1.calls == [(0.5, 0.6)] and rec2.calls == [(0.5, 0.6)])
    ahead = neck_drive.aim_angles((0.0, 0.0, 1.0), 0.0, (5.0, 0.0, 1.0))
    left_low = neck_drive.aim_angles((0.0, 0.0, 1.0), 0.0, (0.0, 2.0, 0.0))
    yawed = neck_drive.aim_angles((1.0, 1.0, 1.0), math.pi / 2, (1.0, 3.0, 1.0))
    check("the aim: straight ahead is (0, 0); to the left is a positive pan; below is a positive tilt; the base yaw is taken out",
          abs(ahead[0]) < 1e-9 and abs(ahead[1]) < 1e-9 and abs(left_low[0] - 90.0) < 1e-9 and abs(yawed[0]) < 1e-9
          and abs(neck_drive.aim_angles((0, 0, 1.0), 0.0, (1.0, 0.0, 0.0))[1] - 45.0) < 1e-9,
          f"{ahead} {left_low} {yawed}")
    bt = neck_drive.bench_top_centre()
    check("the bench top centre comes from the lab map (x, y at the bench centre, z the top)", abs(bt[0]) < 1e-6 and abs(bt[1]) < 1e-6 and 0.9 < bt[2] < 1.0, f"{bt}")
    c, msg = commands.validate_command({"mode": "neck", "pan_deg": -59.0, "tilt_below_level_deg": 50.0})
    bad, _ = commands.validate_command({"mode": "neck", "pan_deg": float("nan"), "tilt_below_level_deg": 50.0})
    check("a neck command is valid, and a non-finite one is refused", c == {"mode": "neck", "pan_deg": -59.0, "tilt_below_level_deg": 50.0} and bad is None, f"{c} {msg}")


def _state():
    from src.safety_filter.shapes import RobotState
    return RobotState(base_xyz=(0.765, 1.085, 0.1527), base_quat=(0.7071068, 0.0, 0.0, -0.7071068), pedestal_m=0.155)


# ---------------------------------------------------------------- Part B: one staging episode with the neck route

def part_b():
    from src import base_pose_source
    from src.episode_runner import run_episode
    from src.task_beaker_hotplate import load_task, make_task
    from src.task_config import NAV_CFG

    print("\nPart B: staging episode (ARMS, PEDESTAL, DRIVE, CREEP_IN) with the neck route", flush=True)
    base_pose_source.set_setting("sim_truth_stand_in")
    sides = ("left", "right")
    rec = {"ticks": []}
    fix_calls = []
    orig_set_neck = SafetyFilterPlugin.set_neck

    def recording_set_neck(self, pan_rad, tilt_joint_rad):
        fix_calls.append((float(pan_rad), float(tilt_joint_rad), rec["t"]))
        return orig_set_neck(self, pan_rad, tilt_joint_rad)

    SafetyFilterPlugin.set_neck = recording_set_neck
    rec["t"] = 0.0
    sim = load_task(cameras=False)
    model, data = sim.model, sim.data
    pan_adr = int(model.jnt_qposadr[model.joint(PAN_JOINT).id])
    tilt_adr = int(model.jnt_qposadr[model.joint(TILT_JOINT).id])

    def hold_home_arms(m, d):
        """After the handoff: the arms are commanded to hold where they are (one arms command per tick), so the filter is asked for the arms."""
        def step(obs):
            rec["t"] = obs["time"]
            return {"mode": "arms", "arm_targets": {sd: [float(v) for v in obs["applied"]["arm_targets"][sd]] for sd in sides}}
        return {"name": "hold_arms", "step": step, "state": {}}

    task = make_task(arm_stage=hold_home_arms)
    base_z_adr = int(model.jnt_qposadr[model.joint("base_float").id]) + 2     # the base's free joint z (the world model's base z in the sim)
    orig_make_policy = task["make_policy"]

    def make_policy(model_, data_):
        pol = orig_make_policy(model_, data_)
        inner = pol["step"]

        def step(obs):
            rec["t"] = obs["time"]
            phase = pol["status"]().get("phase")
            cmds = inner(obs)
            cmds_list = [c for c in (cmds if isinstance(cmds, list) else [cmds]) if isinstance(c, dict)]
            rec["ticks"].append({"t": obs["time"], "phase": phase, "cmds": cmds_list,
                                 "neck": (float(data_.qpos[pan_adr]), float(data_.qpos[tilt_adr])),
                                 "base_pose": tuple(float(v) for v in obs["base_pose"]), "base_z": float(data_.qpos[base_z_adr]), "pedestal": float(obs["pedestal_height"])})
            return cmds
        pol["step"] = step
        return pol

    task["make_policy"] = make_policy
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            summary = run_episode(task, model, data, stop_after_handoff_s=0.5)
    finally:
        SafetyFilterPlugin.set_neck = orig_set_neck
        gc.collect()
    print(f"  episode outcome {summary.get('outcome')}; staging error {summary.get('staging_error')}", flush=True)
    ticks = rec["ticks"]
    table = neck_drive.load_table()
    tol = 0.1
    cmd_ticks = [(tk["t"], tk["phase"], c["pan_deg"], c["tilt_below_level_deg"]) for tk in ticks for c in tk["cmds"] if c.get("mode") == "neck"]
    check("the staging sends neck commands (the path toward the bench aim)", len(cmd_ticks) >= 1, f"{len(cmd_ticks)} commands")
    if not cmd_ticks:
        return
    phases = sorted({c[1] for c in cmd_ticks})
    check("the neck commands come only in PEDESTAL and DRIVE (arms still at home)", set(phases) <= {"PEDESTAL", "DRIVE"}, f"phases {phases}")
    first_drive_t = next((tk["t"] for tk in ticks if tk["phase"] == "DRIVE"), float("inf"))
    cells = [(int(c[2]), int(c[3])) for c in cmd_ticks]
    steps_ok = all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1 for a, b in zip([(0, 50)] + cells[:-1], cells))
    check("every neck command is a one-cell step (one joint, one degree) from the previous cell", steps_ok)
    gaps = [b[0] - a[0] for a, b in zip(cmd_ticks, cmd_ticks[1:])]
    min_gap = min(gaps) if gaps else float("nan")
    limit_gap = 1.875 / robot_specs.HEAD_CFG["speed_limit_deg_s"] * 0.999
    check("the rate limit: consecutive cells are at least one move apart (1.875 x 1 deg / speed)", not gaps or min_gap >= limit_gap,
          f"smallest gap {min_gap * 1000:.1f} ms (limit {limit_gap * 1000:.1f} ms)")
    bad_cells = [c for c in cells if not neck_drive.is_inside(c, table)]
    exit_cells = [c for c, c_t in zip(cells, cmd_ticks) if c_t[1] == "PEDESTAL" and not neck_drive.is_inside(c, table)]
    check("every commanded cell is inside the table, except the exit out of the working pose before DRIVE begins",
          all(c_t[1] == "PEDESTAL" for c, c_t in zip(cells, cmd_ticks) if not neck_drive.is_inside(c, table)),
          f"{len(bad_cells)} cells outside the table, all in PEDESTAL (exit): {len(exit_cells)}")
    still = [tk for tk in ticks if tk["phase"] in ("ARMS", "START")]
    max_move = max(float(np.max(np.abs(np.array(tk["neck"]) - np.array(still[0]["neck"])))) for tk in still) if still else float("nan")
    no_cmd = not any(c["mode"] == "neck" for tk in still for c in tk["cmds"])
    check("no neck command and no neck motion while the arms move (ARMS, START)", bool(still) and no_cmd and max_move < math.radians(0.1),
          f"neck commands {'none' if no_cmd else 'SOME'}; largest joint change {math.degrees(max_move):.4f} deg over {len(still)} ticks (settling, limit 0.1 deg)")
    drive_ticks = [tk for tk in ticks if tk["phase"] == "DRIVE"]
    actual = [(math.degrees(tk["neck"][0]), tilt_below_level_from_joint(math.degrees(tk["neck"][1])), tk["t"]) for tk in ticks]
    dr = [(p_, t_, tm) for (p_, t_, tm), tk in zip(actual, ticks) if tk["phase"] == "DRIVE"]
    outside_drive = [(round(p_, 2), round(t_, 2), round(tm, 2)) for p_, t_, tm in dr if not neck_drive.inside_with_tolerance(p_, t_, table, tol)]
    check("ACTUAL neck joint angles on every DRIVE tick are inside the table (0.1 deg)", bool(dr) and not outside_drive,
          f"{len(dr)} DRIVE ticks, outside: {len(outside_drive)} {outside_drive[:3]}")
    first_inside = next((i for i, (p_, t_, tm) in enumerate(actual) if neck_drive.inside_with_tolerance(p_, t_, table, tol)), None)
    if first_inside is not None:
        after = [(round(p_, 2), round(t_, 2)) for p_, t_, tm in actual[first_inside:] if not neck_drive.inside_with_tolerance(p_, t_, table, tol)]
    else:
        after = ["never inside"]
    t_in = actual[first_inside][2] if first_inside is not None else float("nan")
    check("the actual neck is inside the table from before DRIVE begins, and stays inside to the end (the exit is in PEDESTAL)",
          first_inside is not None and t_in <= first_drive_t and not after, f"inside from {t_in:.2f} s (DRIVE starts {first_drive_t:.2f} s); "
          f"outside afterwards: {len(after)} {after[:3]}")
    end_p, end_t = actual[-1][0], actual[-1][1]
    check("the neck reaches the last commanded cell", abs(end_p - cells[-1][0]) < 0.5 and abs(end_t - cells[-1][1]) < 0.5,
          f"end pan {end_p:.2f}, tilt {end_t:.2f} below level (last cell {cells[-1]})")
    if drive_ticks:
        bx, by, byaw = drive_ticks[-1]["base_pose"]
        pivot = neck_drive.neck_pivot(bx, by, byaw, drive_ticks[-1]["base_z"], drive_ticks[-1]["pedestal"])
        ap, at = neck_drive.aim_angles(pivot, byaw, neck_drive.bench_top_centre())
        cl = neck_drive.clamp(ap, at, table)
        goal = neck_drive.cell_of(cl["pan_deg"], cl["tilt_below_level_deg"])
        check("the last cell is the bench aim from the last DRIVE pose, reached within the holds (within 2 deg)",
              not cl["hold"] and abs(goal[0] - cells[-1][0]) <= 2 and abs(goal[1] - cells[-1][1]) <= 2,
              f"aim ({ap:.1f}, {at:.1f}) goal cell {goal}, last cell {cells[-1]}")
    check("the filter gets the neck pose exactly once", len(fix_calls) == 1, f"{len(fix_calls)} calls")
    if fix_calls:
        fp, ft, tf = fix_calls[0]
        want_p = math.radians(cells[-1][0])
        want_t = math.radians(tilt_joint_from_below_level(cells[-1][1]))
        check("the filter's neck pose is the last commanded cell (pan and tilt joint, rad)", abs(fp - want_p) < 1e-9 and abs(ft - want_t) < 1e-9,
              f"got ({math.degrees(fp):.3f}, {math.degrees(ft):.3f}) deg, want ({cells[-1][0]}, {math.degrees(want_t):.3f})")
        check("the filter's neck pose is given after the last neck command (when the arms first move)", tf >= cmd_ticks[-1][0], f"set_neck at {tf:.2f} s, last neck command {cmd_ticks[-1][0]:.2f} s")


def main(no_sim):
    part_a()
    if not no_sim:
        part_b()
    print(f"\n{sum(results)}/{len(results)} checks passed", flush=True)
    return all(results) and bool(results)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-sim", action="store_true", help="the pure checks only (Part A)")
    args = ap.parse_args()
    sys.exit(0 if main(args.no_sim) else 1)
