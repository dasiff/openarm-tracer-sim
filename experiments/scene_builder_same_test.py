"""Test of the shared scene builder (Dec 14 run, item 5a): each scene the callers build compiles to the same model as before the builder was shared.

For every configuration below the model is compiled through the caller's public entry point, and its fingerprint is compared with the reference
in experiments/baselines/scene_builder_reference_20261225_free_hotplate.json (the first reference, scene_builder_reference.json, was made from the code before the shared builder, src/scene_builder.py; it is kept; the four task scenes changed only by the hotplate's free joint, row M1062). The fingerprint is: the
counts of bodies, joints, geoms, sites, actuators, cameras, meshes, sensors, tendons and equality constraints; the names of each kind in model order
(one SHA-256 per kind); a SHA-256 over the geometry, the body and joint frames, the actuator settings, the mesh vertices and qpos0 and the timestep;
and the start state (qpos and ctrl after the task's own set-up).

Exit 0 when every configuration matches. The reference is written only when a change is decided (then the new file goes through a temp file and a
rename, never over the old one in place):

    source .venv/bin/activate && MUJOCO_GL=egl python experiments/scene_builder_same_test.py [--write-reference]
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/scene_builder_same_<stamp>.log python experiments/scene_builder_same_test.py
"""
import gc
import hashlib
import json
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import robot_specs  # noqa: E402
from src.simulator import RobotSimulator  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from src.task_config import POUR_CFG  # noqa: E402  (the pouring config; the pour variant of load_task)

REFERENCE = PROJECT_ROOT / "experiments" / "baselines" / "scene_builder_reference_20261225_free_hotplate.json"      # the old scene_builder_reference.json (Dec 15) stays beside it, unchanged (row M1062)
COMBINED_SCENE = PROJECT_ROOT / "models" / "scenes" / "chemistry_lab_combined.xml"

KINDS = (("body", mujoco.mjtObj.mjOBJ_BODY, "nbody"), ("joint", mujoco.mjtObj.mjOBJ_JOINT, "njnt"), ("geom", mujoco.mjtObj.mjOBJ_GEOM, "ngeom"),
         ("site", mujoco.mjtObj.mjOBJ_SITE, "nsite"), ("actuator", mujoco.mjtObj.mjOBJ_ACTUATOR, "nu"), ("camera", mujoco.mjtObj.mjOBJ_CAMERA, "ncam"),
         ("mesh", mujoco.mjtObj.mjOBJ_MESH, "nmesh"), ("sensor", mujoco.mjtObj.mjOBJ_SENSOR, "nsensor"), ("tendon", mujoco.mjtObj.mjOBJ_TENDON, "ntendon"),
         ("equality", mujoco.mjtObj.mjOBJ_EQUALITY, "neq"))
GEOMETRY = ("geom_type", "geom_size", "geom_pos", "geom_quat", "geom_bodyid", "geom_contype", "geom_conaffinity", "geom_friction",
            "body_parentid", "body_pos", "body_quat", "body_mass", "body_inertia", "jnt_type", "jnt_axis", "jnt_pos", "jnt_range", "jnt_qposadr",
            "actuator_trnid", "actuator_gainprm", "actuator_biasprm", "actuator_ctrlrange", "actuator_forcerange", "actuator_ctrllimited",
            "cam_pos", "cam_quat", "mesh_vert", "mesh_vertadr", "qpos0")

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def _hash_arrays(arrays):
    h = hashlib.sha256()
    for a in arrays:
        a = np.ascontiguousarray(np.asarray(a))
        h.update(str(a.dtype).encode() + str(a.shape).encode())
        h.update(a.tobytes())
    return h.hexdigest()


def describe(model, data=None):
    """The fingerprint of one compiled model (and of its start state, when data is given)."""
    counts, names = {}, {}
    for kind, objtype, attr in KINDS:
        n = int(getattr(model, attr))
        counts[kind] = n
        ordered = [mujoco.mj_id2name(model, objtype, i) or "" for i in range(n)]
        names[kind] = hashlib.sha256("\n".join(ordered).encode()).hexdigest()
    geometry = _hash_arrays([getattr(model, a) for a in GEOMETRY] + [np.array([model.opt.timestep, model.opt.noslip_iterations], float)])
    start = None
    if data is not None:
        start = _hash_arrays([data.qpos, data.ctrl])
    return {"counts": counts, "names": names, "geometry": geometry, "start_state": start, "timestep": float(model.opt.timestep)}


# ----------------------------------------------------------------------------------------------------------
# The configurations: each one is a caller's own public entry point (the caller builds the model; this test only compiles and reads it)
# ----------------------------------------------------------------------------------------------------------
def cfg_task_with_cameras():
    sim = load_task(TASK_CFG, cameras=True)                       # src/task_beaker_hotplate.load_task: the pipeline's scene
    return sim.model, sim.data


def cfg_task_without_cameras():
    sim = load_task(TASK_CFG, cameras=False)
    return sim.model, sim.data


def cfg_task_pour():
    sim = load_task(TASK_CFG, cameras=False, pour=POUR_CFG)       # the second beaker and the balls
    return sim.model, sim.data


def cfg_task_bench_open():
    sim = load_task({**TASK_CFG, "bench_open": True}, cameras=False)       # the bench rails removed
    return sim.model, sim.data


def cfg_combined_scene_rest():
    # experiments/rest_contacts_test.py: the combined scene, battery on, no face
    sim = RobotSimulator(model_path=str(COMBINED_SCENE), cameras=None, pedestal_lift=robot_specs.PEDESTAL_SPECS, battery=True, face=False)
    return sim.model, sim.data


def cfg_robot_only_with_cameras():
    # experiments/camera_head_episode_test.py and head_test.py: the robot description (no scene), cameras, battery on, no face
    sim = RobotSimulator(cameras=robot_specs.CAMERA_SPECS, pedestal_lift=robot_specs.PEDESTAL_SPECS, face=False, battery=True)
    return sim.model, sim.data


def cfg_safety_filter_robot_model():
    # src/safety_filter/robot_model.py: the robot-only model the safety filter compiles (battery and eagle body, no actuators)
    from src.safety_filter.robot_model import load_robot_only_model
    return load_robot_only_model(), None


def cfg_arm_hold_drive_new():
    # experiments/arm_hold_drive_test.py, NEW: arm actuators, pedestal (no battery, no head)
    from arm_hold_drive_test import Drive
    drive = Drive(new=True)
    return drive.m, drive.d


def cfg_arm_hold_drive_old():
    # experiments/arm_hold_drive_test.py, OLD: pedestal only
    from arm_hold_drive_test import Drive
    drive = Drive(new=False)
    return drive.m, drive.d


def cfg_branch_jump_demo():
    # experiments/branch_jump_demo.py load_model(): arm actuators only, no pedestal
    from branch_jump_demo import load_model
    return load_model(), None


CONFIGS = [("task_with_cameras", cfg_task_with_cameras), ("task_without_cameras", cfg_task_without_cameras), ("task_pour", cfg_task_pour),
           ("task_bench_open", cfg_task_bench_open), ("combined_scene_rest", cfg_combined_scene_rest),
           ("robot_only_with_cameras", cfg_robot_only_with_cameras), ("safety_filter_robot_model", cfg_safety_filter_robot_model),
           ("arm_hold_drive_new", cfg_arm_hold_drive_new), ("arm_hold_drive_old", cfg_arm_hold_drive_old), ("branch_jump_demo", cfg_branch_jump_demo)]


def measure():
    got = {}
    for name, fn in CONFIGS:
        model, data = fn()
        got[name] = describe(model, data)
        print(f"  compiled {name}: nbody {got[name]['counts']['body']}, ngeom {got[name]['counts']['geom']}, njnt {got[name]['counts']['joint']}, "
              f"nu {got[name]['counts']['actuator']}, ncam {got[name]['counts']['camera']}", flush=True)
        del model, data
        gc.collect()
    return got


def write_reference(got):
    tmp = REFERENCE.with_name(REFERENCE.name + ".tmp")
    tmp.parent.mkdir(parents=True, exist_ok=True)
    tmp.write_text(json.dumps(got, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    if json.loads(tmp.read_text(encoding="utf-8")) != got:          # the temp file must read back complete before it replaces the reference
        raise SystemExit("reference temp file does not read back; the reference is unchanged")
    os.replace(tmp, REFERENCE)
    print(f"reference written: {REFERENCE}")


def main():
    got = measure()
    if "--write-reference" in sys.argv:
        write_reference(got)
        return 0
    print("1. the reference exists and covers every configuration")
    ref = json.loads(REFERENCE.read_text(encoding="utf-8")) if REFERENCE.exists() else {}
    check("reference file present", bool(ref), str(REFERENCE))
    check("same configurations as the reference", set(ref) == set(got), f"missing {sorted(set(ref) - set(got))}, extra {sorted(set(got) - set(ref))}")
    print("2. each model matches the reference: counts, names in order, geometry, start state")
    for name, _ in CONFIGS:
        if name not in ref:
            check(f"{name} matches the reference", False, "no reference entry")
            continue
        diffs = [key for key in ("counts", "names", "geometry", "start_state", "timestep") if ref[name][key] != got[name][key]]
        if "counts" in diffs:
            diffs.append("(" + ", ".join(f"{k} {ref[name]['counts'][k]}->{got[name]['counts'][k]}" for k in ref[name]['counts']
                                         if ref[name]['counts'][k] != got[name]['counts'][k]) + ")")
        check(f"{name} matches the reference", not diffs, "" if not diffs else f"differs: {diffs}")
    print(f"{sum(results)} of {len(results)} checks passed")
    return 0 if results and all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
