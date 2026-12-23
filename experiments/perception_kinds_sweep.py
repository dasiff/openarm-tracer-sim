"""Short perception-ON run for the fused known kinds (rows M921 to M923): the real chain (camera render, detector, locator, fusion, world model) on the locator study's views.

The robot is placed at each of 9 views (3 distances x 3 bearings, as experiments/detector_kinds_study.py) for DWELL_S seconds of simulated time each (the camera
is the only thing that moves; the objects stay), the world model is refreshed every STEP_S, and the passive kinds log (src/perception/log.py) is written. At the end,
the world model's entries for the beaker and the hotplate are compared with the truth (ORACLE, this script only). Run once with hotplate_from_perception False and once True.

    MUJOCO_GL=egl python experiments/perception_kinds_sweep.py --out <folder>
"""

import argparse
import json
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))
if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
    os.environ["MUJOCO_GL"] = "egl"

import numpy as np  # noqa: E402

import locator_uncertainty_study as lus  # noqa: E402
import perception_bias_diagnosis as pbd  # noqa: E402  (pins the base pose to the truth stand-in: no localizer in a kinematic view)
from src import oracle, perception_source  # noqa: E402
from src.perception.log import make_kinds_log  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import PERCEPTION_CFG  # noqa: E402
from src.world_model import make_sim_world_model  # noqa: E402

DWELL_S = 7.0        # s of simulated time at each view
STEP_S = 0.05        # s between world-model refreshes (the detector runs at rate_hz inside)
DIST_M = (0.5, 0.8, 1.2)
BEARING_DEG = (-30.0, 0.0, 30.0)
PEDESTAL_M = 0.25


def run(out, from_perception):
    PERCEPTION_CFG["hotplate_from_perception"] = from_perception
    perception_source.set_setting("perception")
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    pbd.BENCH_TOP = bench_top_z(model)
    cam_id = model.camera("eagle_cam").id
    arms = pbd.HANDOFF[1]
    world = make_sim_world_model(model, data, source="perception")
    src = perception_source.active()
    log = make_kinds_log(model, data, out / f"perception_kinds_log_from_{from_perception}.csv")
    t = 0.0
    for dist in DIST_M:
        for bearing in BEARING_DEG:
            lus.place_view(model, data, cam_id, dict(name="v", dist=dist, bearing=bearing, pedestal=PEDESTAL_M, tilt_off=0.0), arms)
            for _ in range(int(DWELL_S / STEP_S)):
                t += STEP_S
                data.time = t
                world.refresh(t)
                log["step"]({"time": t})
    truth_hp = np.array(data.site("hotplate_top").xpos, float)
    truth_bk = np.array(oracle.beaker_position(model, data), float)
    res = {"from_perception": from_perception, "sim_time_s": t, "kind_rows": len(src.kind_rows), "stats": dict(src.stats)}
    hp = world.get("hotplate")
    res["hotplate_entry"] = {"found": hp.found, "position": hp.position.tolist(), "truth_top": truth_hp.tolist(),
                             "error_xy_mm": 1000 * float(np.hypot(*(hp.position[:2] - truth_hp[:2])))}
    fus = {name: {"estimate": o.estimate.tolist(), "sigma_m": o.sigma_m, "status": o.status, "n": o.n_sightings,
                  "error_xy_mm": 1000 * float(np.hypot(*(o.estimate[:2] - truth_hp[:2])))} for name, o in src.kind_fusions["hotplate"].objects.items()}
    res["hotplate_fused"] = fus
    try:
        bk = world.get("beaker")
        res["beaker_entry"] = {"position": bk.position.tolist(), "truth": truth_bk.tolist(), "error_mm": 1000 * float(np.linalg.norm(bk.position - truth_bk))}
    except KeyError:
        res["beaker_entry"] = None
    res["entry_ids"] = sorted(e.id for e in world.entries())
    perception_source.clear()
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    results = [run(out, fp) for fp in (False, True)]
    tmp = out / "summary.json.tmp"
    tmp.write_text(json.dumps(results, indent=1))
    os.replace(tmp, out / "summary.json")
    print(json.dumps(results, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
