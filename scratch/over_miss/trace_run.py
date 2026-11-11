"""Scratch (2026-11-10): LIVE re-run of the staging episode that missed OVER (seed 2680074893, the same selection), with the planner's own output logged.

    python scratch/over_miss/trace_run.py <record folder> <out json>

The episode is the same as edge_staging_20261110_111521 (the replay of that run showed the same OVER miss; this run checks it again). A wrapper around
MinkArm.step (the planner's per-tick IK call, src/mpvi_modules.py step_inner) records, for the left arm and every control tick:
the planner's reference pad position and orientation (before the sag trim), the planner's joint command arm.q_cmd (after its IK), the measured joints,
the controller's command (data.ctrl) at that tick, the sag trim correction (sag_layer.SAG_TRACE), the active skill label, and the measured pad.
Nothing in src/ is changed.
"""
import functools
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import src.edge_sampling as es  # noqa: E402
from src.mink_arm import MinkArm  # noqa: E402
from src.mpvi_modules import TRACE  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.sag_layer import SAG_TRACE  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
import demo_video  # noqa: E402

PINNED_SEED = 2680074893
LOG = []
IDS = {}
_orig_step = MinkArm.step


def _wrapped_step(self, data, position, rotation):
    _orig_step(self, data, position, rotation)
    if self.side != "left":
        return
    if "ids" not in IDS:
        IDS["ids"] = arm_ids(self.model if hasattr(self, "model") else data_model[0], "left")
    ids = IDS["ids"]
    sag = SAG_TRACE.get("left")
    p, _ = self.pad_pose(data)
    LOG.append({
        "t": float(data.time),
        "label": TRACE.get("left", {}).get("label"),
        "p_ref": np.asarray(position, float).tolist(),
        "R_ref": np.asarray(rotation, float).tolist(),
        "q_planner": np.asarray(self.q_cmd, float).tolist(),
        "q_meas": [float(data.qpos[a]) for a in ids["qadr"]],
        "ctrl_now": [float(data.ctrl[a]) for a in ids["act"]],
        "sag_correction": None if sag is None else {"p": np.asarray(sag["p"], float).tolist(), "r": np.asarray(sag["r"], float).tolist()} if isinstance(sag, dict) and "p" in sag else None,
        "pad_meas": p.tolist(),
    })


data_model = [None]
import os  # noqa: E402
NOWRAP = bool(os.environ.get("NOWRAP"))                 # NOWRAP=1: no wrapper at all (the determinism check)
if not NOWRAP:
    MinkArm.step = _wrapped_step
_orig_init = MinkArm.__init__


def _init(self, model, data, side, *a, **k):
    data_model[0] = model
    _orig_init(self, model, data, side, *a, **k)


if not NOWRAP:
    MinkArm.__init__ = _init
es.select_edge_stance = functools.partial(es.select_edge_stance, seed=PINNED_SEED)


def main():
    record, out = sys.argv[1], Path(sys.argv[2])
    demo_video.MOVED = TASK_CFG
    rc = demo_video.main(__import__("argparse").Namespace(instruction="put the beaker on the hotplate", hz=30, name="staging", no_bridge=False, record_only=record))
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({"seed": PINNED_SEED, "record": record, "rc": rc, "left_ticks": LOG}))
    tmp.replace(out)
    print("wrote", out, "entries", len(LOG))
    return rc


if __name__ == "__main__":
    sys.exit(main())
