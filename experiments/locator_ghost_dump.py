"""Ghost isolation (night step 1a): runs the real pipeline with --perception cut at --until-s and, in each camera frame that has a beaker box,
dumps which geoms/bodies carry the beaker label in the segmentation (pixel counts, the geom's body, world position, the true camera pose).

Run: CAP_GB=4 bash experiments/run_capped.sh data/logs/ghost_dump_<stamp>.log python experiments/locator_ghost_dump.py --seed 1 --out data/ghost/dump_seed1 --until-s 1.6
"""
import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import locator_ghost_run as lgr  # noqa: E402
from src.perception import camera_frames as cf  # noqa: E402

DUMPS = []
_orig_seg = cf.CameraFrames._segmentation


def _seg(self, posed):
    seg = _orig_seg(self, posed)
    m = self.model
    rec = {"geoms": []}
    for g in sorted(self.geom_to_object):
        n = int((seg == g).sum())
        b = int(m.geom_bodyid[g])
        rec["geoms"].append({"geom": g, "geom_name": m.geom(g).name, "body": m.body(b).name, "label": self.geom_to_object[g], "px": n,
                             "world_pos": [round(float(v), 4) for v in posed.geom_xpos[g]]})
    ids, cnt = np.unique(seg, return_counts=True)
    rec["all_geoms_in_frame"] = {int(i): [m.geom(int(i)).name, m.body(int(m.geom_bodyid[int(i)])).name, int(c)] for i, c in zip(ids, cnt) if i >= 0}
    rec["labelled_px"] = sum(x["px"] for x in rec["geoms"])
    rec["cam_world"] = [round(float(v), 4) for v in posed.cam_xpos[self.cam_id]]
    rec["cam_R_fwd"] = [round(float(v), 4) for v in -posed.cam_xmat[self.cam_id].reshape(3, 3)[:, 2]]
    rec["n_labelled_geoms"] = len(self.geom_to_object)
    DUMPS.append(rec)
    return seg


cf.CameraFrames._segmentation = _seg


_orig_capture = cf.CameraFrames.capture


def _capture(self, world, t):
    n0 = len(DUMPS)
    fr = _orig_capture(self, world, t)
    for rec in DUMPS[n0:]:
        rec.update(t=float(t), believed_cam=[round(float(v), 4) for v in fr.cam_pos], believed_fwd=[round(float(v), 4) for v in -fr.cam_R[:, 2]],
                   believed_base=[round(float(v), 4) for v in world.base_pose()[:3]], data_time=float(self.data.time),
                   boxes={k: [float(x) for x in b] for k, b in fr.boxes.items()},
                   true_base=[round(float(v), 4) for v in self.data.qpos[:3]])
    return fr


cf.CameraFrames.capture = _capture


def _cache_stance_selection(seed):
    """The stance search takes about 20 minutes and its result does not depend on the perception chain: keep it (pickle, data/ghost/sel_seed<S>.pkl) so a repeat run starts at once."""
    import pickle
    from src import stance_select
    path = PROJECT_ROOT / "data" / "ghost" / f"sel_seed{seed}.pkl"
    original = stance_select.apply_stance_selection

    def cached(*a, **kw):
        if path.exists():
            return pickle.loads(path.read_bytes())
        sel = original(*a, **kw)
        tmp = path.with_suffix(".tmp")
        tmp.write_bytes(pickle.dumps(sel))
        tmp.replace(path)
        return sel
    stance_select.apply_stance_selection = cached

if __name__ == "__main__":
    import atexit
    out = sys.argv[sys.argv.index("--out") + 1]
    _cache_stance_selection(int(sys.argv[sys.argv.index("--seed") + 1]))

    def save():
        Path(out).mkdir(parents=True, exist_ok=True)
        Path(out, "segmentation_dump.json").write_text(json.dumps(DUMPS, indent=1))
    atexit.register(save)
    try:
        lgr.main()
    finally:
        save()
