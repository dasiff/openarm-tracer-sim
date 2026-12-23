"""Step 6 (check only): beaker boxes from the normal (anti-aliased, model default) segmentation render vs the no-anti-aliasing render, same frames."""
import sys, os, json
sys.path.insert(0, "."); sys.path.insert(0, "experiments"); os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco
import perception_image_check as ic
from src import head
from src.perception.detector import boxes_from_segmentation
from src.task_config import IMAGE_CHECK_CFG as C

h = ic.Harness()
m, d = h.model, h.data
base = tuple(C["base_xy_yaw_deg"]); h.place_robot(base, float(C["pedestal_m"]))
geom = h.geometry()
print("model offsamples (live default):", int(m.vis.quality.offsamples))
g2o = h.frames.geom_to_object
H_, W_ = h.frames.height, h.frames.width
live = mujoco.Renderer(m, H_, W_); live.enable_segmentation_rendering()          # the model's own setting (what a run uses)
saved = int(m.vis.quality.offsamples); m.vis.quality.offsamples = 0
noaa = mujoco.Renderer(m, H_, W_); noaa.enable_segmentation_rendering()
m.vis.quality.offsamples = saved
rng = np.random.default_rng(7)
rows = []
for dist in range(ic.N_DIST):
    for view in range(ic.N_VIEW):
        for k in range(6):
            xy = ic.draw_beaker_xy(geom, rng, dist, view)
            if xy is None: break
            h.set_occluder(xy, False, 0.0, 1); h.set_beaker(xy)
            posed = head.posed_data(m, d, None)
            out = []
            for r in (live, noaa):
                r.update_scene(posed, camera="eagle_cam"); raw = r.render()
                seg = np.where(raw[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM), raw[:, :, 0], -1)
                out.append(boxes_from_segmentation(seg, g2o).get("beaker"))
            if out[0] is None or out[1] is None:
                rows.append(dict(dist=dist, view=view, status="no_box")); continue
            a, b = out
            rows.append(dict(dist=dist, view=view, status="ok", px_live=a[4], px_noaa=b[4], diffs=[abs(a[i] - b[i]) for i in range(4)], live=a[:4], noaa=b[:4]))
ok = [r for r in rows if r["status"] == "ok"]
alld = np.array([x for r in ok for x in r["diffs"]])
per_edge = np.array([r["diffs"] for r in ok])
print("frames", len(rows), "ok", len(ok))
print("all edges: median %.3f px, mean %.3f, max %.3f, share zero %.3f" % (np.median(alld), alld.mean(), alld.max(), (alld == 0).mean()))
for i, n in enumerate(["left", "top", "right", "bottom"]):
    print(f"  {n}: median {np.median(per_edge[:, i]):.3f}  max {per_edge[:, i].max():.3f}")
print("per frame max edge diff: median %.3f max %.3f" % (np.median(per_edge.max(axis=1)), per_edge.max()))
print("pixel count live vs noaa: median ratio %.4f" % np.median([r["px_live"] / r["px_noaa"] for r in ok]))
json.dump(rows, open(os.path.expanduser("~/scratch/postplace_fix/aa_check.json"), "w"), default=float)
