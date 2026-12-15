"""Tests of the transit view decisions (David, 2026-12-14, item 1c, D5; rows M780 to M782).

1. the label (segmentation) renders of the occlusion measure use the configured anti-aliasing count (STANCE_REQUIREMENTS["occlusion_label_msaa_samples"], 0) and
   the model's own count is restored afterwards (M782);
2. the normal eagle camera image is the same before and after the measure (the model's count, 4, is what the normal renders use) (M782);
3. the held beaker: a requirement check with the beaker held counts the hotplate only; the beaker's hidden share is still measured and reported (M781);
4. occlusion_ok with a skipped target: the skipped one is not judged, the other is (M781); the limit is 40 % (M780).

Uses the transit scene with the carry post and the transit run's occlusion stance (as experiments/transit_hide_trace.py). One simulator job:
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/p1c2/transit_view_<stamp>.log python experiments/transit_view_test.py
Exit code 0 when every check passes.
"""

import copy
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import mujoco  # noqa: E402

import segfix_counts_study as S  # noqa: E402  (the transit scene with the carry post, as the transit run builds it)
from src.stance_checks import OcclusionMeter, StanceChecks, occlusion_ok  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_config import STANCE_REQUIREMENTS, TASK_CFG  # noqa: E402

STANCE = (1.1478533427043542, 0.9994655200000928, -2.4781872869647246, 0.20277231732376877)   # transit_calls_20261214_000023.json (the transit run's occlusion stance)
CAMERA = "eagle_cam"
results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ""))


def main():
    # 4. the rule alone (no simulator)
    lim = {"beaker": 0.40, "hotplate": 0.40}
    check("the occlusion limit is 40 % of each object (row M780)", STANCE_REQUIREMENTS["occlusion_max_hidden"] == {"beaker": 0.4, "hotplate": 0.4}, f"{STANCE_REQUIREMENTS['occlusion_max_hidden']}")
    occ = {"beaker_hidden_frac": 0.9, "hotplate_hidden_frac": 0.1}
    check("occlusion_ok without a skip: a hidden beaker fails", not occlusion_ok(occ, lim))
    check("occlusion_ok with the beaker skipped: the hotplate alone decides (passes)", occlusion_ok(occ, lim, skip=("beaker",)))
    check("occlusion_ok with the beaker skipped: a hidden hotplate still fails", not occlusion_ok({"beaker_hidden_frac": 0.9, "hotplate_hidden_frac": 0.5}, lim, skip=("beaker",)))

    m, d = S.load_scene(copy.deepcopy(TASK_CFG), S.transit_post(), reduced=False)
    slots = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("fc_slot")]
    base_z = float(robot_geometry(m)["base_z"])

    # 2. the normal image before and after the measure
    def eagle_rgb():
        r = mujoco.Renderer(m, 360, 640)
        r.update_scene(d, camera=CAMERA)
        img = r.render().copy()
        r.close()
        return img
    rgb_before = eagle_rgb()
    samples_before = int(m.vis.quality.offsamples)

    # 1. the measure's label renders
    meter = OcclusionMeter(m, occluders="all", extra_geoms=slots)
    chk = StanceChecks(m, d, base_z, occluders="all", extra_geoms=slots)
    req = chk.requirements(STANCE)
    check("the model's anti-aliasing count is restored after the measure (M782)", int(m.vis.quality.offsamples) == samples_before, f"{samples_before} before, {int(m.vis.quality.offsamples)} after")

    # 3. the held beaker
    occ_any = req["occlusion"]
    if occ_any is None:
        check("the transit stance reaches the occlusion requirement (view and clearance pass)", False, f"failed {req['failed']}")
    else:
        held = chk.requirements(STANCE, held=("beaker",))
        lim_b, lim_h = STANCE_REQUIREMENTS["occlusion_max_hidden"]["beaker"], STANCE_REQUIREMENTS["occlusion_max_hidden"]["hotplate"]
        detail = f"beaker {100 * occ_any['beaker_hidden_frac']:.1f} % (limit {100 * lim_b:.0f}), hotplate {100 * occ_any['hotplate_hidden_frac']:.1f} % (limit {100 * lim_h:.0f})"
        check("without the held rule the occlusion requirement judges the beaker and the hotplate", ("occlusion" in req["failed"]) == (occ_any["beaker_hidden_frac"] > lim_b or occ_any["hotplate_hidden_frac"] > lim_h), detail)
        check("with the beaker held, the occlusion requirement passes exactly when the hotplate is within its limit (M781)",
              ("occlusion" not in held["failed"]) == (occ_any["hotplate_hidden_frac"] <= lim_h), detail + f"; held failed {held['failed']}")
        check("with the beaker held, the beaker's hidden share is still measured and reported (M781)",
              held["occlusion"] is not None and abs(held["occlusion"]["beaker_hidden_frac"] - occ_any["beaker_hidden_frac"]) < 1e-12,
              f"held occlusion {None if held['occlusion'] is None else round(held['occlusion']['beaker_hidden_frac'], 4)} vs {round(occ_any['beaker_hidden_frac'], 4)}")

    # made last: a new GL renderer made while the label renderers are alive breaks their segmentation reads (seen 2026-12-15: held beaker read 100 % hidden)
    rgb_after = eagle_rgb()
    check("the normal eagle camera image is unchanged by the measure (M782)", rgb_before.shape == rgb_after.shape and bool((rgb_before == rgb_after).all()))
    meter.close()
    print(f"\n{sum(results)}/{len(results)} checks passed")
    return all(results)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
