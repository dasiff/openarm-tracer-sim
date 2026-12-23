"""PERCEPTION STAND-IN: the fake detector (design plan section 18.2; rows M473 to M477, M549). Pure numpy, no scene.

Checks: the box from a segmentation array; misses at 49/50/225/400 px (with statistics); the seeded run repeats exactly;
no false alarms; the rate (5 Hz on sim time); the delay (0.15 s); the steady offset redrawn only past the thresholds;
clear glass times 1.5; motion blur grows with speed; errors scale with the box size.

Run: python experiments/perception_detector_test.py   (exit 0 = pass). Prints PASS or FAIL per check.
"""

import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception.detector import StandInDetector, boxes_from_segmentation  # noqa: E402
from src.task_config import PERCEPTION_CFG as CFG  # noqa: E402
# Item 2c (row M720): the generic opaque object of these checks is "cup", a known kind for this test only (an unknown label is not reported now).
# The labels, the checks and their expected values are unchanged; "cup" has no per_kind entry, so it uses the top-level values.
CFG = {**CFG, "known_kinds": ("beaker", "cup", "hotplate")}   # hotplate: so the per_kind entries of CFG pass the detector check; no test box is a hotplate

FAILS = []


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


FWD = np.array([0.0, 0.0, -1.0])     # camera looks straight down
POS = np.array([0.0, 0.0, 1.0])
NOISE_OFF = dict(wobble_px=0.0, blur_px_per_mps=0.0)   # the steady offset alone


def box_of(px_side, u=200.0, v=200.0, px=None):
    """A square box of px_side pixels, centred at (u, v) (the centre is the box centre before errors)."""
    half = px_side / 2.0
    n = int(px if px is not None else px_side * px_side)
    return (u - half, v - half, u + half, v + half, n)


def frame(det, boxes, t, pos=POS, fwd=FWD, speed=0.0):
    det.detect(boxes, pos, fwd, speed, t)
    return det.ready(t + 1.0)        # collect everything that is ready (checked separately)


def main():
    print("boxes_from_segmentation")
    seg = np.full((6, 8), -1, dtype=int)
    seg[1:3, 2:5] = 5          # 6 pixels of geom 5
    seg[4, 6] = 7              # 1 pixel of geom 7
    seg[0, 0] = 8              # 1 pixel of geom 8 (same object as 7 below)
    boxes = boxes_from_segmentation(seg, {5: "beaker", 7: "cup", 8: "cup", 9: "absent"})
    check("beaker: 6 px, box (2,1)-(5,3)", boxes.get("beaker") == (2.0, 1.0, 5.0, 3.0, 6), str(boxes.get("beaker")))
    check("cup: two geoms summed: 2 px, box covers (0,0) and (6,4)", boxes.get("cup") == (0.0, 0.0, 7.0, 5.0, 2), str(boxes.get("cup")))
    check("an object with no visible pixels is left out", "absent" not in boxes)

    print("misses (statistics over frames, 5 Hz spacing)")
    for px, want_lo, want_hi, label in [(49, 0.0, 0.0, "49 px never"), (50, 0.0, 0.0, "50 px never (the rise starts at 50)"),
                                        (225, 0.46, 0.54, "225 px about half (linear: 0.5)"), (400, 1.0, 1.0, "400 px always")]:
        det = StandInDetector(CFG, seed=11)
        n_frames = 4000
        hits = 0
        for k in range(n_frames):
            t = k * 0.2
            got = det.detect({"cup": box_of(20, px=px)}, POS, FWD, 0.0, t)
            hits += len(got)
        rate = hits / n_frames
        check(f"misses: {label}", want_lo - 1e-12 <= rate <= want_hi + 1e-12, f"detected {rate:.3f} of {n_frames} frames")

    print("seeded repeat")
    def run_seq(seed):
        det = StandInDetector(CFG, seed=seed)
        out = []
        for k in range(60):
            pos = POS + np.array([0.02 * k, 0.0, 0.0])
            got = det.detect({"beaker": box_of(50, u=180 + k, px=900), "cup": box_of(30, u=120, px=500)}, pos, FWD, 0.05, k * 0.2)
            out += [(d.label, d.center_uv) for d in got]
        return out
    a, b, c = run_seq(3), run_seq(3), run_seq(4)
    check("same seed gives identical detections", a == b and len(a) > 0, f"{len(a)} detections")
    check("a different seed gives different detections", a != c)

    print("no false alarms")
    det = StandInDetector(CFG, seed=5)
    none = sum(len(det.detect({}, POS, FWD, 0.0, k * 0.2)) for k in range(300))
    check("no objects in view -> no detections in 300 frames", none == 0, f"got {none}")
    try:
        StandInDetector(replace_cfg(CFG, false_alarm_rate=0.1), seed=5)
        check("false_alarm_rate above 0 is refused (not built)", False)
    except NotImplementedError:
        check("false_alarm_rate above 0 is refused (not built)", True)

    print("rate and delay")
    det = StandInDetector(CFG, seed=6)
    due_frames, times = 0, []
    for k in range(10000):                          # 10 s of sim time, 1 ms steps
        t = k * 0.001
        if det.due(t):
            if det.detect({"cup": box_of(40, px=800)}, POS, FWD, 0.0, t):
                due_frames += 1
                times.append(t)
    check("5 Hz: 50 frames in 10 s of sim time", due_frames == 50, f"got {due_frames}")
    gaps = np.diff(times)
    check("5 Hz: frames at least 0.2 s apart", bool(np.all(gaps >= 0.2 - 1e-6)), f"min gap {gaps.min():.6f}")
    det = StandInDetector(CFG, seed=7)
    det.detect({"cup": box_of(40, px=800)}, POS, FWD, 0.0, 1.0)
    check("delay: not ready 0.14 s after the frame", det.ready(1.14) == [])
    got = det.ready(1.15)
    check("delay: ready 0.15 s after the frame", len(got) == 1 and math.isclose(got[0].t_ready, 1.15), f"{len(got)} ready")
    check("delay: t_capture is the frame time", len(got) == 1 and got[0].t_capture == 1.0)
    check("delay: ready() removes what it returns", det.ready(9.0) == [])

    print("offset redrawn only past the thresholds")
    det = StandInDetector(replace_cfg(CFG, **NOISE_OFF), seed=8)
    bx = {"cup": box_of(60, px=2000)}          # 60 px box: scale 1; no wobble or blur, so the error is the steady offset
    def err_at(t, pos, fwd):
        got = det.detect(bx, pos, fwd, 0.0, t)
        return np.array(got[0].center_uv) - np.array([200.0, 200.0])
    f0 = np.array([0.0, 0.0, -1.0])
    e0 = err_at(0.0, POS, f0)
    check("the steady offset is not zero", bool(np.linalg.norm(e0) > 0.0), f"offset {e0.round(3).tolist()}")
    check("moved 0.25 m (under 0.3 m): offset kept", np.allclose(err_at(0.2, POS + [0.25, 0, 0], f0), e0))
    check("moved 0.29 m from the draw pose: offset kept", np.allclose(err_at(0.4, POS + [0.29, 0, 0], f0), e0))
    e3 = err_at(0.6, POS + [0.31, 0, 0], f0)
    check("moved 0.31 m: offset redrawn", not np.allclose(e3, e0))
    f9 = np.array([math.sin(math.radians(9)), 0.0, -math.cos(math.radians(9))])
    check("turned 9 deg from the new draw pose: offset kept", np.allclose(err_at(0.8, POS + [0.31, 0, 0], f9), e3))
    f11 = np.array([math.sin(math.radians(11)), 0.0, -math.cos(math.radians(11))])
    e11 = err_at(1.0, POS + [0.31, 0, 0], f11)
    check("turned 11 deg: offset redrawn", not np.allclose(e11, e3))

    print("clear glass x1.5")
    det = StandInDetector(CFG, seed=9)
    got = det.detect({"beaker": box_of(60, px=2000), "cup": box_of(60, px=2000)}, POS, FWD, 0.0, 0.0)
    sig = {d.label: d.sigma_px for d in got}
    off = {d.label: d.offset_sigma_px for d in got}
    check("beaker sigma is 1.5 times the cup sigma", math.isclose(sig["beaker"], 1.5 * sig["cup"], rel_tol=1e-12),
          f"{sig['beaker']:.4f} vs {sig['cup']:.4f}")
    check("beaker steady offset is 1.5 times the cup's", math.isclose(off["beaker"], 1.5 * off["cup"], rel_tol=1e-12))

    print("motion blur grows with speed")
    s_vals = []
    for speed in (0.0, 0.1, 1.0):
        det = StandInDetector(CFG, seed=10)
        got = det.detect({"cup": box_of(60, px=2000)}, POS, FWD, speed, 0.0)
        s_vals.append(got[0].sigma_px)
    expect0 = math.sqrt(3.0 ** 2 + 3.0)      # M988: the centre's wobble variance is (1 - 0.5/2) x 2^2 = 3
    check("speed 0: sigma = sqrt(offset^2 + (1 - frac/2) wobble^2) = 3.464 px", math.isclose(s_vals[0], expect0, rel_tol=1e-12), f"{s_vals[0]:.4f}")
    check("speed 0.1 m/s: sigma includes 1 px of blur", math.isclose(s_vals[1], math.sqrt(3.0 ** 2 + 3.0 + 1.0 ** 2), rel_tol=1e-12),
          f"{s_vals[1]:.4f}")
    check("speed 1 m/s: sigma includes 10 px of blur", math.isclose(s_vals[2], math.sqrt(3.0 ** 2 + 3.0 + 10.0 ** 2), rel_tol=1e-12),
          f"{s_vals[2]:.4f}")
    check("blur grows with speed", s_vals[0] < s_vals[1] < s_vals[2])

    print("errors scale with the box size")
    sizes = {}
    for side in (30, 60, 120):
        det = StandInDetector(CFG, seed=12)
        got = det.detect({"cup": box_of(side, px=side * side)}, POS, FWD, 0.0, 0.0)
        sizes[side] = got[0].sigma_px
    check("box 120 px gives twice the sigma of the 60 px reference", math.isclose(sizes[120], 2 * sizes[60], rel_tol=1e-12),
          f"{sizes[120]:.3f} vs {sizes[60]:.3f}")
    check("box 30 px gives half the sigma of the reference", math.isclose(sizes[30], 0.5 * sizes[60], rel_tol=1e-12))

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


def replace_cfg(cfg, **kw):
    out = dict(cfg)
    out.update(kw)
    return out


if __name__ == "__main__":
    sys.exit(main())
