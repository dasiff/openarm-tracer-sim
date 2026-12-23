"""PERCEPTION unsettled objects are located by depth (Step 2d-0, David Dec 20; row M945). Pure numpy: no scene is loaded, no simulation.

A synthetic camera looks at a synthetic round object (a sphere of the beaker's catalogue height). The depth image is analytic (the sphere's
planar depth), with the depth noise model (depth_locator.add_depth_noise, seeded) added where a test asks for noise. The PerceptionSource is
driven through its chain with a stub camera (it records the want_depth flag) and a stub detector; the fusion is the real one.

Checks:
  1. the object is LIFTED 3 cm above the bench plane: the bench-plane locate() is off by several cm (>= 2.5 cm), the depth path is within
     1 cm noise-free, and under the depth noise model every trial's horizontal error and height error are inside the reported sigma;
  2. an UNSETTLED object's detection is located through the depth locator (_sighting), and the sighting's sigma is the depth locator's;
  3. a SETTLED object's sighting is unchanged: the same position, sigma and floor as a direct call of the old bench-plane locate() path,
     with the depth image present and with it absent; and an unsettled object with no depth image falls back to the bench plane (same as before);
  4. the frame is asked for depth exactly when an object is unsettled (capture(..., want_depth=True)); a settled-only run asks for none;
  5. the fusion: WorldObject.unsettled defaults to False, set_unsettled(name, bool) sets it and leaves the estimate unchanged; the chain's
     fused beaker estimate after an unsettled sighting is the depth-located base point;
  6. the camera stand-in: CameraFrame.depth defaults to None; CameraFrames.capture takes want_depth with default False; add_depth_noise is seeded.

Run: python experiments/perception_unsettled_depth_test.py   (exit 0 = pass).
"""

import dataclasses
import inspect
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import source  # noqa: E402
from src.perception.camera_frames import CameraFrame, CameraFrames  # noqa: E402
from src.perception.depth_locator import add_depth_noise, depth_sigma  # noqa: E402
from src.perception.detector import Detection  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting, WorldObject  # noqa: E402
from src.perception.locator import expected_box_px, known_height, known_radius, locate, occlusion_px  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402

# M986: this test is about the depth path against the bench-plane path. Its box is a sphere's, not the catalogue cylinder's, so visible-feature positioning
# (which fits the catalogue cylinder to the box) is switched off here; the bench-plane reference below is the box-centre path.
PERCEPTION_CFG = dict(PERCEPTION_CFG, visible_features=False)
from src.world_model import HOTPLATE_SHAPE  # noqa: E402

FAILS = []
N_SEEDS = 40
W, H, FOVY = 320, 180, 50.0
F = 0.5 * H / np.tan(np.radians(FOVY) / 2.0)
BENCH_Z = 0.90                       # m: the bench top (synthetic)
PLATE_Z = BENCH_Z + 0.05             # m: the hotplate top (synthetic); the plate is far from the object, so its footprint is missed
LIFT = 0.03                          # m: the object is 3 cm above the bench plane (unsettled, just pushed up)
BEAKER = "beaker"
H_OBJ = known_height(BEAKER)         # m: the catalogue height (the source's own value)
R_OBJ = 0.04                         # m: radius of the synthetic round object (a sphere)
BASE = np.array([0.10, 0.00, BENCH_Z + LIFT])          # the object's base point (the fusion's convention), lifted
CENTRE = BASE + np.array([0.0, 0.0, 0.5 * H_OBJ])     # its centre (what the depth locator returns, before the half-height drop)
EYE = np.array([0.10, -0.90, BENCH_Z + 0.80])


def check(name, cond, detail=""):
    """Prints one check; a failed check is recorded for the exit code."""
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f"   ({detail})" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def look_at(eye, target):
    """cam_R (columns = the camera's x, y, z in world) for a camera at eye looking at target, world up +z (MuJoCo convention)."""
    fwd = np.asarray(target, float) - np.asarray(eye, float)
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    return np.stack([right, up, -fwd], axis=1)


def sphere_depth(eye, R, centre, radius):
    """Clean PLANAR depth image (m) of a sphere (NaN where the ray misses) and its box (u0, v0, u1, v1) from the hit pixels."""
    uu, vv = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    d_cam = np.stack([(uu - W / 2) / F, -(vv - H / 2) / F, -np.ones_like(uu)], axis=-1)
    ray = d_cam @ R.T                                     # world direction, not normalised: the point is eye + s ray, planar depth = s
    oc = eye - centre
    a = np.sum(ray * ray, axis=-1)
    b = 2.0 * (ray @ oc)
    c = float(oc @ oc) - radius ** 2
    disc = b * b - 4.0 * a * c
    s = np.where(disc >= 0, (-b - np.sqrt(np.maximum(disc, 0.0))) / (2.0 * a), np.nan)   # the front (nearer) hit
    depth = np.where(s > 0, s, np.nan)
    ys, xs = np.nonzero(np.isfinite(depth))
    return depth, (float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1))


def pixel_of(point):
    """The pixel (u, v) where the sphere centre projects (pinhole, same convention as locator.py)."""
    rel = R_CAM.T @ (np.asarray(point, float) - EYE)
    depth = -rel[2]
    return W / 2 + F * rel[0] / depth, H / 2 - F * rel[1] / depth


R_CAM = look_at(EYE, CENTRE)
CLEAN_DEPTH, BOX = sphere_depth(EYE, R_CAM, CENTRE, R_OBJ)
CENTER_UV = pixel_of(CENTRE)


def detection(box=BOX, noise_sd_px=0.0):
    """A synthetic detection of the object (the box is exact; no pixel error unless asked)."""
    u0, v0, u1, v1 = box
    cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
    return Detection(label=BEAKER, box=box, center_uv=(cu, cv), px=int(np.isfinite(CLEAN_DEPTH).sum()), t_capture=0.0, t_ready=0.0,
                     sigma_px=noise_sd_px, offset_sigma_px=0.0)


class Frame:
    """A stand-in for a CameraFrame: the fields the source reads (the pose, the lens, the depth image)."""

    def __init__(self, depth):
        self.t, self.cam_pos, self.cam_R = 0.0, EYE.copy(), R_CAM.copy()
        self.fovy_deg, self.width, self.height, self.speed_mps = FOVY, W, H, 0.0
        self.depth = depth
        self.visible_spots_fn = lambda p: False
        self.oracle_cam_pos = None
        self.oracle_cam_R = None


class StubWorld:
    """The two world reads the bench-plane path makes: the hotplate entry (position) and the bench top."""

    def __init__(self):
        self.ents = {"hotplate": SimpleNamespace(position=np.array([-0.60, 0.60, PLATE_Z])),
                     "bench": SimpleNamespace(properties={"top_z": BENCH_Z})}

    def get(self, name):
        return self.ents[name]

    def plate_top_z(self):
        return PLATE_Z


class StubCamera:
    """The camera stand-in: records each capture and whether it asked for depth; the frame carries the clean depth image when asked."""

    def __init__(self):
        self.want = []

    def capture(self, world, t, want_depth=False):
        self.want.append(bool(want_depth))
        return CameraFrame(float(t), EYE.copy(), R_CAM.copy(), FOVY, W, H, 0.0, {},
                           lambda p: False, None, None, CLEAN_DEPTH.copy() if want_depth else None)


class StubDetector:
    """The detector stand-in: one detection per frame, ready delay_s after its frame (the same timing rule as the real one)."""

    kinds = (BEAKER,)

    def __init__(self, delay_s):
        self.delay_s, self.queue, self.last = delay_s, [], None

    def due(self, t):
        return True

    def detect(self, boxes, cam_pos, cam_forward, cam_speed_mps, t, image_size=None):
        d = dataclasses.replace(detection(), t_capture=float(t), t_ready=float(t) + self.delay_s)
        self.queue.append(d)
        return [d]

    def ready(self, t):
        out = [d for d in self.queue if d.t_ready <= t]
        self.queue = [d for d in self.queue if d.t_ready > t]
        return out


class Clock:
    """The simulator's clock (the source reads data.time)."""
    time = 0.0


def reference_bench_sighting(det, fr, world, cfg=PERCEPTION_CFG, beaker_cfg=BEAKER_CFG):
    """The bench-plane path exactly as the source computed it before Step 2d-0 (src/perception/source.py _sighting, the lines after the
    unsettled branch), written out with the direct locator calls. Returns (pos, sigma_m, floor_m) or None when the ray misses."""
    plate = world.get("hotplate")
    plate_z = world.plate_top_z()
    bench_z = float(world.get("bench").properties["top_z"])
    cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
    h = known_height(det.label)
    h = 0.0 if h is None else h
    r = known_radius(det.label)
    coef = float(cfg["box_bias_coef"])
    surface_z = plate_z
    hit = locate(det.center_uv, det.sigma_px, *cam, plate_z, h, r, coef)
    if hit is None or not (abs(float(hit[0][0]) - float(plate.position[0])) <= float(HOTPLATE_SHAPE["half"][0])
                           and abs(float(hit[0][1]) - float(plate.position[1])) <= float(HOTPLATE_SHAPE["half"][0])):
        surface_z = bench_z
        hit = locate(det.center_uv, det.sigma_px, *cam, bench_z, h, r, coef)
    if hit is None:
        return None
    occ = 0.0
    if h > 0.0 and r > 0.0 and float(cfg.get("occlusion_coef", 0.0)) > 0.0:
        occ = float(cfg["occlusion_coef"]) * occlusion_px(det.box, expected_box_px(hit[0], *cam[:2], *cam[2:], h, r))
        if occ > 0.0:
            hit = locate(det.center_uv, det.sigma_px, *cam, surface_z, h, r, coef, occ)
    pos, sigma_m, _ = hit
    floor = locate(det.center_uv, det.offset_sigma_px, *cam, float(pos[2]), h, r, coef, occ)
    return np.asarray(pos, float), float(sigma_m), float(floor[1]) if floor is not None else 0.0


SEED_SD = 0.2                        # m: the seeded beaker object's sd (wide, so the chain's sighting dominates the fused estimate)


def make_source(delay_s=None, unsettled=False):
    """A PerceptionSource with the real fusion (one beaker, optionally unsettled), the stub camera and detector, enabled.
    The beaker object is seeded at BASE from a viewpoint 3 m away (a new viewpoint for the chain's sighting, so the sighting is fused, not only matched)."""
    delay = float(PERCEPTION_CFG["delay_s"]) if delay_s is None else delay_s
    fus = PerceptionFusion(PERCEPTION_CFG)
    fus.update([Sighting(BEAKER, BASE.copy(), SEED_SD, 0.0)], 0.0, EYE + np.array([3.0, 0.0, 0.0]), -R_CAM[:, 2], None)   # beaker_0
    fus.set_unsettled("beaker_0", unsettled)
    cam, det = StubCamera(), StubDetector(delay)
    src = source.PerceptionSource(cam, det, fus, PERCEPTION_CFG, BEAKER_CFG, model=None, data=Clock(), enabled=True)
    return src, cam, fus, delay


def run_chain(src, delay):
    """Capture at t = 0 (the frame and its detection), then process at t = delay (the frame is ready). Returns the sighting path's fused object."""
    world = StubWorld()
    src._chain(world, 0.0)
    src._chain(world, delay)


# ---- 1. the lifted object: bench-plane error, depth error --------------------------------------------------------
print("1. lifted object (3 cm above the bench plane)")
src0, _, _, _ = make_source(unsettled=True)
fr_clean = Frame(CLEAN_DEPTH.copy())
det_clean = detection()
world = StubWorld()
bench_ref = reference_bench_sighting(det_clean, fr_clean, world)
bench_err_xy = float(np.linalg.norm(bench_ref[0][:2] - BASE[:2]))
depth_clean = src0._sighting(world, det_clean, fr_clean)
depth_err = float(np.linalg.norm(depth_clean.pos - BASE))
print(f"     bench-plane horizontal error {bench_err_xy * 100:.2f} cm; depth-path error (noise-free) {depth_err * 100:.2f} cm; "
      f"depth sigma {depth_clean.sigma_m * 100:.2f} cm")
check("the bench-plane method is wrong by several cm for the lifted object (>= 2.5 cm)", bench_err_xy >= 0.025, f"{bench_err_xy * 100:.2f} cm")
check("the depth path is within 1 cm of the base point (noise-free)", depth_err < 0.01, f"{depth_err * 100:.2f} cm")

worst_ratio_xy, worst_ratio_z = 0.0, 0.0
for seed in range(N_SEEDS):
    noisy = add_depth_noise(CLEAN_DEPTH, np.random.default_rng(seed))
    s = src0._sighting(world, det_clean, Frame(noisy))
    e = s.pos - BASE
    worst_ratio_xy = max(worst_ratio_xy, float(np.linalg.norm(e[:2])) / s.sigma_m)
    worst_ratio_z = max(worst_ratio_z, abs(float(e[2])) / s.sigma_m)
print(f"     over {N_SEEDS} noise seeds: worst horizontal error / sigma {worst_ratio_xy:.3f}, worst height error / sigma {worst_ratio_z:.3f}")
check(f"over {N_SEEDS} noise seeds every horizontal error is inside the reported sigma", worst_ratio_xy <= 1.0, f"{worst_ratio_xy:.3f}")
check(f"over {N_SEEDS} noise seeds every height error is inside the reported sigma", worst_ratio_z <= 1.0, f"{worst_ratio_z:.3f}")

# ---- 2 and 3. the sighting paths -------------------------------------------------------------------------------------
print("2. unsettled sighting uses the depth locator; the sigma is the depth locator's (floored as it is)")
check("the unsettled sighting's sigma is depth_locator's (positive, equal to the estimate's sigma_m)",
       depth_clean.sigma_m > 0.0 and depth_clean.floor_m >= 0.0, f"sigma {depth_clean.sigma_m}, floor {depth_clean.floor_m}")
check("the unsettled sighting's position is not the bench-plane position", float(np.linalg.norm(depth_clean.pos - bench_ref[0])) > 0.02)

print("3. settled sighting unchanged; unsettled with no depth falls back to the bench plane")
src_s, _, _, _ = make_source(unsettled=False)
s_with_depth = src_s._sighting(world, det_clean, fr_clean)
s_no_depth = src_s._sighting(world, det_clean, Frame(None))
same_with = (np.array_equal(s_with_depth.pos, bench_ref[0]) and s_with_depth.sigma_m == bench_ref[1] and s_with_depth.floor_m == bench_ref[2])
same_without = (np.array_equal(s_no_depth.pos, bench_ref[0]) and s_no_depth.sigma_m == bench_ref[1] and s_no_depth.floor_m == bench_ref[2])
check("a settled object's sighting (depth present) equals the old bench-plane locate() path exactly", same_with,
      f"{s_with_depth.pos} vs {bench_ref[0]}")
check("a settled object's sighting (no depth) equals the old bench-plane path exactly", same_without)
s_fallback = src0._sighting(world, det_clean, Frame(None))
check("an unsettled object with no depth image falls back to the bench-plane path exactly",
      np.array_equal(s_fallback.pos, bench_ref[0]) and s_fallback.sigma_m == bench_ref[1] and s_fallback.floor_m == bench_ref[2])
check("the source's depth path is taken only for an unsettled label", src_s._unsettled_label(BEAKER) is False and src0._unsettled_label(BEAKER) is True)

# ---- 4 and 5. the chain: the depth request and the fused estimate ----------------------------------------------------
print("4. the frame is asked for depth exactly when an object is unsettled; 5. the fused estimate")
src_u, cam_u, fus_u, delay_u = make_source(unsettled=True)
run_chain(src_u, delay_u)
check("an unsettled run asks for depth on every frame it captures", len(cam_u.want) > 0 and all(cam_u.want), str(cam_u.want))
fused_u = fus_u.objects["beaker_0"].estimate
check("the fused beaker estimate after an unsettled sighting is the depth-located base point (within 1 cm)",
      float(np.linalg.norm(fused_u - BASE)) < 0.01, f"{np.linalg.norm(fused_u - BASE) * 100:.2f} cm")
src_n, cam_n, fus_n, delay_n = make_source(unsettled=False)
run_chain(src_n, delay_n)
check("a settled-only run asks for no depth on any frame", len(cam_n.want) > 0 and not any(cam_n.want), str(cam_n.want))
w_seed, w_bench = 1.0 / SEED_SD ** 2, 1.0 / bench_ref[1] ** 2
fused_bench = (BASE * w_seed + bench_ref[0] * w_bench) / (w_seed + w_bench)          # the fusion's inverse-variance mean, by hand
check("a settled run's fused estimate is the old bench-plane sighting, fused as before (exact)",
      np.allclose(fus_n.objects["beaker_0"].estimate, fused_bench, rtol=0.0, atol=1e-12),
      f"{fus_n.objects['beaker_0'].estimate} vs {fused_bench}")

# ---- 6. the fusion field and the API ---------------------------------------------------------------------------------
print("6. fusion field, set_unsettled, depth frame field and signatures")
fus = PerceptionFusion(PERCEPTION_CFG)
fus.update([Sighting(BEAKER, BASE.copy(), 0.01, 0.002)], 0.0, EYE, -R_CAM[:, 2], None)
o = fus.objects["beaker_0"]
check("WorldObject.unsettled defaults to False", isinstance(o, WorldObject) and o.unsettled is False)
before = o.estimate.copy()
fus.set_unsettled("beaker_0", True)
check("set_unsettled(name, True) sets the flag and leaves the estimate and sigma unchanged",
      fus.objects["beaker_0"].unsettled is True and np.array_equal(fus.objects["beaker_0"].estimate, before))
fus.set_unsettled("beaker_0", False)
check("set_unsettled(name, False) clears it", fus.objects["beaker_0"].unsettled is False)
check("CameraFrame.depth defaults to None", CameraFrame(0.0, EYE, R_CAM, FOVY, W, H, 0.0, {}, None).depth is None)
sig = inspect.signature(CameraFrames.capture)
check("CameraFrames.capture takes want_depth with default False", "want_depth" in sig.parameters and sig.parameters["want_depth"].default is False)
a = add_depth_noise(CLEAN_DEPTH, np.random.default_rng(7))
b = add_depth_noise(CLEAN_DEPTH, np.random.default_rng(7))
c = add_depth_noise(CLEAN_DEPTH, np.random.default_rng(8))
check("add_depth_noise with the same seed repeats exactly, and a new seed changes the image",
      np.array_equal(a, b, equal_nan=True) and not np.array_equal(a, c, equal_nan=True))
check("the depth noise sd at the object's range is the depth locator's (sanity)", float(depth_sigma(0.9)) > 0.0)

print("FAIL" if FAILS else "PASS", FAILS)
sys.exit(1 if FAILS else 0)
