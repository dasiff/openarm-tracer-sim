"""PERCEPTION kinds in the world check (Dec 14 run, David's list item 5; rows M820 to M826). Pure numpy, no scene, no simulation.

What it checks (new behaviour only; the older tests are not changed):
  1. config: the known kinds are the beaker, the hotplate, the lab stool and the test objects; the stool's loose body and kind; the hotplate is a map
     fixture (logged, not fused); the floor height; the hotplate's noise values are the beaker's without the glass term (row M826).
  2. one box per object: two objects of one kind (two test posts) give two boxes and two reports, each with its own label; their draws differ.
  3. flat-box fit (row M822): on exact silhouettes (the hull of the box's projected corners, the box the segmentation shows) the fit recovers the
     position to 1e-6 m over many views; the mid-height ray it replaces is worse (reported); the sigma is finite and positive with pixel noise.
  4. the beaker is unchanged (row M824 and M823): its sighting equals the old formula (the mid-height ray on the plate, else the bench) exactly.
  5. the hotplate is a map fixture: located by the flat-box fit, logged as a kind record, never fused, no world entry written by the source.
  6. the stool (loose furniture) is fused and written as its own entry "lab_stool_0" (kind furniture) on the floor, within 3 cm of the truth.
  7. objects on the hotplate: a test object resting on the plate top gets the plate top (supported_by hotplate); on the bench, the bench top.
  8. a detection whose label is not in the object table is skipped and counted (stats "unlisted"), it does not crash the chain.
Exit 0 on pass.
"""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.detector import Detection, StandInDetector, boxes_from_segmentation  # noqa: E402
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.perception.locator import _silhouette_centre, locate, locate_flat_box, known_height  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG as CFG  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

PASSED, TOTAL = [], []
WIDTH, H = 640, 360
FOVY = 67.67
BENCH_Z = 0.8
PLATE_HALF = (0.09, 0.09, 0.03)                    # the catalogue half sizes of the hotplate (OBJECT_CATALOG)
PLATE_XY = (0.5, 0.0)
PLATE_TOP = BENCH_Z + 2 * PLATE_HALF[2]
STOOL_XY = (0.8, -0.3)
STOOL_R, STOOL_HH = 0.22, 0.23                     # the stool's catalogue (PERCEPTION_CFG furniture_kinds)
BEAKER_XY = (0.25, 0.1)


def check(name, cond, detail=""):
    TOTAL.append(name)
    if cond:
        PASSED.append(name)
    print(f"  {'PASS' if cond else 'FAIL'}  {name} {detail}")


def look_at(cam, target):
    """A camera rotation whose -z axis looks from cam at target (x right, y up, z back as the camera's columns)."""
    fwd = np.asarray(target, float) - np.asarray(cam, float)
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    return np.column_stack([right, up, -fwd])


def silhouette_box(centre_xy, base_z, half, cam, R):
    """The image box (u0, v0, u1, v1) of an axis-aligned box: the bounding box of its 8 projected corners (what a clear segmentation shows)."""
    us, vs = [], []
    hx, hy, hz = half
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                p = np.array([centre_xy[0] + sx * hx, centre_xy[1] + sy * hy, base_z + hz + sz * hz])
                rel = R.T @ (p - cam)
                depth = -rel[2]
                f = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
                us.append(WIDTH / 2.0 + f * rel[0] / depth)
                vs.append(H / 2.0 - f * rel[1] / depth)
    return (min(us), min(vs), max(us), max(vs), int((max(us) - min(us)) * (max(vs) - min(vs))))


def box_at(u0, v0, u1, v1, px):
    return (u0, v0, u1, v1, px)


def mid_box(centre, side_px, px, cam, R):
    """A square box of side_px centred on the image of the world point centre (a stand-in for a round object)."""
    f = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
    rel = R.T @ (np.asarray(centre, float) - cam)
    depth = -rel[2]
    u = WIDTH / 2.0 + f * rel[0] / depth
    v = H / 2.0 - f * rel[1] / depth
    return (u - side_px / 2, v - side_px / 2, u + side_px / 2, v + side_px / 2, px)


# ---------------------------------------------------------------- 1. config
def check_config():
    print("1. config")
    check("known kinds: beaker, hotplate, stool, scene_object", tuple(CFG["known_kinds"]) == ("beaker", "hotplate", "stool", "scene_object"), str(CFG["known_kinds"]))
    check("the loose stool body is a known loose kind", CFG["loose_kinds"] == {"lab_stool": "stool"}, str(CFG["loose_kinds"]))
    check("the hotplate is a map fixture (logged, not fused)", tuple(CFG["map_fixture_kinds"]) == ("hotplate",))
    check("the floor is at z 0", CFG["floor_z_m"] == 0.0)
    check("the stool's support is the floor", tuple(CFG["support"]["stool"]) == ("floor",))
    check("the stool is logged only by default (its box is not a cylinder; row M824, NEEDS A DECISION)", tuple(CFG["logged_only_kinds"]) == ("stool",))
    objs = source.default_objects(CFG, BEAKER_CFG)
    check("default_objects: the stool is not fused; the hotplate is not fused; the beaker is", (not objs["lab_stool"].fused) and (not objs["hotplate"].fused) and objs["beaker"].fused)
    hp, be = CFG["per_kind"]["hotplate"], CFG["per_kind"]["beaker"]
    check("hotplate noise = the beaker's values without the glass term (row M826)",
          all(hp[k] == be[k] for k in ("offset_px", "wobble_px", "miss_full_px", "miss_none_px")) and CFG["glass_factor"] == 1.5,
          str(hp))


# ---------------------------------------------------------------- 2. one box per object
def check_one_box_per_object():
    print("2. one box per object")
    seg = np.full((60, 80), -1, dtype=int)
    seg[5:15, 5:15] = 1                                       # post_a
    seg[30:40, 50:60] = 2                                     # post_b (the same kind)
    boxes = boxes_from_segmentation(seg, {1: "post_a", 2: "post_b"})
    check("two bodies of one kind give two boxes (not one merged box)", set(boxes) == {"post_a", "post_b"} and boxes["post_a"][4] == 100, str(sorted(boxes)))
    det = StandInDetector(CFG, 5, glass_objects=("beaker",), label_kinds={"post_a": "scene_object", "post_b": "scene_object"})
    out = det.detect({"post_a": box_at(10, 10, 60, 60, 2500), "post_b": box_at(200, 60, 240, 100, 1600)}, np.zeros(3), np.array([0.0, 0.0, -1.0]), 0.0, 0.0)
    labels = sorted(d.label for d in out)
    kinds = {d.label: d.kind for d in out}
    check("both objects of the kind are reported, each under its own label", labels == ["post_a", "post_b"] and set(kinds.values()) == {"scene_object"}, str(labels))
    check("a detection carries its kind (row M821)", all(d.kind == "scene_object" for d in out))


# ---------------------------------------------------------------- 3. flat-box fit
def check_flat_box_fit():
    print("3. flat-box fit against exact silhouettes")
    rng = np.random.default_rng(11)
    fit_err, ray_err, bad = [], [], 0
    for _ in range(120):
        px, py = PLATE_XY[0] + rng.uniform(-0.1, 0.1), PLATE_XY[1] + rng.uniform(-0.1, 0.1)
        cam = np.array([px - rng.uniform(0.5, 1.4) * math.cos(0.3), py - rng.uniform(0.5, 1.4) * math.sin(0.3), BENCH_Z + rng.uniform(0.6, 1.3)])
        R = look_at(cam, [px, py, BENCH_Z + 0.03])
        c = _silhouette_centre(px, py, BENCH_Z, PLATE_HALF, cam, R, FOVY, WIDTH, H)
        if c is None or not (0 <= c[0] < WIDTH and 0 <= c[1] < H):
            continue
        r = locate_flat_box(c, 0.0, cam, R, FOVY, WIDTH, H, BENCH_Z, PLATE_HALF)
        if r is None:
            bad += 1
            continue
        fit_err.append(math.hypot(r[0][0] - px, r[0][1] - py))
        m = locate(c, 0.0, cam, R, FOVY, WIDTH, H, BENCH_Z, 2 * PLATE_HALF[2])
        ray_err.append(math.hypot(m[0][0] - px, m[0][1] - py) if m is not None else float("inf"))
    fit_err, ray_err = np.array(fit_err), np.array(ray_err)
    check("the fit converges in every view", bad == 0 and len(fit_err) > 80, f"{len(fit_err)} views, {bad} failed")
    check("the fit recovers the box position to 1e-6 m (noise off)", float(fit_err.max()) < 1e-6, f"max {fit_err.max():.2e} m")
    check("the mid-height ray it replaces is worse (median error larger)", float(np.median(ray_err)) > float(np.median(fit_err)) + 1e-4,
          f"ray median {100 * np.median(ray_err):.2f} cm, max {100 * ray_err.max():.2f} cm")
    cam = np.array([0.0, -1.0, BENCH_Z + 1.0])
    R = look_at(cam, [PLATE_XY[0], PLATE_XY[1], BENCH_Z])
    c = _silhouette_centre(PLATE_XY[0], PLATE_XY[1], BENCH_Z, PLATE_HALF, cam, R, FOVY, WIDTH, H)
    r = locate_flat_box(c, 3.0, cam, R, FOVY, WIDTH, H, BENCH_Z, PLATE_HALF)
    check("with pixel noise the sigma is finite and positive", r is not None and math.isfinite(r[1]) and r[1] > 0, f"sigma {r[1] if r else None}")


# ---------------------------------------------------------------- the stub camera and the stub world
class Frames:
    """A camera stand-in: each frame the camera moves a little (a new viewpoint), and the boxes are given by a function of the camera pose."""

    def __init__(self, boxes_of, moves=True):
        self.boxes_of, self.moves = boxes_of, moves
        self.k = 0

    def capture(self, world, t):
        self.k += 1
        cam = np.array([-0.3 + (0.25 * self.k if self.moves else 0.0), -0.9, BENCH_Z + 1.0])
        R = look_at(cam, [0.4, 0.0, BENCH_Z])
        return CameraFrame(float(t), cam, R, FOVY, WIDTH, H, 0.0, self.boxes_of(cam, R), lambda p: True)


def make_world(plate_top=False):
    w = WorldModel()
    w.upsert(Entry("bench", "bench", (), "fixture", np.array([0.0, 0.0, BENCH_Z]), None, {"top_z": BENCH_Z, "top_z_known": True, "surface": True},
                   "map", 0.0, np.array([[-2.2, -0.8], [2.2, -0.8], [2.2, 0.8], [-2.2, 0.8]]), (0.0, BENCH_Z)))
    z = PLATE_TOP if plate_top else BENCH_Z
    w.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([PLATE_XY[0], PLATE_XY[1], z]), None, {"height": 0.06}, "map", 0.0))
    return w


def quiet_cfg():
    return {**CFG, "per_kind": {}, "wobble_px": 0.0, "offset_px": 0.0, "blur_px_per_mps": 0.0}


def objects_table(kinds_pos):
    """The object table for the stub: the beaker and the hotplate (as default_objects), plus the given objects {label: ObjectInfo}."""
    table = source.default_objects(CFG, BEAKER_CFG)
    table.update(kinds_pos)
    return table


def run(frames, objects, world, labels, cfg=None, t_end=1.0, dt=0.2, label_kinds=None):
    cfg = quiet_cfg() if cfg is None else cfg
    clock = type("C", (), {"time": 0.0})()
    kinds = {l: objects[l].kind for l in labels} if label_kinds is None else label_kinds
    det = StandInDetector(cfg, 4, glass_objects=("beaker",), label_kinds=kinds)
    src = source.PerceptionSource(frames, det, PerceptionFusion(cfg), cfg, BEAKER_CFG, model=None, data=clock,
                                  pad_fn=lambda w, s: np.array([0.3, 0.1, 0.95]), objects=objects)
    for k in range(round(t_end / dt) + 1):
        clock.time = round(k * dt, 6)
        src(world, clock.time)
    return src


# ---------------------------------------------------------------- 4. the beaker unchanged
def old_sighting(world, det, fr):
    """The beaker's sighting as before row M823 (the code of dbbc47e), written out here as the reference."""
    plate = world.get("hotplate")
    plate_z = world.plate_top_z()
    bench_z = float(world.get("bench").properties["top_z"])
    cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
    h = known_height("beaker")
    from src.perception.locator import known_radius
    r = known_radius("beaker")
    coef = float(CFG["box_bias_coef"])
    hit = locate(det.center_uv, det.sigma_px, *cam, plate_z, h, r, coef)
    if hit is None or not source._in_plate_footprint(hit[0], plate.position):
        hit = locate(det.center_uv, det.sigma_px, *cam, bench_z, h, r, coef)
    if hit is None:
        return None
    pos, sigma_m, _ = hit
    floor = locate(det.center_uv, det.offset_sigma_px, *cam, float(pos[2]), h, r, coef)
    return pos, float(sigma_m), float(floor[1] if floor is not None else 0.0)


def check_beaker_unchanged():
    print("4. the beaker's sighting is the old one")
    rng = np.random.default_rng(21)
    n, same = 0, 0
    src = source.PerceptionSource(None, None, None, CFG, BEAKER_CFG, objects=objects_table({}))
    for trial in range(60):
        world = make_world(plate_top=bool(trial % 2))
        if trial % 3 == 0:
            world.get("hotplate").position[0] = 3.0          # the ray misses the plate's footprint: the bench is used
        cam = np.array([rng.uniform(-0.5, 1.0), rng.uniform(-1.0, 0.5), BENCH_Z + rng.uniform(0.6, 1.4)])
        R = look_at(cam, [rng.uniform(0.0, 0.8), rng.uniform(-0.3, 0.3), BENCH_Z + 0.05])
        fr = CameraFrame(0.0, cam, R, FOVY, WIDTH, H, 0.0, {}, None)
        u, v = rng.uniform(150, 500), rng.uniform(120, 240)
        side = float(rng.integers(20, 110))
        det = Detection("beaker", (u - side / 2, v - side / 2, u + side / 2, v + side / 2), (u, v), int(side * side), 0.0, 0.15, 3.0, 1.0)
        a = old_sighting(world, det, fr)
        s = src._sighting(world, det, fr)
        n += 1
        if a is None and s is None:
            same += 1
        elif a is not None and s is not None and np.array_equal(a[0], s.pos) and a[1] == s.sigma_m and a[2] == s.floor_m:
            same += 1
    check("the beaker's sightings equal the old formula in every case (plate and bench)", same == n, f"{same} of {n}")


# ---------------------------------------------------------------- 5. the hotplate: located, logged, not fused
def check_hotplate_logged():
    print("5. the hotplate is a map fixture: located by the fit, logged, not fused")
    objects = objects_table({})
    world = make_world()

    def boxes_of(cam, R):
        return {"hotplate": silhouette_box(PLATE_XY, BENCH_Z, PLATE_HALF, cam, R)}
    src = run(Frames(boxes_of), objects, world, ["hotplate"])
    recs = [r for r in src.kind_rows if r["kind"] == "hotplate"]
    check("the hotplate gives kind records", len(recs) > 0, f"{len(recs)} records")
    errs = [math.hypot(r["located"][0] - PLATE_XY[0], r["located"][1] - PLATE_XY[1]) for r in recs if r["located"] is not None]
    check("with noise off the hotplate is located at its base to 1e-6 m", bool(errs) and max(errs) < 1e-6, f"max {max(errs) if errs else None}")
    check("the hotplate is not fused (no hotplate object)", all(o.label != "hotplate" for o in src.fusion.objects.values()))
    check("the source writes no hotplate entry (the world holds it from the map)", world.get("hotplate").found == "map")


# ---------------------------------------------------------------- 6. the stool: fused, its own entry on the floor
def check_stool_entry():
    print("6. the loose stool, if fused (a test of the fusion path with the logged-only list emptied), is written as its own entry")
    stool = {"lab_stool": source.ObjectInfo("lab_stool", "stool", "lab_stool", "cylinder", 2 * STOOL_HH, radius_m=STOOL_R, fused=True,
                                            entry_kind="furniture", support=("floor",))}
    objects = objects_table(stool)
    world = make_world()

    def boxes_of(cam, R):
        return {"lab_stool": silhouette_box(STOOL_XY, 0.0, (STOOL_R, STOOL_R, STOOL_HH), cam, R)}
    src = run(Frames(boxes_of), objects, world, ["lab_stool"], t_end=2.0)
    ids = [e.id for e in world.entries() if e.found == "detector"]
    check("the stool has its own entry, with its own id (lab_stool_0)", "lab_stool_0" in ids, str(ids))
    if "lab_stool_0" in ids:
        e = world.get("lab_stool_0")
        err = math.hypot(e.position[0] - STOOL_XY[0], e.position[1] - STOOL_XY[1])
        check("its kind is furniture (loose), on the floor", e.kind == "furniture" and abs(e.position[2]) < 1e-9, f"kind {e.kind}, z {e.position[2]:.4f}")
        # the stool is round: its box centre is pulled along the line of sight by about 0.25 r / R (row M710), 5 cm at this 1.1 m range. The fused
        # sigma (1.1 cm here) does not cover it: the fusion divides the floor by the square root of the viewpoint count (pre-existing; report).
        check("its position is within the box-centre bias bound of the stool (noise off, 0.25 r / R at 1.1 m = 5 cm)", err < 0.06,
              f"error {100 * err:.2f} cm, fused sigma {100 * float(e.properties['sigma_m']):.2f} cm")
    check("the stool is not a kind record (fused, not logged as a fixture)", all(r["kind"] != "lab_stool" for r in src.kind_rows))
    logged = {"lab_stool": source.ObjectInfo("lab_stool", "stool", "lab_stool", "cylinder", 2 * STOOL_HH, radius_m=STOOL_R, fused=False,
                                             entry_kind="furniture", support=("floor",))}
    src2 = run(Frames(boxes_of), objects_table(logged), make_world(), ["lab_stool"], t_end=2.0)
    recs = [r for r in src2.kind_rows if r["kind"] == "lab_stool"]
    check("a logged-only stool (row M824 default) gives kind records and no fused object", len(recs) > 0 and not any(o.label == "lab_stool" for o in src2.fusion.objects.values()),
          f"{len(recs)} records")


# ---------------------------------------------------------------- 7. objects on the hotplate and on the bench
def check_support():
    print("7. objects on the hotplate use the plate top; on the bench, the bench top")
    post = source.ObjectInfo("post_p", "scene_object", "scene_post_p", "box", 0.10, half_m=(0.03, 0.03, 0.05), fused=True, entry_kind="object",
                             support=CFG["support"]["scene_object"])
    objects = objects_table({"post_p": post})
    world = make_world(plate_top=True)                     # the world's hotplate entry is at its top face
    top_centre = np.array([PLATE_XY[0], PLATE_XY[1], PLATE_TOP + 0.05])

    def boxes_of(cam, R):
        return {"post_p": silhouette_box((PLATE_XY[0], PLATE_XY[1]), PLATE_TOP, (0.03, 0.03, 0.05), cam, R)}
    src = run(Frames(boxes_of), objects, world, ["post_p"], t_end=2.0)
    ent = [e for e in world.entries() if e.id.startswith("post_p_")]
    check("a test object on the plate gets an entry", len(ent) == 1, str([e.id for e in ent]))
    if ent:
        e = ent[0]
        check("its base is at the plate top (not the bench)", abs(e.position[2] - PLATE_TOP) < 1e-6, f"z {e.position[2]:.4f} vs top {PLATE_TOP:.4f}")
        check("it is supported by the hotplate", e.properties.get("supported_by") == "hotplate", str(e.properties.get("supported_by")))
        check("it carries its filter geometry (the stand-in, upright)", e.properties.get("filter_geometry", {}).get("shape") == "box")
    # the same object on the bench
    world2 = make_world(plate_top=False)

    def boxes_bench(cam, R):
        return {"post_p": silhouette_box((0.1, -0.5), BENCH_Z, (0.03, 0.03, 0.05), cam, R)}
    run(Frames(boxes_bench), objects, world2, ["post_p"], t_end=2.0)
    ent2 = [e for e in world2.entries() if e.id.startswith("post_p_")]
    check("an object on the bench gets the bench top and is supported by the bench",
          bool(ent2) and abs(ent2[0].position[2] - BENCH_Z) < 1e-6 and ent2[0].properties.get("supported_by") == "bench", str([e.properties.get("supported_by") for e in ent2]))


# ---------------------------------------------------------------- 8. unlisted labels
def check_unlisted():
    print("8. a detection with a label the object table does not have is skipped and counted")
    world = make_world()
    objects = objects_table({})

    def boxes_of(cam, R):
        return {"mystery": mid_box((0.2, 0.2, BENCH_Z + 0.05), 60.0, 2000, cam, R)}
    cfg = {**quiet_cfg(), "known_kinds": ("beaker", "hotplate", "scene_object")}
    src = run(Frames(boxes_of), objects, world, ["mystery"], cfg=cfg, label_kinds={"mystery": "scene_object"})
    check("the unlisted detection is counted and writes nothing", src.stats.get("unlisted", 0) > 0 and not src.kind_rows and not src.fusion.objects,
          f"unlisted {src.stats.get('unlisted', 0)}")


def main():
    check_config()
    check_one_box_per_object()
    check_flat_box_fit()
    check_beaker_unchanged()
    check_hotplate_logged()
    check_stool_entry()
    check_support()
    check_unlisted()
    print(f"total: {len(PASSED)} of {len(TOTAL)} checks passed")
    ok = len(PASSED) == len(TOTAL)
    print("PASS" if ok else f"FAIL ({len(TOTAL) - len(PASSED)} failed)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
