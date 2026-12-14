"""Trace of the occlusion render's segmentation ids (item 1c, step 1, Dec 14 run): where the extra geoms and the unlisted pixel ids come from.

Background (docs/reports/20261213_2236_transit_crash.md, docs/reports/20261214_0221_segfix_counts.md): in the transit scene the occlusion meter's occluder model
has 295 geoms, but MuJoCo's classic renderer sizes its segmentation table from the scene list (scene.ngeom + 1 = 258). A pixel carries raw id 282, which the scene
list does not hold, and the table lookup crashes. This script reproduces the crash stance, does the same segmentation pass by hand (no table, so nothing crashes),
and reports three things:
  1. the model's geoms, grouped by body: how many the render's scene list holds, and why the others are left out (alpha 0, group 3 and up, or other);
  2. the raw ids the scene list does not hold (the "unlisted" pixels): their count, the listed ids next to them, whether a pixel is a per-channel blend of two
     neighbouring listed ids (anti-aliasing), and which model geom the id would name if it were geom id + 1;
  3. the same pass with the model's multisampling switched off (model.vis.quality.offsamples = 0): does the unlisted count change.
Read-only: changes nothing in src/ or config. Writes one JSON (--out) and prints markdown tables.

Usage (one simulator job, through the budget wrapper):
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/p1c/segid_trace_<stamp>.log python experiments/segid_trace.py --out data/logs/p1c/segid_trace_<stamp>.json
"""

import argparse
import copy
import json
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import segfix_counts_study as S  # noqa: E402  (load_scene and transit_post: the occluder model the full check builds, carry post included)
from src.head import posed_data  # noqa: E402
from src.stance_checks import StanceChecks  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

# The crash stance: the exact values captured by the transit run (transit_calls_20261214_000023.json, status "crash", IndexError 282 vs 258).
CRASH_STANCE = (1.1478533427043542, 0.9994655200000928, -2.4781872869647246, 0.20277231732376877)
CAMERA = "eagle_cam"
WIDTH, HEIGHT = 640, 480                  # overwritten below from the camera spec, as the meter does


def raw_pass(model, data, offsamples=None):
    """The classic renderer's segmentation pass, by hand: returns the raw ids (H, W), the scene's geom entries (segid, objid, objtype), and the scene's ngeom.

    The scene is built as OcclusionMeter builds it (update_scene at the posed data, eagle camera). offsamples, if given, is the multisampling count the renderer's
    context is made with (the model's setting is restored afterwards).
    """
    orig = int(model.vis.quality.offsamples)
    if offsamples is not None:
        model.vis.quality.offsamples = offsamples
    try:
        r = mujoco.Renderer(model, HEIGHT, WIDTH)
    finally:
        model.vis.quality.offsamples = orig
    try:
        r.enable_segmentation_rendering()
        r.update_scene(posed_data(model, data), camera=CAMERA)
        scn = r._scene
        scn.flags[mujoco.mjtRndFlag.mjRND_SEGMENT] = True
        scn.flags[mujoco.mjtRndFlag.mjRND_IDCOLOR] = True
        mujoco.mjr_render(r._rect, scn, r._mjr_context)
        img = np.empty((HEIGHT, WIDTH, 3), np.uint8)
        mujoco.mjr_readPixels(img, None, r._rect, r._mjr_context)
        img = np.flipud(img).astype(np.int64)
        raw = img[:, :, 0] + 256 * img[:, :, 1] + 65536 * img[:, :, 2]
        entries = [(int(scn.geoms[i].segid), int(scn.geoms[i].objid), int(scn.geoms[i].objtype)) for i in range(scn.ngeom)]
        return raw, entries, int(scn.ngeom)
    finally:
        r.close()


def body_of(m, g):
    return m.body(int(m.geom_bodyid[g])).name


def family(body):
    """A body's family for the summary: the name without a trailing _<number> (so task_beaker_wall_3 and the like group together)."""
    return re.sub(r"_\d+$", "", body)


def is_blend(c, pair):
    """True if colour c lies, channel by channel, between the two colours of pair (tolerance 1 for rounding)."""
    a, b = pair
    lo, hi = np.minimum(a, b) - 1, np.maximum(a, b) + 1
    return bool(np.all(c >= lo) and np.all(c <= hi))


def analyse(m, raw, entries, ngeom_scene):
    """The scene list, the model geom table and the unlisted pixels of one render."""
    listed = {}                                                    # raw id -> model geom id, for the scene's geom entries
    scene_objs = set()
    types_in_scene = Counter()
    for segid, objid, objtype in entries:
        types_in_scene[objtype] += 1
        if segid == -1:
            continue
        if objtype == int(mujoco.mjtObj.mjOBJ_GEOM):
            listed[segid + 1] = objid
            scene_objs.add(objid)
    keys = np.array(sorted(listed), dtype=np.int64)
    top = int(raw.max())
    lut = np.full(top + 1, -1, np.int64)
    for k, g in listed.items():
        lut[k] = g
    raw_c = np.clip(raw, 0, top)
    gid = np.where(raw > 0, lut[raw_c], -1)                        # model geom per pixel, -1 for background and unlisted ids
    unlisted = (raw > 0) & (gid == -1)
    px = np.bincount(gid[gid >= 0], minlength=m.ngeom)

    # 1. the model's geoms: why each is or is not in the scene list
    geoms = []
    for g in range(m.ngeom):
        alpha, grp = float(m.geom_rgba[g, 3]), int(m.geom_group[g])
        if g in scene_objs:
            why = "in scene"
        elif alpha == 0.0:
            why = "alpha 0"
        elif grp >= 3:
            why = "group >= 3"
        else:
            why = "other"
        geoms.append({"id": g, "name": m.geom(g).name, "body": body_of(m, g), "group": grp, "alpha": alpha,
                      "contype": int(m.geom_contype[g]), "conaffinity": int(m.geom_conaffinity[g]), "why_absent": why, "px": int(px[g])})

    # 2. the unlisted pixels
    ys, xs = np.nonzero(unlisted)
    vals = raw[ys, xs]
    listed_set = set(listed)
    neigh = {"listed_neighbours": 0, "boundary_2plus": 0, "blend_of_two_neighbours": 0}
    samples = []
    nb_geoms = Counter()
    for y, x, v in zip(ys, xs, vals):
        ids = set()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                yy, xx = y + dy, x + dx
                if (dy or dx) and 0 <= yy < HEIGHT and 0 <= xx < WIDTH and int(raw[yy, xx]) in listed_set:
                    ids.add(int(raw[yy, xx]))
        if ids:
            neigh["listed_neighbours"] += 1
        if len(ids) >= 2:
            neigh["boundary_2plus"] += 1
        c = np.array([v % 256, (v // 256) % 256, v // 65536], float)
        pairs = [(np.array([k % 256, (k // 256) % 256, k // 65536], float), np.array([j % 256, (j // 256) % 256, j // 65536], float))
                 for k in ids for j in ids if k < j]
        if any(is_blend(c, p) for p in pairs):
            neigh["blend_of_two_neighbours"] += 1
        for k in ids:
            nb_geoms[listed[k]] += 1
        if len(samples) < 12:
            samples.append({"px": [int(y), int(x)], "raw": int(v), "rgb": [int(v % 256), int((v // 256) % 256), int(v // 65536)],
                            "listed_neighbour_raws": sorted(ids), "neighbour_geoms": [m.geom(listed[k]).name for k in sorted(ids)],
                            "id_minus_1_geom": (m.geom(int(v) - 1).name if 0 <= int(v) - 1 < m.ngeom else None)})
    vc = Counter(int(v) for v in vals)
    minus1 = Counter()
    for v in vc:
        g = v - 1
        minus1["not a model geom" if not (0 <= g < m.ngeom) else ("in scene" if g in scene_objs else m.geom(g).name)] += vc[v]
    unl = {"count": int(unlisted.sum()), "distinct_raw": len(vc), "raw_values": sorted(vc.items(), key=lambda t: -t[1])[:20],
           "max_raw": int(raw.max()), "table_len": int(ngeom_scene + 1), "bbox_yx": ([int(ys.min()), int(ys.max()), int(xs.min()), int(xs.max())] if len(ys) else None),
           "neighbour_test": neigh, "id_minus_1_geom_names": dict(minus1), "neighbour_geoms_hit": {m.geom(g).name: n for g, n in nb_geoms.most_common(12)}, "samples": samples}
    return {"geoms": geoms, "scene_entries": len(entries), "scene_geoms": len(scene_objs), "scene_types": {int(k): v for k, v in types_in_scene.items()},
            "ngeom_scene": ngeom_scene, "unlisted": unl}


def print_tables(res, title):
    geoms = res["geoms"]
    print(f"\n### {title}\n")
    print(f"model ngeom {len(geoms)}; scene entries {res['scene_entries']} (geoms {res['scene_geoms']}, object types {res['scene_types']}); "
          f"renderer table {res['ngeom_scene'] + 1}; unlisted pixels {res['unlisted']['count']} ({res['unlisted']['distinct_raw']} distinct ids), max raw {res['unlisted']['max_raw']}")
    why = Counter(g["why_absent"] for g in geoms)
    print(f"\nabsent from scene: {dict(why)}")
    print("\nby body (geoms, in scene, absent by reason, rendered px):\n")
    print("| body | geoms | in scene | alpha 0 | group>=3 | other | px |")
    print("|---|---|---|---|---|---|---|")
    bodies = defaultdict(list)
    for g in geoms:
        bodies[g["body"]].append(g)
    for b, gs in sorted(bodies.items(), key=lambda t: min(x["id"] for x in t[1])):
        c = Counter(x["why_absent"] for x in gs)
        print(f"| {b} | {len(gs)} | {c['in scene']} | {c['alpha 0']} | {c['group >= 3']} | {c['other']} | {sum(x['px'] for x in gs)} |")
    absent = [g for g in geoms if g["why_absent"] != "in scene"]
    print(f"\nabsent geoms ({len(absent)}): id, name, body, alpha, group, reason")
    for g in absent:
        print(f"  {g['id']}  {g['name']}  {g['body']}  alpha {g['alpha']:.2f}  group {g['group']}  {g['why_absent']}")
    u = res["unlisted"]
    print(f"\nunlisted: count {u['count']}, bbox (y0,y1,x0,x1) {u['bbox_yx']}, neighbour test {u['neighbour_test']}")
    print(f"raw values (value, pixels): {u['raw_values']}")
    print(f"id-1 names: {u['id_minus_1_geom_names']}")
    print(f"neighbour geoms hit: {u['neighbour_geoms_hit']}")
    for s in u["samples"][:6]:
        print(f"  sample {s}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    global HEIGHT, WIDTH
    spec = next(c for c in S.CAMERA_SPECS if c["name"] == CAMERA)
    WIDTH, HEIGHT = spec["resolution"]

    cfg = copy.deepcopy(TASK_CFG)
    m, d = S.load_scene(cfg, S.transit_post(), reduced=False)
    slots = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("fc_slot")]
    base_z = float(robot_geometry(m)["base_z"])
    chk = StanceChecks(m, d, base_z, occluders="all", extra_geoms=slots)
    chk.place(CRASH_STANCE)
    mujoco.mj_forward(m, chk.d)
    data = chk.d
    print(f"model ngeom {m.ngeom}, camera {CAMERA} {WIDTH}x{HEIGHT}, multisampling (model setting) {int(m.vis.quality.offsamples)}, slots {len(slots)}")

    out = {"crash_stance": CRASH_STANCE, "multisampling_model": int(m.vis.quality.offsamples), "slots": len(slots)}
    raw, entries, ng = raw_pass(m, data)
    res = analyse(m, raw, entries, ng)
    out["default"] = res
    print_tables(res, "default render (model multisampling setting)")

    raw0, entries0, ng0 = raw_pass(m, data, offsamples=0)
    res0 = analyse(m, raw0, entries0, ng0)
    out["offsamples0"] = res0
    print_tables(res0, "render with multisampling off (offsamples 0)")

    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    tmp = Path(args.out).with_suffix(".tmp.json")
    tmp.write_text(json.dumps(out, indent=1, default=str))
    tmp.replace(Path(args.out))
    print(f"\nwrote {args.out}")


if __name__ == "__main__":
    main()
