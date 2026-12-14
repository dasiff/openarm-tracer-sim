"""Segmentation-fix study (task F10): what the occlusion meter counts under today's render, under fix A and under fix B.

Background: src/stance_checks.OcclusionMeter reads MuJoCo's classic Renderer segmentation. The renderer maps the raw pixel id through a table sized scene.ngeom + 1.
In the carry-post scene the occluder model (full check: 289 geoms + 6 object slots = 295) produced a raw id 282 that the scene list does not hold, so the lookup crashed.

Fix A (decode here): render the same scene as the classic Renderer does (mjr_render, mjr_readPixels), decode the raw id (R + 256 G + 65536 B), and map it through the
    scene's own geom list (segid + 1 -> model geom id, object type geom), with the table sized from the data. An id the scene list does not hold counts as nothing.
    Nothing else changes: the same target and arm counts, the same free render.
Fix B (reduced occluder model): build the occluder model without the object slots (fc_slot_*) and without the hidden geoms (alpha 0, or group 3 and up), so every id a
    render can produce is inside the table. Today's decoding, but on the reduced model. Counts can change through the model's extent (the depth buffer), as the
    OcclusionMeter docstring notes.

Two scenes are measured with the same numbers (_count outputs: target pixel counts with and without the robot, arm_px, hand_px, pixels; the occlusion verdict):
    transit   the carry-post scene of experiments/transit_clearance_test.py (default layout + carry post), at the stances the transit run's occlusion render was asked for
              (captured by --capture-transit, which runs that test unchanged and logs every occlusion render call with its outcome);
    layouts   the 30 layouts (data/layouts30/layouts30_seed20261203.json), at every stance the full check was run on (candidates with a full_check record in
              ~/runs/layouts30/layout_XX/search/candidates_list.json). The occlusion verdict is taken only where the view margin passes, as in the check.

Usage (one simulator job each; see docs/progress.md for the runs):
    python experiments/segfix_counts_study.py --capture-transit <out.json>
    python experiments/segfix_counts_study.py --scene transit --stances <captured.json> --out <out.json>
    python experiments/segfix_counts_study.py --scene layouts --out <out.json> [--layouts 0,1,...] [--max-per-layout N]
Output: one JSON with every row (stance, variant, counts or crash text, verdict) and the summary written by summarise().
"""

import argparse
import contextlib
import copy
import json
import sys
import time
from pathlib import Path

import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

from src import stance_checks as SC  # noqa: E402
from src.full_check import add_object_slots  # noqa: E402
from src.head import posed_data  # noqa: E402
from src.robot_specs import CAMERA_SPECS  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.stance_checks import OcclusionMeter, StanceChecks, occlusion_ok  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import STANCE_REQUIREMENTS, TASK_CFG  # noqa: E402

SLOTS = 6                                        # FULLCHECK_CFG object_slots (src/task_config.py, row M147): the full check's slot count
VIEW_LIMIT = STANCE_REQUIREMENTS["view_min_margin"]
OCC_LIMITS = STANCE_REQUIREMENTS["occlusion_max_hidden"]
POST = {"name": "carry_post", "radius": 0.03, "height": 0.24}   # the transit test's post (its xy is set in transit_post())


def transit_post():
    """The transit test's carry post, exactly as experiments/transit_clearance_test.py places it (6 cm off the straight carry line)."""
    beaker_xy, hp_xy = np.array(TASK_CFG["beaker_xy"], float), np.array(TASK_CFG["hotplate_xy"], float)
    mid = (beaker_xy + hp_xy) / 2
    perp = np.array([-(hp_xy - beaker_xy)[1], (hp_xy - beaker_xy)[0]]) / np.linalg.norm(hp_xy - beaker_xy)
    p = mid + 0.06 * perp
    return {**POST, "xy": (float(p[0]), float(p[1]))}


def reduce_hook(spec):
    """Fix B: removes the geoms that can never be drawn in the scene (alpha 0, or group 3 and up), and the contact pairs that name them."""
    gone = set()
    for g in list(spec.geoms):
        if float(g.rgba[3]) == 0.0 or int(g.group) >= 3:
            gone.add(g.name)
            spec.delete(g)
    for pr in list(spec.pairs):
        if getattr(pr, "geomname1", "") in gone or getattr(pr, "geomname2", "") in gone:
            spec.delete(pr)


def load_scene(cfg, post, reduced):
    """The occluder model the full check builds (same hooks and order as FullCheck.__init__), or fix B's reduced copy of it. Returns (model, data): the
    data holds the objects at the layout's poses (the checks start from it, as the full check starts from the scene's objects)."""
    from sampler_scene import post_hook  # the transit test's post hook (as posts_scene appends it to FullCheck's hooks: after the slots)
    hooks = [reduce_hook] if reduced else [lambda spec: add_object_slots(spec, SLOTS)]
    if post:
        hooks.append(post_hook([post]))
    sim = load_task(cfg, cameras=True, extra_hooks=hooks)
    return sim.model, sim.data


class DecodedMeter(OcclusionMeter):
    """Fix A: the OcclusionMeter counts with the raw segmentation decoded here and mapped through the scene's own geom list."""

    def _count(self, key, data):
        r = self._renderer(key)
        r.update_scene(posed_data(self.model, data), camera=self.camera)
        scn = r._scene
        scn.flags[mujoco.mjtRndFlag.mjRND_SEGMENT] = True
        scn.flags[mujoco.mjtRndFlag.mjRND_IDCOLOR] = True
        mujoco.mjr_render(r._rect, scn, r._mjr_context)
        img = np.empty((self.height, self.width, 3), np.uint8)
        mujoco.mjr_readPixels(img, None, r._rect, r._mjr_context)
        img = np.flipud(img)
        raw = img[:, :, 0].astype(np.int64) + img[:, :, 1].astype(np.int64) * 256 + img[:, :, 2].astype(np.int64) * 65536
        ng = scn.ngeom
        top = max(ng + 1, int(raw.max()) + 1)
        obj = np.full(top, -1, np.int64)
        typ = np.full(top, -1, np.int64)
        for i in range(ng):
            g = scn.geoms[i]
            if g.segid != -1:
                obj[int(g.segid) + 1], typ[int(g.segid) + 1] = int(g.objid), int(g.objtype)
        ids, types_ = obj[raw], typ[raw]
        is_geom = types_ == int(mujoco.mjtObj.mjOBJ_GEOM)
        geom_body = np.asarray(self.model.geom_bodyid)
        gids = np.where(is_geom, ids, 0)
        out = {name: int((is_geom & np.isin(gids, np.nonzero(geom_body == b)[0])).sum()) for name, b in self.targets.items()}
        if key == "scene":
            arm, hand = is_geom & np.isin(gids, self.arm_geoms), is_geom & np.isin(gids, self.hand_geoms)
            out["arm_px"], out["hand_px"], out["_pixels"] = int(arm.sum()), int(hand.sum()), int(ids.size)
            out["_unlisted"] = int(((raw > 0) & (obj[raw] == -1)).sum())     # pixels whose raw id the scene list does not hold (not counted)
            out["_max_raw"], out["_table"] = int(raw.max()), int(top)
        return out


def counts_row(meter, data):
    """The _count outputs of one meter at the placed state: with and without the robot, plus the verdict fields."""
    with_r = meter._count("scene", data)
    free = meter._count("free", data)
    row = {"beaker_px": with_r["beaker"], "beaker_px_free": free["beaker"], "hotplate_px": with_r["hotplate"], "hotplate_px_free": free["hotplate"],
           "arm_px": with_r["arm_px"], "hand_px": with_r["hand_px"], "pixels": with_r["_pixels"]}
    hidden = {f"{n}_hidden_frac": 1.0 - row[f"{n}_px"] / max(row[f"{n}_px_free"], 1) for n in ("beaker", "hotplate")}
    row.update(hidden)
    if "_unlisted" in with_r:
        row["unlisted_px"], row["max_raw"], row["table_len"] = with_r["_unlisted"], with_r["_max_raw"], with_r["_table"]
    row["verdict"] = "pass" if occlusion_ok(hidden, OCC_LIMITS) else "fail"
    return row


def measure_variants(stance, chk_full, meters_full, chk_b, meter_b):
    """The three variants at one stance: today (the OcclusionMeter), fix A (DecodedMeter) on the full model, fix B (OcclusionMeter on the reduced model)."""
    out = {}
    view = chk_full.view_margin(stance)
    out["view_margin"] = float(view["margin"])
    chk_full.place(stance)
    mujoco.mj_forward(chk_full.model, chk_full.d)
    for name, meter in meters_full.items():
        try:
            out[name] = dict(status="ok", **counts_row(meter, chk_full.d))
        except Exception as e:                                       # a crash is a result here, recorded with its text
            out[name] = {"status": "crash", "error": f"{type(e).__name__}: {str(e)[:160]}"}
    chk_b.place(stance)
    mujoco.mj_forward(chk_b.model, chk_b.d)
    try:
        out["B"] = dict(status="ok", **counts_row(meter_b, chk_b.d))
    except Exception as e:
        out["B"] = {"status": "crash", "error": f"{type(e).__name__}: {str(e)[:160]}"}
    return out


def run_scene(cfg, post, stances, labels, log):
    """Builds the full and reduced models for one scene, measures every stance and returns the rows."""
    m_full, d_full = load_scene(cfg, post, reduced=False)
    m_b, _ = load_scene(cfg, post, reduced=True)
    mujoco.mj_forward(m_full, d_full)
    obj_xy = {n: [round(float(x), 4) for x in d_full.xpos[m_full.body(n).id][:2]] for n in ("task_beaker", "task_hotplate")}
    slots = [g for g in range(m_full.ngeom) if (m_full.geom(g).name or "").startswith("fc_slot")]
    base_z = float(robot_geometry(m_full)["base_z"])
    chk_full = StanceChecks(m_full, d_full, base_z, occluders="all", extra_geoms=slots)
    chk_b = StanceChecks(m_b, d_full, float(robot_geometry(m_b)["base_z"]), occluders="all", extra_geoms=())
    meters_full = {"today": OcclusionMeter(m_full, occluders="all", extra_geoms=slots), "A": DecodedMeter(m_full, occluders="all", extra_geoms=slots)}
    meter_b = OcclusionMeter(m_b, occluders="all", extra_geoms=())
    log(f"  model ngeom full {m_full.ngeom} (slots {len(slots)}), reduced {m_b.ngeom}; objects at {obj_xy}; {len(stances)} stances")
    rows = []
    for st, lab in zip(stances, labels):
        res = measure_variants(st, chk_full, meters_full, chk_b, meter_b)
        res.update(stance=[float(x) for x in st], label=lab)
        rows.append(res)
    for m in list(meters_full.values()) + [meter_b]:
        m.close()
    return rows, m_full.ngeom, m_b.ngeom, obj_xy


def capture_transit(out_path):
    """Runs the transit test unchanged and logs the stance of every occlusion render call with its outcome (the test catches the crash itself)."""
    import transit_clearance_test as T
    calls = []
    orig_place = SC.StanceChecks.place
    orig_render = SC.StanceChecks.occlusion_render

    def place(self, stance):
        self._cap_stance = tuple(float(x) for x in stance)
        return orig_place(self, stance)

    def occlusion_render(self):
        st = getattr(self, "_cap_stance", None)
        try:
            out = orig_render(self)
            calls.append({"stance": st, "status": "ok"})
            return out
        except Exception as e:
            calls.append({"stance": st, "status": "crash", "error": f"{type(e).__name__}: {str(e)[:160]}"})
            raise

    SC.StanceChecks.place = place
    SC.StanceChecks.occlusion_render = occlusion_render
    try:
        T.main()
    finally:
        SC.StanceChecks.place = orig_place
        SC.StanceChecks.occlusion_render = orig_render
    Path(out_path).write_text(json.dumps({"calls": calls}, indent=1))
    print(f"captured {len(calls)} occlusion render calls; crashes {sum(c['status'] == 'crash' for c in calls)}")


def layout_stances(layout_idx, max_per_layout):
    """The stances the full check was run on in one layout (its candidate records), as (x, y, heading rad, pedestal m) with labels."""
    rec = Path.home() / "runs" / "layouts30" / f"layout_{layout_idx:02d}" / "search" / "candidates_list.json"
    if not rec.exists():
        return [], []
    cands = json.loads(rec.read_text())["candidates"]
    cands = [c for c in cands if "full_check" in c.get("checks", {})]
    if max_per_layout:
        cands = cands[:max_per_layout]
    st = [(c["base_x"], c["base_y"], float(np.deg2rad(c["heading_deg"])), c["pedestal_m"]) for c in cands]
    return st, [f"layout{layout_idx:02d}_cand{c['number']}" for c in cands]


def summarise(rows):
    """Counts of changed results and verdict flips, against today's result where today did not crash."""
    s = {"stances": len(rows), "today_crash": sum(r["today"]["status"] != "ok" for r in rows), "A_crash": 0, "B_crash": 0}
    fields = ["beaker_px", "beaker_px_free", "hotplate_px", "hotplate_px_free", "arm_px", "hand_px"]
    for var in ("A", "B"):
        changed, flips, diffs = 0, 0, {f: [] for f in fields}
        for r in rows:
            if r[var]["status"] != "ok":
                s[f"{var}_crash"] += 1
                continue
            if r["today"]["status"] != "ok":
                continue
            d = {f: abs(r[var][f] - r["today"][f]) for f in fields}
            if any(d.values()):
                changed += 1
            for f in fields:
                diffs[f].append(d[f])
            if r[var]["verdict"] != r["today"]["verdict"] and r["view_margin"] >= VIEW_LIMIT:
                flips += 1
        s[var] = {"changed_results": changed, "verdict_flips": flips,
                  "max_abs_change": {f: (max(v) if v else 0) for f, v in diffs.items()},
                  "mean_abs_change": {f: (float(np.mean(v)) if v else 0.0) for f, v in diffs.items()}}
    s["A_vs_B_changed"] = sum(1 for r in rows if r["A"]["status"] == "ok" and r["B"]["status"] == "ok" and any(r["A"][f] != r["B"][f] for f in ("beaker_px", "hotplate_px", "arm_px", "hand_px")))
    s["A_vs_B_verdict_disagree"] = sum(1 for r in rows if r["A"]["status"] == "ok" and r["B"]["status"] == "ok" and r["A"]["verdict"] != r["B"]["verdict"])
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--capture-transit", metavar="OUT")
    ap.add_argument("--scene", choices=["transit", "layouts"])
    ap.add_argument("--stances", help="captured transit calls (from --capture-transit)")
    ap.add_argument("--layouts", default=None, help="comma list of layout numbers (default all 30)")
    ap.add_argument("--max-per-layout", type=int, default=0, help="0 = every stance the full check was run on")
    ap.add_argument("--out")
    ap.add_argument("--combine", nargs="+", help="JSON outputs of several chunks: merged into --out with the summary recomputed")
    args = ap.parse_args()
    if args.capture_transit:
        capture_transit(args.capture_transit)
        return
    if args.combine:
        parts = [json.loads(Path(f).read_text()) for f in args.combine]
        rows, info = [], {}
        for pt in parts:
            rows += pt["rows"]
            info.update(pt["info"])
        Path(args.out).write_text(json.dumps({"info": info, "rows": rows, "summary": summarise(rows)}, indent=1, default=float))
        print(f"combined {len(parts)} chunks, {len(rows)} rows -> {args.out}")
        return
    t0 = time.time()
    log = lambda s: print(f"[{time.time() - t0:7.1f}s] {s}", flush=True)
    all_rows, info = [], {}
    if args.scene == "transit":
        calls = json.loads(Path(args.stances).read_text())["calls"]
        post = transit_post()
        st = [tuple(c["stance"]) for c in calls if c["stance"] is not None]
        labs = [f"transit_call{i}" for i, c in enumerate(calls) if c["stance"] is not None]
        rows, ng_full, ng_b, oxy = run_scene(copy.deepcopy(TASK_CFG), post, st, labs, log)
        all_rows += [dict(r, scene="transit") for r in rows]
        info["transit"] = {"ngeom_full": ng_full, "ngeom_reduced": ng_b, "post": post, "objects_xy": oxy}
    else:
        want = [int(x) for x in args.layouts.split(",")] if args.layouts else list(range(30))
        lay_file = ROOT / "data" / "layouts30" / "layouts30_seed20261203.json"
        lays = json.loads(lay_file.read_text())["layouts"]
        for li in want:
            st, labs = layout_stances(li, args.max_per_layout)
            if not st:
                log(f"layout {li}: no candidate record, skipped")
                continue
            cfg = copy.deepcopy(TASK_CFG)
            cfg["beaker_xy"] = tuple(lays[li]["beaker_xy"])
            cfg["hotplate_xy"] = tuple(lays[li]["hotplate_xy"])
            log(f"layout {li}: {len(st)} stances")
            rows, ng_full, ng_b, oxy = run_scene(cfg, None, st, labs, log)
            all_rows += [dict(r, scene=f"layout{li:02d}") for r in rows]
            info[f"layout{li:02d}"] = {"stances": len(st), "ngeom_full": ng_full, "ngeom_reduced": ng_b, "objects_xy": oxy, "layout_beaker_xy": lays[li]["beaker_xy"]}
    result = {"info": info, "rows": all_rows, "summary": summarise(all_rows), "seconds": round(time.time() - t0, 1)}
    tmp = Path(args.out).with_suffix(".tmp.json")
    tmp.write_text(json.dumps(result, indent=1, default=float))
    tmp.replace(Path(args.out))
    log(f"wrote {args.out}: {len(all_rows)} rows; summary {json.dumps(result['summary'])[:400]}")


if __name__ == "__main__":
    main()
