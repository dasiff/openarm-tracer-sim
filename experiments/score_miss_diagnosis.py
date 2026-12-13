"""Why the stance score rejects stances the exact check passes (score-miss diagnosis, 2026-12-13).

Read-only on src/ and config. Inputs (not changed):
  the per-stance rows of Job 10 (experiments/stance_score_vs_exact.py output): ~/runs/stance_score_vs_exact_{dec3,shabbat}/rows.csv
  the layouts' records: ~/runs/layouts30 (Dec 3) and ~/runs/layouts30_shabbat (Shabbat): search/candidates_list.json, full_check_solutions.json,
    dryrun_trajectories.json, pedestal_winner.json, result.json (layout_xy)
  the score's inputs: data/stance_score/arm_model.json, data/reach_map_ext (the same files the Job 10 run read; checked by md5)

Part A (no MuJoCo), default:
  1. Reproduction: every row is scored again with src/stance_score.py score_stance (calc=None, as Job 10); the pass/fail and the hard-rule names must
     match rows.csv (count of mismatches reported).
  2. For each score-reject / exact-pass row: every hard rule of score v2 with its value, its line and the slack (line - value, or value - line for a
     minimum; negative = the rule fails by that much). The rules are recomputed here, not parsed from the fail texts.
  3. The exact check's record for the same stance: the accepted pick approach (bin and angle), the IK status and world position of the pre-grasp
     (standoff) and grasp points, the dry-run's pick bin. For probe rows, the probe's own pass and the same base's draw record.
  4. Voxel rule: the unreachable share at the score's pre-grasp and at the exact check's pre-grasp (2 cm sphere, in the bin the score uses and in the
     exact check's bin), and every bin's share for the score's pick points.
  5. Approach rule: the corridor clearance (score's geometry, world_corridors' formula for one angle) at the exact check's accepted standoff direction.
  6. Hand-point rescore: the routine's hand points (plan_pick / plan_place geometry, from PICK_PLACE_CFG and task_points.pick_waypoints) replace
     move_targets in this script only (monkeypatched on the module for the rescore loop, then restored). Counts of flips, both ways.
     Approximations, stated in the output: the pick's approach direction is the score's d (the exact check's own angle is not used here), the place's
     back-off direction is the stance heading (the robot's forward at place angle 0), the pad sits on the beaker's centre line, and the corridors keep the
     score's own lift and standoff.

Part B (--sample, MuJoCo): exact check of a seeded random sample of the Shabbat never-checked draws (exact-not-run). Run it through run_capped in tmux.
  Its environment is stance_calc.build (the study world, as in the optimizer's exact check), not the Dec 3 episode's world. Checks run: the
  full check's pick (ik) and place groups (src/full_check.py through experiments/stance_optimizer_exact.py's exact()). Not run: the body, path-in and
  dry-run checks. See the report.

Outputs (data/score_miss/, written atomically): part_a.json, part_a_tables.md; part_b.json when --sample is given.

    source .venv/bin/activate && MUJOCO_GL=egl python experiments/score_miss_diagnosis.py            (part A, pure numpy, a few minutes)
    python experiments/score_miss_diagnosis.py --selftest                                          (no data needed)
"""

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
from src import stance_score as S  # noqa: E402
from src.task_config import STANCE_SCORE_CFG as C, STANCE_REQUIREMENTS, PICK_PLACE_CFG  # noqa: E402
from src.task_points import CARRY_LIFT_M  # noqa: E402  (0.05 m, the pick's carry lift)
import stance_score_study as ST  # noqa: E402

HOME = Path(os.path.expanduser("~"))
MAPS = ROOT / "data" / "reach_map_ext"
OUT = ROOT / "data" / "score_miss"
RUNS = {
    "dec3": {"layouts": HOME / "runs" / "layouts30", "rows": HOME / "runs" / "stance_score_vs_exact_dec3" / "rows.csv"},
    "shabbat": {"layouts": HOME / "runs" / "layouts30_shabbat", "rows": HOME / "runs" / "stance_score_vs_exact_shabbat" / "rows.csv"},
}
BACK_LIFT_M = PICK_PLACE_CFG["back_lift_m"]     # the routine's place LIFT above the set-down (config value)
RULE_NAME = {"reach": "reach", "overext": "overext", "elbow": "elbow", "approach_pick": "approach", "approach_place": "approach",
             "voxel": "voxel reach", "place_proxy": "place proxy", "camera": "camera", "view": "view", "base_room": "base room",
             "path_in": "path_in"}
RULES = ["reach", "overext", "elbow", "approach_pick", "approach_place", "voxel", "place_proxy", "camera", "view", "base_room", "path_in"]
ROUTINE = {"heading": 0.0}     # set by the rescore loop: the stance heading the routine's place back-off uses


# ---------- the arm and the scene ----------

_ARM = None


def arm():
    global _ARM
    if _ARM is None:
        _ARM = ST.load_arm()
    return _ARM


def load_maps():
    maps = {}
    for k in range(12):
        z = np.load(str(MAPS / f"left_bin{k}.npz"))
        shape = tuple(int(v) for v in z["shape"])
        reached = np.unpackbits(z["reached"])[:int(np.prod(shape))].reshape(shape).astype(bool)
        maps[k] = S.VoxelMap(reached=reached, origin=tuple(float(v) for v in z["origin"]), voxel=float(z["voxel"]))
    return maps


def scene_of(layout_dir):
    res = json.loads((layout_dir / "result.json").read_text())
    lxy = res["layout_xy"]
    return ST.scene_for(lxy["beaker"], lxy["hotplate"])


# ---------- the routine's hand points (this script only) ----------

def routine_move_targets(scene, d):
    """The hand points the routine uses (plan_pick: pick_waypoints; plan_place: DOWN, LIFT, BACK) for the beaker and the hotplate, in the score's
    format: {"pick": [(name, point)], "place": [(name, point)]}. Pick: OVER at bench top + clearance_m over the standoff point; the standoff point
    at standoff_m (PICK_PLACE_CFG, 0.12 m) back along d at the grasp height; the grasp; the carry point (z_carry = max(plate top + grasp fraction x
    beaker height + carry gap, grasp + CARRY_LIFT_M)) above the beaker; BACK at carry height, retreat_m back along d. Place: OVER at carry height over
    the plate (the routine carries at z_carry, not at set-down + 0.10); the set-down (grasp fraction on the plate top + setdown_gap_m); LIFT at
    set-down + back_lift_m; BACK at LIFT height, retreat_m back along the place approach (the stance heading)."""
    b, p = scene.beaker, scene.hotplate
    H = 2.0 * b.half[2]
    bot = b.centre[2] - b.half[2]
    grasp_z = bot + PICK_PLACE_CFG["grasp_height_frac"] * H
    bench_top = scene.bench.centre[2] + scene.bench.half[2]
    plate_top = p.centre[2] + p.half[2]
    dx, dy = float(d[0]), float(d[1])
    gx, gy = float(b.centre[0]), float(b.centre[1])
    sxy = (gx - dx * PICK_PLACE_CFG["standoff_m"], gy - dy * PICK_PLACE_CFG["standoff_m"])
    z_clear = bench_top + PICK_PLACE_CFG["clearance_m"]
    z_carry = max(plate_top + PICK_PLACE_CFG["grasp_height_frac"] * H + PICK_PLACE_CFG["carry_gap_m"], grasp_z + CARRY_LIFT_M)
    bxy = (gx - dx * PICK_PLACE_CFG["retreat_m"], gy - dy * PICK_PLACE_CFG["retreat_m"])
    pick = [("over", np.array([sxy[0], sxy[1], z_clear])), ("pre_grasp", np.array([sxy[0], sxy[1], grasp_z])),
            ("grasp", np.array([gx, gy, grasp_z])), ("lift", np.array([gx, gy, z_carry])), ("back", np.array([bxy[0], bxy[1], z_carry]))]
    h = ROUTINE["heading"]
    a = np.array([math.cos(h), math.sin(h)])
    px, py = float(p.centre[0]), float(p.centre[1])
    set_z = plate_top + PICK_PLACE_CFG["grasp_height_frac"] * H + PICK_PLACE_CFG["setdown_gap_m"]
    place_back = (px - a[0] * PICK_PLACE_CFG["retreat_m"], py - a[1] * PICK_PLACE_CFG["retreat_m"])
    place = [("over", np.array([px, py, z_carry])), ("set_down", np.array([px, py, set_z])),
             ("lift", np.array([px, py, set_z + BACK_LIFT_M])), ("back", np.array([place_back[0], place_back[1], set_z + BACK_LIFT_M]))]
    return {"pick": pick, "place": place}


SCORE_MOVE = S.move_targets


# ---------- the rules, one by one (value, line, slack) ----------

def pick_clearance_at(scene, a_deg, sigma=C["sigma_m"], hand=C["hand_half_width_m"]):
    """world_corridors' pick clearance for ONE world angle (degrees; the standoff sits in that direction from the beaker)."""
    b, p = scene.beaker, scene.hotplate
    d_pick = max(b.half[0], b.half[1]) + scene.standoff_m
    t = math.radians(a_deg)
    u = np.array([math.cos(t), math.sin(t)])
    g = np.array([b.centre[0], b.centre[1], b.centre[2] - b.half[2] + scene.grasp_frac * 2 * b.half[2]])
    appr = g + np.array([u[0] * d_pick, u[1] * d_pick, 0.0])
    lift = g + np.array([0.0, 0.0, scene.lift_m])
    obs = [scene.bench, *scene.others, p]
    return min(min(S.segment_inflated_distance(s0, s1, bx, hand + sigma, 0.0, hand + sigma) for bx in obs) for (s0, s1) in [(appr, g), (g, lift)])


def margins(scene, st, pin, corr, maps):
    """Every hard rule of score v2 for one stance: value, line, kind ('le': fails above the line; 'ge': fails below), slack (positive = room)."""
    A = arm()
    Sh = S.shoulder_world(st, A)
    d = S._horizontal_dir((st.x, st.y), scene.beaker.centre[:2])
    pts = S.move_targets(scene, d)
    pick, place = pts["pick"], pts["place"]
    allp = pick + place
    dists = [float(np.linalg.norm(np.asarray(pt, float) - Sh)) for _n, pt in allp]
    R = {}
    lim = C["arm_max_reach_m"]
    R["reach"] = {"value": max(dists), "line": lim, "kind": "le", "target": allp[int(np.argmax(dists))][0]}
    R["overext"] = {"value": max(dists), "line": C["overext_frac"] * lim, "kind": "le"}
    obstacles = [scene.bench, *scene.others]
    best = []
    for name, pt in allp:
        E = S.elbow_circle(Sh, pt, A.upper_len, A.fore_len)
        if E is None:
            best.append((name, -1.0))
            continue
        ptv = np.asarray(pt, float)
        E = np.asarray(E, float)
        wrist = np.array([ptv - A.hand_len * S._unit(ptv - e) for e in E])
        up = S.capsule_clearances(np.repeat(Sh[None, :], len(E), axis=0), E, A.arm_radius_upper, obstacles)
        fo = S.capsule_clearances(E, wrist, A.arm_radius_fore, obstacles)
        best.append((name, float(np.minimum(up, fo).max())))
    wn, wv = min(best, key=lambda t: t[1])
    R["elbow"] = {"value": wv, "line": C["arm_world_margin_m"], "kind": "ge", "target": wn}
    R["approach_pick"] = {"value": float(corr["pick_clearance"].max()), "line": C["arm_world_margin_m"], "kind": "ge",
                          "angle_deg": float(corr["angles"][int(np.argmax(corr["pick_clearance"]))])}
    R["approach_place"] = {"value": float(corr["place_clearance"].max()), "line": C["arm_world_margin_m"], "kind": "ge"}
    kp = S.approach_bin(d, st.heading)
    shares = {name: S.voxel_unreachable_share(S.shoulder_frame(pt, st, Sh), maps[kp], C["voxel_sigma_m"]) for name, pt in pick}
    tn = max(shares, key=shares.get)
    R["voxel"] = {"value": shares[tn], "line": 0.0, "kind": "le", "target": tn, "bin": kp, "per_target": shares}
    run, _fp = S.place_proxy_terms(place, st, A, maps)
    R["place_proxy"] = {"value": run, "line": C["place_proxy_min_run_bins"], "kind": "ge"}
    cam, per_obj = S.camera_terms(st, A, scene, sigma=C["sigma_m"])
    R["camera"] = {"value": float(cam), "line": C["camera_max_hidden"], "kind": "le", "per_object": per_obj}
    vmin, _vf = S.view_terms(scene, A, st)
    R["view"] = {"value": float(vmin), "line": STANCE_REQUIREMENTS["view_min_margin"], "kind": "ge"}
    R["base_room"] = {"value": None, "line": C["base_margin_m"], "kind": "ge", "note": "scene.others is empty: no obstacle to clear"}
    R["path_in"] = {"value": pin, "line": True, "kind": "eq"}
    for k, r in R.items():
        if r["value"] is None:
            r["slack"] = None
            r["fails"] = False
        elif r["kind"] == "le":
            r["slack"] = r["line"] - r["value"]
            r["fails"] = r["slack"] < 0
        elif r["kind"] == "ge":
            r["slack"] = r["value"] - r["line"]
            r["fails"] = r["slack"] < 0
        else:
            r["slack"] = 0.0 if r["value"] == r["line"] else -1.0
            r["fails"] = r["slack"] < 0
    R["path_in"]["fails"] = pin is False
    R["_d"] = d
    R["_kp"] = kp
    R["_pick"] = pick
    R["_place"] = place
    R["_shares"] = shares
    return R


def fail_names(R):
    out = []
    for k in RULES:
        if R[k]["fails"]:
            out.append(RULE_NAME[k])
    return list(dict.fromkeys(out))


# ---------- the exact check's records ----------

def draw_key(x, y, h):
    return (round(x, 4), round(y, 4), round(h, 3))


class Layout:
    """One layout folder of a run: its scene, corridors, candidate records and exact records (read once)."""

    def __init__(self, folder, maps):
        self.dir = folder
        self.scene = scene_of(folder)
        self.corr = S.world_corridors(self.scene)
        self.maps = maps
        cand = json.loads((folder / "search" / "candidates_list.json").read_text())["candidates"]
        self.cand = {c["number"]: c for c in cand}
        self.by_key = {}
        for c in cand:
            if c.get("base_x") is not None:
                self.by_key[draw_key(c["base_x"], c["base_y"], c["heading_deg"])] = c["number"]
        fc = folder / "search" / "full_check_solutions.json"
        self.fc = json.loads(fc.read_text())["candidates"] if fc.exists() else {}
        dr = folder / "search" / "dryrun_trajectories.json"
        self.dr = json.loads(dr.read_text())["candidates"] if dr.exists() else {}
        self.probes = {}
        for spot in ("winner", "rejected"):
            f = folder / f"pedestal_{spot}.json"
            if f.exists():
                rec = json.loads(f.read_text())
                for p in rec.get("probes", []):
                    if p.get("q") is not None:
                        self.probes[(spot, round(p["q"], 4))] = p

    def draw_for(self, x, y, h):
        return self.by_key.get(draw_key(x, y, h))

    def exact_pick(self, number):
        """The exact check's record of one draw: accepted pick approaches (bin, angle, standoff and grasp points, IK ok), the dry-run's pick bin."""
        out = {"accepted": [], "dryrun": None, "fc_pick_entries": 0}
        ents = self.fc.get(str(number), [])
        out["fc_pick_entries"] = sum(1 for e in ents if e.get("kind") == "pick")
        for e in ents:
            if e.get("kind") == "pick" and e.get("ok"):
                pts = e["points"]
                stand, grasp = pts[1]["target_m"], pts[2]["target_m"]
                out["accepted"].append({"angle_deg": e["approach_angle_deg"], "bin": int(round(e["approach_angle_deg"] / 30.0)) % 12,
                                        "standoff_m": stand, "grasp_m": grasp, "standoff_dir_deg": math.degrees(math.atan2(stand[1] - grasp[1], stand[0] - grasp[0])) % 360.0})
        dr = self.dr.get(str(number))
        if dr is not None:
            out["dryrun"] = {"bin": dr.get("pick_approach_bin"), "angle_deg": dr.get("pick_approach_angle_deg"), "ok": dr.get("ok")}
        return out


def exact_summary(L, number, st, kp):
    """Exact measures for one draw at one stance: the accepted approaches with the score's geometry at each (corridor clearance at the exact standoff
    direction; voxel share at the exact standoff point in its own bin and in the score's bin)."""
    rec = L.exact_pick(number)
    acc = []
    for a in rec["accepted"]:
        Sh = S.shoulder_world(st, arm())
        pt = np.asarray(a["standoff_m"], float)
        share_own = S.voxel_unreachable_share(S.shoulder_frame(pt, st, Sh), L.maps[a["bin"]], C["voxel_sigma_m"])
        share_score_bin = S.voxel_unreachable_share(S.shoulder_frame(pt, st, Sh), L.maps[kp], C["voxel_sigma_m"])
        acc.append({"angle_deg": a["angle_deg"], "bin": a["bin"], "standoff_dir_deg": round(a["standoff_dir_deg"], 1),
                    "corridor_clearance_mm": round(1000 * pick_clearance_at(L.scene, a["standoff_dir_deg"]), 2),
                    "voxel_share_exact_point_own_bin": round(share_own, 4), "voxel_share_exact_point_score_bin": round(share_score_bin, 4),
                    "standoff_m": [round(v, 4) for v in a["standoff_m"]]})
    return {"accepted": acc, "dryrun": rec["dryrun"], "fc_pick_entries": rec["fc_pick_entries"]}


# ---------- part A ----------

def read_rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def stance_of_row(r):
    return S.Stance(float(r["base_x"]), float(r["base_y"]), math.radians(float(r["heading_deg"])), float(r["pedestal_m"]))


def path_in_of(r):
    v = r["path_in_ok"]
    return None if v in ("", None) else (v == "True")


def part_a(maps, only=None):
    results = {"maps": str(MAPS), "arm_model": str(ST.ARM_JSON), "config": {"arm_max_reach_m": C["arm_max_reach_m"], "overext_frac": C["overext_frac"],
               "voxel_sigma_m": C["voxel_sigma_m"], "arm_world_margin_m": C["arm_world_margin_m"], "hand_half_width_m": C["hand_half_width_m"],
               "camera_max_hidden": C["camera_max_hidden"], "view_min_margin": STANCE_REQUIREMENTS["view_min_margin"],
               "place_proxy_min_run_bins": C["place_proxy_min_run_bins"], "back_lift_m": BACK_LIFT_M},
               "runs": {}}
    for name, cfg in RUNS.items():
        if only and name not in only:
            continue
        rows = read_rows(cfg["rows"])
        by_layout = defaultdict(list)
        for r in rows:
            by_layout[int(r["layout"])].append(r)
        rep = {"rows": len(rows), "mismatch": [], "missed": [], "agreed_pass": [], "flips": {}}
        ROUTINE_ROWS = {}
        layouts = {}
        for idx in sorted(by_layout):
            folder = cfg["layouts"] / f"layout_{idx:02d}"
            layouts[idx] = Layout(folder, maps)
        # reproduction of the baseline score and the margins of the disagreeing rows
        for idx, rs in sorted(by_layout.items()):
            L = layouts[idx]
            for r in rs:
                st = stance_of_row(r)
                pin = path_in_of(r)
                ROUTINE["heading"] = st.heading
                res = S.score_stance(L.scene, arm(), st, path_in_ok=pin, corr=L.corr, approach_required=True, reach_maps=maps)
                base_pass = res["total"] is not None
                row_pass = r["score_pass"] == "True"
                names = list(dict.fromkeys(f.split(":", 1)[0].strip() for f in res["fails"]))
                row_names = [x for x in r["hard_rules"].split(";") if x]
                if base_pass != row_pass or sorted(names) != sorted(row_names):
                    rep["mismatch"].append({"layout": idx, "stance": r["stance_id"], "rows_csv": r["hard_rules"], "now": ";".join(names)})
                if r["class"] in ("score-reject/exact-pass", "agree-pass"):
                    R = margins(L.scene, st, pin, L.corr, maps)
                    mine = fail_names(R)
                    if sorted(mine) != sorted(names):
                        rep["mismatch"].append({"layout": idx, "stance": r["stance_id"], "margins_vs_score": [mine, names]})
                    entry = {"layout": idx, "stance": r["stance_id"], "source": r["source"], "class": r["class"], "x": float(r["base_x"]),
                             "y": float(r["base_y"]), "heading_deg": float(r["heading_deg"]), "pedestal_m": float(r["pedestal_m"]),
                             "score_fails": r["score_fails"], "rules": {}, "exact": None}
                    for k in RULES:
                        v = R[k]["value"]
                        entry["rules"][k] = {"value": None if v is None else (float(v) if not isinstance(v, bool) else v), "line": R[k]["line"],
                                             "slack": None if R[k]["slack"] is None else float(R[k]["slack"]), "fails": bool(R[k]["fails"]),
                                             **{kk: vv for kk, vv in R[k].items() if kk in ("target", "bin", "angle_deg", "note")}}
                    entry["rules"]["voxel"]["per_target"] = {n: round(float(s), 4) for n, s in R["voxel"]["per_target"].items()}
                    entry["rules"]["camera"]["per_object"] = {n: round(float(s), 4) for n, s in R["camera"]["per_object"].items()}
                    entry["score_pre_grasp_m"] = [round(float(v), 4) for v in R["_pick"][0][1]]
                    entry["score_pick_points_m"] = {n: [round(float(v), 4) for v in p] for n, p in R["_pick"]}
                    entry["voxel_share_by_bin_score_points"] = {str(k): round(S.voxel_unreachable_share(S.shoulder_frame(R["_pick"][0][1], st, S.shoulder_world(st, arm())), maps[k], C["voxel_sigma_m"]), 4) for k in range(12)}
                    if r["class"] == "score-reject/exact-pass":
                        if r["source"] == "search":
                            num = int(r["stance_id"].split()[1])
                        else:
                            num = L.draw_for(float(r["base_x"]), float(r["base_y"]), float(r["heading_deg"]))
                        entry["draw"] = num
                        entry["exact"] = {"source": r["source"], "exact_result": r["exact_result"], "search_status": r["search_status"],
                                          "record": r["record"]}
                        if num is not None:
                            entry["exact"]["draw_record"] = exact_summary(L, num, st, R["_kp"])
                        else:
                            entry["exact"]["draw_record"] = None
                        if r["source"] != "search":
                            p = L.probes.get((r["source"].replace("probe_", ""), round(float(r["pedestal_m"]), 4)))
                            entry["exact"]["probe"] = {k: p.get(k) for k in ("q", "passed", "failed_at", "reason")} if p else None
                        rep["missed"].append(entry)
                    else:
                        rep["agreed_pass"].append({"layout": idx, "stance": r["stance_id"], "source": r["source"], "pedestal_m": float(r["pedestal_m"])})
        # hand-point rescore (script only): the routine's points replace move_targets for this loop
        flips = Counter()
        S.move_targets = routine_move_targets
        try:
            for idx, rs in sorted(by_layout.items()):
                L = layouts[idx]
                for r in rs:
                    st = stance_of_row(r)
                    ROUTINE["heading"] = st.heading
                    res = S.score_stance(L.scene, arm(), st, path_in_ok=path_in_of(r), corr=L.corr, approach_required=True, reach_maps=maps)
                    now = res["total"] is not None
                    was = r["score_pass"] == "True"
                    key = f"{r['class']}: {'pass' if was else 'reject'} -> {'pass' if now else 'reject'}"
                    flips[key] += 1
                    if r["class"] in ("score-reject/exact-pass", "agree-pass") and was != now:
                        rep.setdefault("flip_detail", []).append({"layout": idx, "stance": r["stance_id"], "class": r["class"], "now": was, "routine": now,
                                                                   "routine_fails": list(dict.fromkeys(f.split(":", 1)[0].strip() for f in res["fails"]))})
        finally:
            S.move_targets = SCORE_MOVE
        rep["flips"] = dict(sorted(flips.items()))
        results["runs"][name] = rep
        print(f"{name}: {rep['rows']} rows, reproduction mismatches {len(rep['mismatch'])}, missed {len(rep['missed'])}, agreed pass {len(rep['agreed_pass'])}", flush=True)
    return results


# ---------- tables ----------

def fmt_slack(rule, r):
    if r["value"] is None:
        return "n/a"
    if rule == "voxel":
        return f"{100 * r['value']:.1f} % unreachable (line 0 %)"
    if rule in ("reach", "overext", "elbow"):
        return f"{r['value']:.3f} m vs {r['line']:.3f} m"
    if rule in ("approach_pick", "approach_place"):
        return f"{1000 * r['value']:.1f} mm vs {1000 * r['line']:.0f} mm"
    if rule == "camera":
        return f"{100 * r['value']:.0f} % hidden (max {100 * r['line']:.0f} %)"
    if rule == "view":
        return f"{100 * r['value']:.1f} % margin (min {100 * r['line']:.0f} %)"
    if rule == "place_proxy":
        return f"{r['value']} bins (need {r['line']})"
    return str(r["value"])


def tables(res):
    lines = ["# Score-miss diagnosis: generated tables (part A)", ""]
    for name, rep in res["runs"].items():
        lines += [f"## {name}", "", f"rows {rep['rows']}; reproduction mismatches {len(rep['mismatch'])}; flips with the routine hand points: "
                  + ", ".join(f"{k}: {v}" for k, v in rep["flips"].items()), ""]
        lines += ["| layout | stance | source | failing rule(s) and slack | exact measure |", "|---|---|---|---|---|"]
        for e in rep["missed"]:
            fails = [k for k in RULES if e["rules"][k]["fails"]]
            fs = "; ".join(f"{k} {fmt_slack(k, e['rules'][k])} (slack {1000 * e['rules'][k]['slack']:.1f} mm)" if k.startswith("approach") and e['rules'][k]['slack'] is not None
                           else f"{k} {fmt_slack(k, e['rules'][k])}" for k in fails)
            ex = e.get("exact") or {}
            dr = (ex.get("draw_record") or {}).get("accepted") or []
            meas = "; ".join(f"bin {a['bin']} ({a['angle_deg']:.0f} deg): corridor {a['corridor_clearance_mm']} mm, voxel share at exact pre-grasp {100 * a['voxel_share_exact_point_own_bin']:.1f} %"
                             for a in dr) or "no accepted pick in the draw record"
            lines.append(f"| {e['layout']} | {e['stance']} | {e['source']} | {fs} | {meas} |")
        lines.append("")
    return "\n".join(lines) + "\n"


def write_atomic(path, text):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


# ---------- selftest ----------

def selftest():
    ok = True

    def check(name, cond, detail=""):
        nonlocal ok
        print(("PASS" if cond else "FAIL"), name, detail)
        ok = ok and bool(cond)

    class Dummy:
        pass
    # slack signs: a max-line rule with value above its line fails with a negative slack
    r = {"value": 0.7, "line": 0.663, "kind": "le"}
    r["slack"] = r["line"] - r["value"]
    r["fails"] = r["slack"] < 0
    check("slack: a value above a max line fails with a negative slack", r["fails"] and r["slack"] < 0, f"{r['slack']:.3f}")
    # the routine hand points: lift height at the pick follows the routine formula (the record's carry at 1.1205 m for the Dec 3 layout 4 beaker)
    class B:
        pass
    b = S.Box("beaker", (-1.1, 0.4, 1.01), (0.035, 0.035, 0.05))
    p = S.Box("hotplate", (-1.3, 0.37, 1.028 - 0.034), (0.09, 0.09, 0.034))
    bench = S.Box("bench", (0.0, 0.0, 0.90), (2.2, 0.8, 0.06))
    sc = S.Scene(beaker=b, hotplate=p, bench=bench)
    ROUTINE["heading"] = 0.0
    m = routine_move_targets(sc, np.array([1.0, 0.0]))
    z_lift = float(m["pick"][3][1][2])
    check("routine: pick carry height is max(plate top + 0.525 H + 0.04, grasp + 0.05)", abs(z_lift - max(1.028 + 0.525 * 0.1 + 0.04, 1.01 - 0.05 + 0.0525 + 0.05)) < 1e-9, f"{z_lift:.4f}")
    z_over = float(m["pick"][0][1][2])
    check("routine: pick OVER is bench top + 0.20 m", abs(z_over - 1.16) < 1e-9, f"{z_over:.4f}")
    z_carry = float(m["place"][0][1][2])
    z_set = float(m["place"][1][1][2])
    check("routine: place carry sits below set-down + 0.10 m (the mismatch)", z_carry < z_set + 0.10, f"carry - set-down = {1000 * (z_carry - z_set):.1f} mm")
    check("selftest: no MuJoCo needed", True)
    print("selftest", "PASS" if ok else "FAIL")
    return 0 if ok else 1


# ---------- part B (MuJoCo): exact check of a seeded sample of the never-checked draws ----------

def wilson(k, n, z=1.959964):
    """95 % Wilson score interval for k successes in n trials (fractions)."""
    if n == 0:
        return None, None
    p = k / n
    den = 1.0 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, c - h), min(1.0, c + h)


def part_b(n, seed, partial):
    """Exact check (pick IK and place window, the optimizer's exact() of stance_optimizer_exact.py) of n seeded draws of the Shabbat run that the
    score rejects and the search never checked. Environment: stance_calc.build (the study world). Partial results per draw (atomic), so a restart
    skips the finished ones."""
    import gc
    import random
    import time
    import stance_calc as SC                      # noqa: E402  (the study world; changes the working directory: absolute paths only)
    import grid_neck as G                         # noqa: E402  (stance_of only)
    from stance_optimizer_exact import exact      # noqa: E402  (the two exact groups, as used for the optimizer's stances)
    from src import scratch_state                 # noqa: E402
    rows = read_rows(RUNS["shabbat"]["rows"])
    pool = sorted((r for r in rows if r["class"] == "exact-not-run" and r["score_pass"] == "False"), key=lambda r: (int(r["layout"]), r["stance_id"]))
    sample = sorted(random.Random(seed).sample(pool, min(n, len(pool))), key=lambda r: (int(r["layout"]), r["stance_id"]))
    done = json.loads(partial.read_text())["results"] if partial.exists() else []
    seen = {(d["layout"], d["stance"]) for d in done}
    env, env_idx, t_build = None, None, 0.0
    t_all = time.perf_counter()
    for r in sample:
        idx = int(r["layout"])
        key = (idx, r["stance_id"])
        if key in seen:
            continue
        if env_idx != idx:
            env = None
            gc.collect()
            scratch_state._HEAD_SCRATCH.clear()
            lxy = json.loads((RUNS["shabbat"]["layouts"] / f"layout_{idx:02d}" / "result.json").read_text())["layout_xy"]
            t0 = time.perf_counter()
            env = SC.build({"beaker_xy": lxy["beaker"], "hotplate_xy": lxy["hotplate"]})
            t_build = round(time.perf_counter() - t0, 2)
            env_idx = idx
        num = int(r["stance_id"].split()[1])
        so = S.Stance(float(r["base_x"]), float(r["base_y"]), math.radians(float(r["heading_deg"])), float(r["pedestal_m"]))
        st = G.stance_of(env, so.x, so.y, so.heading, so.pedestal)
        t0 = time.perf_counter()
        ex = exact(env, st, idx, num)
        secs = round(time.perf_counter() - t0, 2)
        done.append({"layout": idx, "stance": r["stance_id"], "x": so.x, "y": so.y, "heading_deg": float(r["heading_deg"]), "pedestal_m": so.pedestal,
                     "path_in_ok": r["path_in_ok"], "ik_ok": ex["ik"]["ok"], "place_ok": ex["place"]["ok"], "exact_pass": ex["ik"]["ok"] and ex["place"]["ok"],
                     "ik_reason": ex["ik"]["reason"], "ik_failed": ex["ik"]["failed"][:3], "place_reason": ex["place"]["reason"],
                     "seconds_check": secs, "seconds_build": t_build, "wall_total_s": round(time.perf_counter() - t_all, 1)})
        write_atomic(partial, json.dumps({"results": done}, indent=1))
        print(f"layout {idx} draw {num}: ik {ex['ik']['ok']} place {ex['place']['ok']} ({secs} s; build {t_build} s)", flush=True)
    k = sum(1 for d in done if d["exact_pass"])
    m = len(done)
    lo, hi = wilson(k, m)
    summary = {"pool_score_rejected_never_checked": len(pool), "pool_score_pass_never_checked": sum(1 for r in rows if r["class"] == "exact-not-run" and r["score_pass"] == "True"),
               "seed": seed, "n": m, "exact_pass_ik_and_place": k, "rate": (k / m if m else None), "wilson95": [lo, hi],
               "estimated_misses_in_pool": (len(pool) * k / m if m else None),
               "estimated_misses_95": [len(pool) * lo, len(pool) * hi] if m else None,
               "wall_s_total": round(time.perf_counter() - t_all, 1), "results": done,
               "scope": "pick IK and place window only (FullCheck groups ik and place, stance_calc environment); not the body, path-in, dry-run or calc checks: "
                        "a pass here is an upper bound on an exact pass"}
    return summary


# ---------- main ----------

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--only", nargs="*", help="run names (dec3 shabbat); default both")
    ap.add_argument("--sample", type=int, default=0, help="part B: exact check of this many seeded never-checked Shabbat draws (MuJoCo)")
    ap.add_argument("--seed", type=int, default=20261213)
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    if args.sample:
        summary = part_b(args.sample, args.seed, OUT / "part_b_partial.json")
        write_atomic(OUT / "part_b.json", json.dumps(summary, indent=1, default=str))
        print(json.dumps({k: v for k, v in summary.items() if k != "results"}, indent=1, default=str), flush=True)
        return
    maps = load_maps()
    res = part_a(maps, args.only)
    write_atomic(OUT / "part_a.json", json.dumps(res, indent=1, default=str))
    write_atomic(OUT / "part_a_tables.md", tables(res))
    print("written", OUT / "part_a.json", flush=True)


if __name__ == "__main__":
    main()
