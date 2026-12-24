"""Profile of the exact check (the full check, its groups, and the trial run) on the recorded candidate stances.

For each recorded computed check (data/logs/stance_failures/checks.jsonl of a run; each record is one stance that the full check
examined), this script runs EVERY part of the exact check on its own, from the same saved state, and does not stop at the first
failure. Each part is timed with time.perf_counter and its pass/fail is kept:

    clearance   the arms at home vs the bench and a beaker on the hotplate, at the 3 pedestal heights
    body        the whole robot vs the bench and the objects, at the nominal stance and the 8 error stances
    view        the target's margin inside the fixed eagle camera's view, at the 3 heights
    occlusion   the pixel occlusion of the beaker and the hotplate in the eagle image, at the 3 heights
    ik          the IK path check: the pick path at every approach bin, at the nominal stance and the 8 error stances
    place       the place window: the hand turns at which every place stop works (nominal and error stances)
    dry_run     the trial run (trajectory dry run, src/trajectory_dryrun.dry_run_stance), on the candidates whose full check
                passed (the stance search runs it only then; it needs the full check's approach angles)

The parts are the six GROUPS of src/full_check.py plus the trial run. The stance-search gates before the full check (the
path-in check and the body gate of src/stance_select.py) are not parts of the exact check and are not run here.

How a part is run alone: the saved generator state and simulation state of each check are restored, then the part runs with
FullCheck.check(only=part). The generator state is chained through the parts in order (the state after one part is the start of
the next), which is what a check that runs every part would have. The chained states are compared with the states the original
check saved at each group start (consistency), and each part's answer is compared with the original check's answer.

Outputs: one JSON line per candidate in the output file (appended; a run that is stopped resumes where it left off).
The summary (median and max time per part, fails per part, fails alone per part) is printed with --summary.

usage:
    python experiments/exact_check_profile.py --run --out <file.jsonl> [--records <checks.jsonl>] [--maps-dir <dir>]
                                              [--sample N --seed S] [--max-records K] [--ids-file <file>]
    python experiments/exact_check_profile.py --summary <file.jsonl>

--sample N --seed S: a random sample of N records (numpy default_rng(S), without replacement), in record order. Without --sample every record is run.
--max-records K: stop after K new records (so a driver can run the job in chunks, each under the memory cap).
--ids-file: a text file with one record id per line; only those records are run.
"""
import argparse
import json
import sys
import time
from collections import Counter
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src import base_pose_source                                  # noqa: E402
from src import bench_stance as bs                                 # noqa: E402
from src import stance_failure_log as sfl                          # noqa: E402
from src.approach_angle import choose_approach_angle, choose_place_angle   # noqa: E402
from src.full_check import GROUP_OF, GROUPS, FullCheck             # noqa: E402
from src.episode_start import place_hotplate                          # noqa: E402
from src.task_config import TASK_CFG                               # noqa: E402
from src.trajectory_dryrun import dry_run_stance                   # noqa: E402
from src.world_model import make_sim_world_model                   # noqa: E402

PARTS = GROUPS + ("dry_run",)
DEFAULT_RECORDS = "data/logs/stance_failures/checks.jsonl"


def load_records(path):
    """The computed checks of a checks.jsonl file (records with a "result"), in file order."""
    out = []
    for line in open(path):
        rec = json.loads(line)
        if "result" in rec and "id" in rec:
            out.append(rec)
    return out


def canon(x):
    """A JSON-comparable form (numbers as the JSON writer wrote them)."""
    return json.loads(json.dumps(sfl.jsonable(x)))


def restore_scene(fc, rec):
    """The simulation state of the record's start, as stance_failure_replay.py restores it (the full MuJoCo state when saved).

    The hotplate is a free joint (Dec 24), so its place is part of the saved scratch state (q_scene, and object_positions.hotplate_free_joint_q); each layout
    puts the hotplate somewhere else (the stance search's task config). The model's reference pose for it is set here from the record before the state is
    restored. Older records (before Dec 24) saved it as object_positions.hotplate_body_pos (a body position); they are read as that position, unrotated.
    Without it the replay checks the default scene and the view answer differs from the record (found 2026-12-13 on the 3-stance estimate).
    """
    obj = rec["object_positions"]
    if "hotplate_free_joint_q" in obj:
        hq = np.asarray(obj["hotplate_free_joint_q"], float)
    else:
        hq = np.array([*np.asarray(obj["hotplate_body_pos"], float), 1.0, 0.0, 0.0, 0.0])
    place_hotplate(fc.model, None, hq[:2], hq[2])
    fc.rng = np.random.default_rng(rec["seed"])
    fc.chk.q_scene = np.asarray(rec["scene_before"]["q_scene"], float).copy()
    if "sim_state" in rec["scene_before"]:
        saved = rec["scene_before"]["sim_state"]
        sfl.restore_sim_state(fc.model, fc.scene_data, {"physics": np.asarray(saved["physics"], float), "derived": {k: np.asarray(v, float) for k, v in saved["derived"].items()}})
    else:
        fc.scene_data.qpos[:] = np.asarray(rec["scene_before"]["qpos"], float)
        fc.scene_data.qvel[:] = np.asarray(rec["scene_before"]["qvel"], float)
        mujoco.mj_forward(fc.model, fc.scene_data)


def dry_run_angles(rec):
    """The pick's approach bin and the place's hand turn, as the stance search chose them from the full check's lists (stance_select.verify)."""
    lists = rec.get("approach_angles_passing") or []
    pick = next((t for t in lists if t.get("kind") == "pick"), None)
    place = next((t for t in lists if t.get("kind") == "place"), None)
    if pick is None or not pick.get("angles"):
        return None, None
    k = choose_approach_angle(pick["angles"])
    th = choose_place_angle(place["angles"]) if place is not None and place.get("angles") else 0.0
    return int(k), float(th)


def profile_one(fc, rec):
    """Runs every part of the exact check on one record. Returns the record's output dict."""
    stance = tuple(rec["stance_raw"])
    seed = rec["seed"]
    restore_scene(fc, rec)
    start = fc._snapshot()
    out = {"id": rec["id"], "run": rec["run"], "n": rec["n"], "stance": [float(v) for v in stance], "arm": rec["arm"],
           "recorded": {"ok": rec["result"]["ok"], "failed": rec["result"]["failed"], "reason": rec["result"]["reason"]},
           "parts": {}, "consistency": {}, "errors": {}}
    chained = np.random.default_rng(seed).bit_generator.state          # the state a check starts from (its seed)
    recorded_states = rec.get("group_generator_state_before") or {}
    state_match = {}
    for g in GROUPS:
        fc._restore(start)
        t0 = time.perf_counter()
        try:
            r = fc.check(stance, rec["points"], rec["objects"], approach_bin=rec["approach_bin"], all_angles=rec["all_angles"], only=g, seed=seed, rng_state=chained)
            out["parts"][g] = {"ok": bool(r["ok"]), "failed": list(r["failed"]), "reason": r["reason"], "seconds": time.perf_counter() - t0}
        except Exception as e:                                          # a crash is a result, not a stop: the other parts still run
            out["parts"][g] = {"ok": None, "failed": [], "reason": "", "seconds": time.perf_counter() - t0}
            out["errors"][g] = f"{type(e).__name__}: {e}"
        if g in recorded_states:
            state_match[g] = canon(recorded_states[g]) == canon(chained)
        chained = fc.rng.bit_generator.state                            # the state after this part: where the next part starts
    out["consistency"]["state_at_group_start_matches_record"] = state_match
    whole_ok = rec["result"]["ok"]
    if rec["result"]["failed"]:
        first = GROUP_OF[rec["result"]["failed"][0]]
        p = out["parts"].get(first, {})
        out["consistency"]["first_failing_part_alone_matches_record"] = bool(p.get("ok") is False and p.get("failed") == rec["result"]["failed"] and p.get("reason") == rec["result"]["reason"])
    else:
        out["consistency"]["all_parts_pass_as_record"] = all(out["parts"][g].get("ok") is True for g in GROUPS)
    # the trial run: only for candidates whose full check passed (the search runs it only then)
    out["dry_run"] = None
    if whole_ok and all(out["parts"][g].get("ok") is True for g in GROUPS):
        k, th = dry_run_angles(rec)
        if k is None:
            out["dry_run"] = {"ran": False, "reason": "no pick approach angle in the record"}
        else:
            fc._restore(start)
            fc.set_objects(rec["objects"])
            world = make_sim_world_model(fc.model, fc.scene_data, TASK_CFG)
            t0 = time.perf_counter()
            res = dry_run_stance(fc.chk, fc.model, stance, world, k, th, trace=False)
            out["dry_run"] = {"ran": True, "ok": bool(res["ok"]), "failed": res["failed"], "reason": res["reason"], "pick_bin": k, "place_theta_deg": th,
                              "seconds": time.perf_counter() - t0}
    out["parts"]["dry_run"] = ({"ok": out["dry_run"]["ok"], "failed": out["dry_run"]["failed"], "reason": out["dry_run"]["reason"], "seconds": out["dry_run"]["seconds"]}
                               if out["dry_run"] and out["dry_run"].get("ran") else {"ok": None, "failed": [], "reason": "not run", "seconds": None})
    return out


def run(args):
    # The checks were run by the stance search on the sim-truth stand-in for the base pose (its world is SimGroundTruthSource). This run has no localizer,
    # so the stand-in is pinned here (NAV-12 has no silent fallback; the pin is said here, not hidden).
    base_pose_source.set_setting(base_pose_source.SIM_TRUTH)
    recs = load_records(args.records)
    if args.ids_file:
        keep = {ln.strip() for ln in open(args.ids_file) if ln.strip()}
        recs = [r for r in recs if r["id"] in keep]
    if args.sample is not None:
        idx = np.sort(np.random.default_rng(args.seed).choice(len(recs), size=min(args.sample, len(recs)), replace=False))
        recs = [recs[i] for i in idx]
    done = set()
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.exists():
        for ln in open(out_path):
            done.add(json.loads(ln)["id"])
    todo = [r for r in recs if r["id"] not in done]
    print(f"records selected {len(recs)}; already done {len(done)}; to run now {len(todo)}", flush=True)
    if not todo:
        return
    if args.max_records is not None:
        todo = todo[: args.max_records]
    maps_dir = args.maps_dir
    t0 = time.time()
    fc = FullCheck(maps=bs.load_maps(maps_dir), task_cfg=TASK_CFG, say=lambda *_: None, maps_dir=maps_dir, failure_log_dir=None)
    print(f"check loaded in {time.time() - t0:.1f} s", flush=True)
    for i, rec in enumerate(todo, 1):
        t1 = time.time()
        res = profile_one(fc, rec)
        res["wall_s"] = round(time.time() - t1, 2)
        with open(out_path, "a") as f:                                 # one complete line per candidate; a crash loses at most the candidate in progress
            f.write(json.dumps(res) + "\n")
        fc.cache.clear()
        fc._checkers.clear()
        fc.pose_ik_log.clear()
        fc.start_log.clear()
        ps = " ".join(f"{g}={'-' if res['parts'][g]['ok'] is None else ('P' if res['parts'][g]['ok'] else 'F')}{res['parts'][g]['seconds'] or 0:.2f}" for g in PARTS)
        print(f"[{i}/{len(todo)}] {rec['id']} wall {res['wall_s']} s | {ps}", flush=True)
    print("done this run", flush=True)


def summary(path):
    rows = [json.loads(ln) for ln in open(path)]
    n = len(rows)
    print(f"candidates {n}")
    print(f"whole check recorded ok: {sum(1 for r in rows if r['recorded']['ok'])}")
    print("| part | ran | median s | max s | fails | fails alone |")
    print("|---|---|---|---|---|---|")
    for g in PARTS:
        ran = [r for r in rows if r["parts"][g]["ok"] is not None]
        secs = [r["parts"][g]["seconds"] for r in ran if r["parts"][g]["seconds"] is not None]
        fails = [r for r in ran if r["parts"][g]["ok"] is False]
        alone = [r for r in fails if all(r["parts"][h]["ok"] is not False for h in PARTS if h != g and r["parts"][h]["ok"] is not None)]
        med = f"{np.median(secs):.2f}" if secs else "-"
        mx = f"{np.max(secs):.2f}" if secs else "-"
        print(f"| {g} | {len(ran)} | {med} | {mx} | {len(fails)} | {len(alone)} |")
    combos = Counter(tuple(g for g in PARTS if r["parts"][g]["ok"] is False) for r in rows)
    print("\nfailing sets (part names that failed together: count)")
    for k, v in combos.most_common():
        print(f"  {','.join(k) if k else '(none)'}: {v}")
    cons = Counter()
    for r in rows:
        for g, v in r["consistency"].get("state_at_group_start_matches_record", {}).items():
            cons[("state", v)] += 1
        if "first_failing_part_alone_matches_record" in r["consistency"]:
            cons[("first failing part alone reproduces the record", r["consistency"]["first_failing_part_alone_matches_record"])] += 1
        if "all_parts_pass_as_record" in r["consistency"]:
            cons[("all parts pass, as the record", r["consistency"]["all_parts_pass_as_record"])] += 1
    print("\nconsistency with the saved check")
    for k, v in sorted(cons.items(), key=lambda kv: str(kv[0])):
        print(f"  {k[0]} = {k[1]}: {v}")
    errs = [(r["id"], r["errors"]) for r in rows if r["errors"]]
    print(f"\nparts that raised: {len(errs)}")
    walls = [r["wall_s"] for r in rows if "wall_s" in r]
    if walls:
        print(f"wall per candidate: median {np.median(walls):.1f} s, max {np.max(walls):.1f} s, total {sum(walls) / 60:.1f} min")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--run", action="store_true")
    ap.add_argument("--summary", default=None, help="a results .jsonl: print the table")
    ap.add_argument("--records", default=DEFAULT_RECORDS)
    ap.add_argument("--maps-dir", default="data/reach_map")
    ap.add_argument("--out", default=None)
    ap.add_argument("--sample", type=int, default=None)
    ap.add_argument("--seed", type=int, default=20261213)
    ap.add_argument("--max-records", type=int, default=None)
    ap.add_argument("--ids-file", default=None)
    args = ap.parse_args()
    if args.summary:
        summary(args.summary)
    elif args.run:
        if not args.out:
            raise SystemExit("--run needs --out")
        run(args)
    else:
        raise SystemExit(__doc__.strip().splitlines()[-1])


if __name__ == "__main__":
    main()
