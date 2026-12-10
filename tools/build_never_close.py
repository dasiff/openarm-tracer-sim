"""Merge step of the never-close lists (DNC-4): Stage 1 (sweep, SF-23) and Stage 2 (divide and conquer, SF-27) into robot_shapes.json.

Reads   the Stage 1 pairs from data/safety_filter/never_close_sweep.json (through tools/build_filter_shapes.load_never_close, the
        function that fills the existing `never_close` block), and the Stage 2 pairs (the listed entries) from
        data/safety_filter/never_close_dc.json.
Writes  the union into robot_shapes.json under the key `never_close_pairs`:
          pairs              [{"a", "b", "source": "stage1" | "stage2"}]
          model_fingerprint  the robot model's fingerprint
          fingerprint        the stamp over the model fingerprint and the merged entries
                             (src/safety_filter/shapes.never_close_fingerprint); the filter's loader recomputes it and refuses a mismatch
          counts             stage1, stage2, total
          sources            file name and SHA-256 of the two source files (for the record)
        The existing `never_close` block (Stage 1 with its sweep numbers) is refreshed from the sweep file and otherwise left as it is.
Refuses when the compiled robot model, the shapes file, the sweep file and the DC file do not all carry the same fingerprint, or when a
        listed Stage 2 entry names a shape that is not in the shapes file.
Run: python tools/build_never_close.py [--shapes FILE] [--dc FILE]
"""

import argparse
import hashlib
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter.robot_model import load_robot_only_model, robot_fingerprint  # noqa: E402
from src.safety_filter.shapes import never_close_fingerprint  # noqa: E402
from tools.build_filter_shapes import SWEEP_FILE, load_never_close  # noqa: E402

SHAPES_FILE = ROOT / cfg.SHAPES_FILE
DC_FILE = ROOT / "data" / "safety_filter" / "never_close_dc.json"


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def merge(shapes_path=SHAPES_FILE, dc_path=DC_FILE):
    shapes_path, dc_path = Path(shapes_path), Path(dc_path)
    doc = json.loads(shapes_path.read_text(encoding="utf-8"))
    fp = robot_fingerprint(load_robot_only_model())
    if doc["fingerprint"] != fp:
        raise SystemExit("stale: the shapes file was built for another robot model; rebuild it with tools/build_filter_shapes.py")
    sweep = json.loads(Path(SWEEP_FILE).read_text(encoding="utf-8"))
    if sweep["fingerprint"] != fp:
        raise SystemExit("stale: never_close_sweep.json is for another robot model; run tools/never_close_sweep.py")
    dc = json.loads(dc_path.read_text(encoding="utf-8"))
    if dc["fingerprint"] != fp:
        raise SystemExit("stale: never_close_dc.json is for another robot model; run tools/never_close_dc.py")
    ids = {s["id"] for s in doc["shapes"]}
    stage1 = load_never_close(fp, doc["shapes"])
    removed = {frozenset(p) for p in cfg.NEVER_CLOSE_REMOVED}     # SF-80: pairs taken off the list (checked again); the sweep and DC files keep their record
    found = set()
    pairs, seen = [], set()
    for p in stage1["pairs"]:
        key = frozenset((p["a"], p["b"]))
        if key in removed:
            found.add(key)
            continue
        if key not in seen:
            seen.add(key)
            pairs.append({"a": p["a"], "b": p["b"], "source": "stage1"})
    n1 = len(pairs)
    n2 = n_both = 0
    for e in dc["entries"]:
        if not e["listed"]:
            continue
        a, b = e["shape_pairs"][0]
        if a not in ids or b not in ids:
            raise SystemExit(f"never_close_dc.json names a shape that is not in the shapes file: {a} vs {b}")
        key = frozenset((a, b))
        if key in removed:
            found.add(key)
            continue
        if key in seen:
            n_both += 1                       # already proven by Stage 1: kept as a Stage 1 entry
            continue
        seen.add(key)
        pairs.append({"a": a, "b": b, "source": "stage2"})
        n2 += 1
    n3 = 0
    for a, b in cfg.NEVER_CLOSE_ADDED:               # decided pairs (M464): named in config, checked against the shapes file
        if a not in ids or b not in ids:
            raise SystemExit(f"cfg.NEVER_CLOSE_ADDED names a shape that is not in the shapes file: {a} vs {b}")
        key = frozenset((a, b))
        if key in seen:
            raise SystemExit(f"cfg.NEVER_CLOSE_ADDED names a pair that is already on the list: {a} vs {b}")
        seen.add(key)
        pairs.append({"a": a, "b": b, "source": "decided"})
        n3 += 1
    missing = removed - found
    if missing:                                # a stale config entry must not pass silently
        raise SystemExit("cfg.NEVER_CLOSE_REMOVED names pairs that are not on the never-close list: "
                         + "; ".join(sorted(" vs ".join(sorted(k)) for k in missing)))
    doc["never_close"] = stage1
    doc["never_close_pairs"] = {
        "rule": "SF-23 (stage1, sweep) + SF-27 (stage2, divide and conquer); merge DNC-4",
        "model_fingerprint": fp,
        "fingerprint": never_close_fingerprint(fp, pairs),
        "sources": {"stage1": {"file": Path(SWEEP_FILE).name, "sha256": sha256_file(SWEEP_FILE)},
                    "stage2": {"file": dc_path.name, "sha256": sha256_file(dc_path)}},
        "counts": {"stage1": n1, "stage2": n2, "decided": n3, "removed": len(found), "total": len(pairs)},
        "removed": sorted(sorted(k) for k in found),
        "pairs": pairs,
    }
    tmp = shapes_path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, shapes_path)
    print(f"merged never-close list written to {shapes_path.relative_to(ROOT)} (never_close_pairs): Stage 1 {n1}, Stage 2 {n2}, "
          f"decided {n3}, total {len(pairs)}" + (f"; {n_both} Stage 2 pairs were already on the Stage 1 list" if n_both else ""))
    print(f"stamp {doc['never_close_pairs']['fingerprint'][:16]}... over the model fingerprint {fp[:12]}... and the merged entries")
    return doc["never_close_pairs"]["counts"]


def restamp(shapes_path=SHAPES_FILE):
    """Re-stamps the merged list for the current robot model WITHOUT re-running the sweep (the M455 route, row M464): the existing
    stage 1 and stage 2 pairs are kept, checked to name no shape that changed with the neck, and the decided pairs of cfg.NEVER_CLOSE_ADDED
    are added. Used because the sweep file (data/safety_filter/never_close_sweep.json) is for an older robot model. Writes atomically."""
    shapes_path = Path(shapes_path)
    doc = json.loads(shapes_path.read_text(encoding="utf-8"))
    fp = robot_fingerprint(load_robot_only_model())
    if doc["fingerprint"] != fp:
        raise SystemExit("stale: the shapes file was built for another robot model; rebuild it with tools/build_filter_shapes.py")
    ids = {s["id"] for s in doc["shapes"]}
    neck = {"head_bracket_plate", "head_pan_servo", "head_tilt_bracket", "eagle_cam_body_box"}
    merged = doc["never_close_pairs"]
    # The decided pairs are not kept from the old list: they are re-added from cfg.NEVER_CLOSE_ADDED below (so a changed config
    # is picked up, and a decided pair that names a neck shape does not block the restamp). Only stage 1 and stage 2 pairs are checked.
    prior = [p for p in merged["pairs"] if p.get("source") != "decided"]
    kept = [p for p in prior if p["a"] in ids and p["b"] in ids]
    if len(kept) != len(prior):
        raise SystemExit("restamp refused: a listed pair names a shape that is not in the shapes file")
    hit = [p for p in kept if (p["a"] in neck or p["b"] in neck)]
    if hit:
        raise SystemExit(f"restamp refused: {len(hit)} listed pairs name a neck shape; run the sweep instead")
    pairs, seen = [dict(p) for p in kept], {frozenset((p["a"], p["b"])) for p in kept}
    n3 = 0
    for a, b in cfg.NEVER_CLOSE_ADDED:
        if a not in ids or b not in ids:
            raise SystemExit(f"cfg.NEVER_CLOSE_ADDED names a shape that is not in the shapes file: {a} vs {b}")
        if frozenset((a, b)) in seen:
            raise SystemExit(f"cfg.NEVER_CLOSE_ADDED names a pair that is already on the list: {a} vs {b}")
        seen.add(frozenset((a, b)))
        pairs.append({"a": a, "b": b, "source": "decided"})
        n3 += 1
    counts = dict(merged["counts"])
    counts["decided"] = n3
    counts["total"] = len(pairs)
    merged = dict(merged)
    merged["pairs"], merged["counts"], merged["model_fingerprint"] = pairs, counts, fp
    merged["fingerprint"] = never_close_fingerprint(fp, pairs)
    merged["note"] = (merged.get("note", "") + " Re-stamped 2026-12-08 (row M464) without the sweep: the sweep file is for an older model; "
                      "the stage 1 and stage 2 pairs name no neck shape; decided pairs added from cfg.NEVER_CLOSE_ADDED.").strip()
    doc = dict(doc)
    doc["never_close_pairs"] = merged
    nc = dict(doc["never_close"])
    nc["fingerprint"] = fp
    doc["never_close"] = nc
    tmp = shapes_path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, shapes_path)
    print(f"restamped never-close list: kept {len(kept)} (stage 1 {counts.get('stage1')}, stage 2 {counts.get('stage2')}), decided {n3}, total {len(pairs)}")
    return counts


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--shapes", default=str(SHAPES_FILE))
    ap.add_argument("--dc", default=str(DC_FILE))
    ap.add_argument("--restamp", action="store_true", help="re-stamp the existing list and add the decided pairs, without the sweep (row M464)")
    a = ap.parse_args()
    if a.restamp:
        restamp(a.shapes)
    else:
        merge(a.shapes, a.dc)
