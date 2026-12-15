"""M800 (David, Dec 14 late, item 1): tightens the safety filter's arm link shapes that bulge past the link meshes, in an existing shapes file.

Changes (only these; every other entry of the file is copied verbatim):
  left link 1  the middle capsule (left_link1_2, radius 45.4 mm, bulges about 35 mm toward the neck camera) is replaced by two
               capsules that enclose the link 1 mesh points the two other capsules (left_link1_1 and left_link1_3) do not cover.
               The first and last capsules keep their values; the last one is renamed left_link1_4 (ids: 1_1, 1_2, 1_3, 1_4).
  left link 2  the one capsule is replaced by two (left_link2_1, left_link2_2), fitted to the link 2 mesh points.
  right link 2 the one capsule is replaced by two (right_link2_1, right_link2_2), fitted to the link 2 mesh points.
  The mirror rule: left link 2 has the same shape definition as right link 2 (the same capsule, mirrored), so both change.
  Right link 1 and the other links have a different definition on each arm and are not changed.

Fits: every new capsule encloses the mesh vertices of its group (ALL vertices of the collision mesh, in the link's own frame where
the link is rigid), so the union encloses every mesh vertex by construction; experiments/filter_shape_enclosure_check.py checks it
independently. A split must leave at least max(3, 5 percent of the points) in each part (a one-point capsule has zero volume and the
min-volume choice would pick it).

Never-close pairs (the merged block never_close_pairs and the plain block never_close): the pairs of a changed link are carried to the
new ids by geometry: the claim of a pair is a claim about the real geoms of the link (the sweep's a_geoms, b_geoms), and every new capsule
of a link covers points of that link's one mesh. The merged block's stamp is recomputed (src/safety_filter/shapes.py
never_close_fingerprint), and shapes_fingerprint is recomputed (shapes_fingerprint), so the loader accepts the file.

This tool does not regenerate the file from the model: tools/build_filter_shapes.py does not reproduce the committed multi-capsule
arm shapes (links 1, 3 and 5 of the arms; checked in the M800 report), so the committed file is patched, not rebuilt.

Writes OUT atomically (OUT + ".tmp", then rename). The caller checks OUT and renames it over the shapes file.

Run through experiments/run_capped.sh (it loads the robot-only MuJoCo model):
    python tools/patch_filter_links.py --in data/safety_filter/robot_shapes.json --out data/safety_filter/robot_shapes_m800.json
"""

import argparse
import json
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.safety_filter.robot_model import load_robot_only_model, robot_fingerprint  # noqa: E402
from src.safety_filter.shapes import never_close_fingerprint, shapes_fingerprint  # noqa: E402

MIN_PART_FLOOR = 3      # points: the fewest mesh points in one part of a split (a one-point capsule has zero volume); also at least MIN_PART_FRACTION of the points
MIN_PART_FRACTION = 0.05
SPLIT_FRACTIONS = np.linspace(0.2, 0.8, 25)


def quat_to_mat(q):
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, np.asarray(q, dtype=float))
    return out.reshape(3, 3)


def mesh_points_in_link_frame(m, side, k):
    """All vertices of the link's collision mesh, in the link body frame (the link is rigid to its body)."""
    gname = f"openarm_{side}_link{k}_collision"
    g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, gname)
    if g < 0:
        raise SystemExit(f"robot model has no geom {gname}")
    did = m.geom_dataid[g]
    adr, n = m.mesh_vertadr[did], m.mesh_vertnum[did]
    return m.mesh_vert[adr:adr + n].astype(float) @ quat_to_mat(m.geom_quat[g]).T + m.geom_pos[g]


def seg_dist(P, A, B):
    AB = B - A
    L2 = max(float(AB @ AB), 1e-18)
    t = np.clip((P - A) @ AB / L2, 0.0, 1.0)
    return np.linalg.norm(P - (A + t[:, None] * AB), axis=1)


def outside(P, caps):
    """Signed distance of each point to the union of the capsules: min over capsules of (|p - segment| - r). Positive = outside."""
    return np.stack([seg_dist(P, A, B) - r for A, B, r in caps], axis=0).min(axis=0)


def fit_capsule(P, steps=20000):
    """The smallest-radius capsule (free ends) enclosing P: Nelder-Mead on the ends (the radius is the largest distance of a point)."""
    from scipy.optimize import minimize
    c = P.mean(axis=0)
    _, _, Vt = np.linalg.svd(P - c, full_matrices=False)
    u = Vt[0]
    t = (P - c) @ u
    x0 = np.r_[c + t.min() * u, c + t.max() * u]
    f = lambda x: float(seg_dist(P, x[:3], x[3:]).max())
    res = minimize(f, x0, method="Nelder-Mead", options={"xatol": 1e-10, "fatol": 1e-12, "maxfev": steps, "maxiter": steps})
    x = res.x if f(res.x) <= f(x0) else x0
    return x[:3], x[3:], f(x)


def fit_two_guarded(P):
    """Two capsules, each enclosing its own share of P (consecutive groups along the principal axis, at least MIN_PART points each).
    The split with the least total volume wins. Every point is in one group, so the pair encloses P."""
    c = P.mean(axis=0)
    _, _, Vt = np.linalg.svd(P - c, full_matrices=False)
    order = np.argsort((P - c) @ Vt[0])
    n = len(P)
    min_part = max(MIN_PART_FLOOR, int(np.ceil(MIN_PART_FRACTION * n)))
    best = None
    for frac in SPLIT_FRACTIONS:
        k = int(round(frac * n))
        parts = [P[order[:k]], P[order[k:]]]
        if any(len(p) < min_part for p in parts):
            continue
        caps = [fit_capsule(p) for p in parts]
        vol = sum(np.pi * r ** 2 * (np.linalg.norm(B - A) + 4.0 / 3.0 * r) for A, B, r in caps)
        if best is None or vol < best[0]:
            best = (vol, caps)
    if best is None:
        raise SystemExit(f"no split of {n} points leaves {min_part} points in each part")
    return best[1]


def capsule_entry(sid, side, part, body, A, B, r, geoms, segment, note):
    return {"id": sid, "arm": side, "part": part, "kind": "capsule", "frame": body,
            "ends_local": [[float(v) for v in A], [float(v) for v in B]], "ends_body": [body, body],
            "radius": float(r), "geoms": geoms, "note": note, "segment": segment}


def ends_of(sp):
    return np.array(sp["ends_local"][0], float), np.array(sp["ends_local"][1], float), float(sp["radius"])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--in", dest="src", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    m = load_robot_only_model()
    fp = robot_fingerprint(m)
    doc = json.loads(Path(args.src).read_text(encoding="utf-8"))
    if doc["fingerprint"] != fp:
        raise SystemExit("the shapes file was built for another robot model")
    if doc["shapes_fingerprint"] != shapes_fingerprint(fp, doc["shapes"]):
        raise SystemExit("the shapes file does not match its shapes_fingerprint")
    shapes = doc["shapes"]
    by_id = {s["id"]: i for i, s in enumerate(shapes)}
    renames = {}                  # old id -> [new ids] for the never-close carry
    replace = {}                  # index of the old entry -> list of new entries (in place)

    # left link 1: keep 1_1 and 1_3, split the residual (mesh points they do not cover) into two capsules
    P = mesh_points_in_link_frame(m, "left", 1)
    i11, i12, i13 = (by_id[f"left_link1_{j}"] for j in (1, 2, 3))
    keep = [ends_of(shapes[i11]), ends_of(shapes[i13])]
    R = P[outside(P, keep) > 0.0]
    mid = fit_two_guarded(R)
    base = shapes[i12]
    new_mid = [capsule_entry(f"left_link1_{2 + j}", "left", "link1", base["frame"], A, B, r, base["geoms"], base["segment"],
                             f"capsule {2 + j} of 4 on link 1 (own frame, SF-18; M800: the old middle capsule, now two)")
               for j, (A, B, r) in enumerate(mid)]
    last = dict(shapes[i13])
    last["id"], last["note"] = "left_link1_4", "capsule 4 of 4 on link 1 (own frame, SF-18; M800: the old capsule 3, renamed)"
    replace[i11] = [shapes[i11]]
    replace[i12] = new_mid
    replace[i13] = [last]
    renames["left_link1_1"] = ["left_link1_1"]
    renames["left_link1_2"] = ["left_link1_2", "left_link1_3"]
    renames["left_link1_3"] = ["left_link1_4"]
    link_fit_new = {"left": {"link1": {"count": 4, "residual_points": int(len(R))}}}

    # link 2, both arms: the one capsule becomes two, fitted to the link 2 mesh points
    for side in ("left", "right"):
        P2 = mesh_points_in_link_frame(m, side, 2)
        i2 = by_id[f"{side}_link2"]
        base = shapes[i2]
        two = fit_two_guarded(P2)
        new2 = [capsule_entry(f"{side}_link2_{j}", side, "link2", base["frame"], A, B, r, base["geoms"], base["segment"],
                              f"capsule {j} of 2 on link 2 (own frame, SF-18; M800: two capsules, was one)")
                for j, (A, B, r) in enumerate(two, start=1)]
        replace[i2] = new2
        renames[f"{side}_link2"] = [f"{side}_link2_1", f"{side}_link2_2"]
        link_fit_new.setdefault(side, {})["link2"] = {"count": 2, "points": int(len(P2))}

    out_shapes = []
    for i, s in enumerate(shapes):
        out_shapes.extend(replace.get(i, [s]))
    ids = [s["id"] for s in out_shapes]
    if len(set(ids)) != len(ids):
        raise SystemExit("duplicate shape ids after the patch")

    # link_fit report: the changed links (radii and volumes as the build tool writes them)
    lf = doc["link_fit"]
    for side in ("left", "right"):
        for k in (1, 2):
            if side == "left" and k == 1 or k == 2:
                pieces = [s for s in out_shapes if s["arm"] == side and s["part"] == f"link{k}"]
                if not pieces:
                    continue
                vol = 0.0
                radii = []
                for s in pieces:
                    A, B, r = ends_of(s)
                    vol += np.pi * r ** 2 * (np.linalg.norm(B - A) + 4 / 3 * r)
                    radii.append(r)
                lf[side][f"link{k}"] = {"count": len(pieces), "radii": radii, "volume_m3": float(vol)}
    doc["shapes"] = out_shapes
    doc["link_fit"] = lf
    doc["shapes_fingerprint"] = shapes_fingerprint(fp, out_shapes)

    # never-close: carry the pairs of the changed ids to the new ids (by geometry, see the docstring)
    def remap(pairs):
        out, seen = [], set()
        for p in pairs:
            for a in renames.get(p["a"], [p["a"]]):
                for b in renames.get(p["b"], [p["b"]]):
                    if a == b:
                        raise SystemExit(f"a pair maps onto one shape: {p['a']} {p['b']}")
                    if a not in ids or b not in ids:
                        raise SystemExit(f"never-close id {a} or {b} is not a shape of the new file")
                    key = frozenset((a, b))
                    if key in seen:
                        continue
                    seen.add(key)
                    q = dict(p)
                    q["a"], q["b"] = a, b
                    out.append(q)
        return out

    merged_old = doc["never_close_pairs"]
    if merged_old.get("model_fingerprint") != fp:
        raise SystemExit("the merged never-close list was built for another robot model")
    pairs_before = len(merged_old["pairs"])
    pairs = remap(merged_old["pairs"])
    merged = {k: v for k, v in merged_old.items() if k not in ("pairs", "fingerprint")}
    merged["pairs"] = pairs
    merged["fingerprint"] = never_close_fingerprint(fp, pairs)
    merged["m800"] = {"pairs_before": pairs_before, "pairs_after": len(pairs), "renames": renames,
                      "rule": "pairs of a changed link carried to its new capsules by geometry (same real geoms)"}
    doc["never_close_pairs"] = merged
    plain = doc["never_close"]
    plain["pairs"] = remap(plain.get("pairs", []))
    doc["build"] = dict(doc.get("build", {}), m800="tools/patch_filter_links.py: left link 1 middle capsule split in two, link 2 two capsules on both arms")

    out = Path(args.out)
    tmp = out.with_suffix(out.suffix + ".tmp")
    tmp.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, out)
    print(f"shapes {len(shapes)} -> {len(out_shapes)}; merged never-close pairs {pairs_before} -> {len(pairs)}; plain {len(plain['pairs'])}")
    print(f"left link1 residual points {len(R)} of {len(P)}; new link1 middle radii {[round(r * 1000, 2) for *_, r in mid]} mm")
    for side in ("left", "right"):
        print(f"{side} link2 radii {[round(float(s['radius']) * 1000, 2) for s in out_shapes if s['arm'] == side and s['part'] == 'link2']} mm")
    print(f"wrote {out} (temporary file renamed; the caller checks it before it replaces the shapes file)")


if __name__ == "__main__":
    main()
