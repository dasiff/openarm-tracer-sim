"""Enclosure proof for the safety filter's arm link shapes (M800, Dec 14 run item 1): every collision-mesh vertex of each arm link
lies inside the union of that link's capsules in the filter's file.

For each side and each link 1..6: the link's collision mesh vertices (all of them, not only the convex hull; MuJoCo collides with the
hull, and the hull is inside the mesh's vertex set) are taken in the link body's own frame, where the link is rigid, so one check is
exact for every pose. For each vertex p, the distance outside the union is max(0, min over the link's capsules of (|p - segment| - r)).
The reported number is the maximum over the vertices (0 means every vertex is inside some capsule; a value <= 1e-9 counts as 0).

Compared: the old file (git dbbc47e, data/safety_filter/robot_shapes.json before M800) and the new one (the path given with --new).
Also checked: the shapes that did not change (every shape not on a changed link) are identical in the two files.

Exit 0 only if every NEW link shape encloses its mesh (max outside <= 1e-9) and the unchanged shapes are identical.

Usage: python experiments/filter_shape_enclosure_check.py --old OLD.json --new NEW.json [--out OUT.json]
   (through experiments/run_capped.sh: it loads the robot-only MuJoCo model; no stepping)
"""

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.safety_filter.robot_model import load_robot_only_model, robot_fingerprint  # noqa: E402
from src.safety_filter.shapes import shapes_fingerprint  # noqa: E402

SIDES = ("left", "right")
LINKS = range(1, 7)
TOL = 1e-9
CHANGED_LINKS = {("left", 1), ("left", 2), ("right", 2)}   # M800: the links whose capsules changed (mirror rule: left link 2 with right link 2)


def quat_to_mat(q):
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, np.asarray(q, dtype=float))
    return out.reshape(3, 3)


def mesh_vertices_in_link_frame(m, side, k):
    """All vertices of the link's collision mesh, in the link body frame."""
    gname = f"openarm_{side}_link{k}_collision"
    g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, gname)
    if g < 0:
        raise SystemExit(f"robot model has no geom {gname}")
    did = m.geom_dataid[g]
    if did < 0:
        raise SystemExit(f"geom {gname} is not a mesh")
    adr, n = m.mesh_vertadr[did], m.mesh_vertnum[did]
    V = m.mesh_vert[adr:adr + n].astype(float)
    return V @ quat_to_mat(m.geom_quat[g]).T + m.geom_pos[g]


def seg_dist(P, A, B):
    AB = B - A
    L2 = max(float(AB @ AB), 1e-18)
    t = np.clip((P - A) @ AB / L2, 0.0, 1.0)
    return np.linalg.norm(P - (A + t[:, None] * AB), axis=1)


def max_outside(P, caps):
    """The largest distance of a point of P outside the union of the capsules (A, B, r)."""
    signed = np.stack([seg_dist(P, A, B) - r for A, B, r in caps], axis=0).min(axis=0)
    return float(max(0.0, signed.max()))


def link_capsules(doc, side, k):
    """The capsules of one link (ends and radius in the link frame) from a shapes file."""
    out = []
    for sp in doc["shapes"]:
        if sp["kind"] == "capsule" and sp["arm"] == side and sp["part"] == f"link{k}":
            A, B = (np.array(e, float) for e in sp["ends_local"])
            out.append((A, B, float(sp["radius"]), sp["id"]))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--old", required=True)
    ap.add_argument("--new", required=True)
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    m = load_robot_only_model()
    fp = robot_fingerprint(m)
    old = json.loads(Path(args.old).read_text(encoding="utf-8"))
    new = json.loads(Path(args.new).read_text(encoding="utf-8"))
    for name, doc in (("old", old), ("new", new)):
        if doc["fingerprint"] != fp:
            raise SystemExit(f"{name} file was built for another robot model")
        if doc["shapes_fingerprint"] != shapes_fingerprint(fp, doc["shapes"]):
            raise SystemExit(f"{name} file: shapes_fingerprint does not match its shapes")
    rows, ok = [], True
    for side in SIDES:
        for k in LINKS:
            P = mesh_vertices_in_link_frame(m, side, k)
            oc = [(A, B, r) for A, B, r, _ in link_capsules(old, side, k)]
            nc_ids = link_capsules(new, side, k)
            nc = [(A, B, r) for A, B, r, _ in nc_ids]
            o_out, n_out = max_outside(P, oc), max_outside(P, nc)
            enc = n_out <= TOL
            ok = ok and enc
            rows.append({"side": side, "link": k, "mesh_vertices": int(len(P)),
                         "old_capsules": len(oc), "old_max_outside_m": o_out,
                         "new_capsules": len(nc), "new_ids": [i for *_, i in nc_ids],
                         "new_max_outside_m": n_out, "new_encloses": bool(enc), "changed": (side, k) in CHANGED_LINKS})
            print(f"{side:5s} link{k}: mesh vertices {len(P):4d}  old {len(oc)} capsules max outside {o_out * 1000:.6f} mm"
                  f"  |  new {len(nc)} capsules max outside {n_out * 1000:.6f} mm  {'ENCLOSES' if enc else 'NOT ENCLOSED'}")
    # the shapes that are not on a changed link must be identical in the two files
    def key(sp):
        return json.dumps(sp, sort_keys=True)
    changed_ids = {s["id"] for s in old["shapes"] if s["arm"] in SIDES and s["part"].startswith("link") and s["part"][4:].isdigit()
                   and (s["arm"], int(s["part"][4:])) in CHANGED_LINKS}
    old_rest = [key(s) for s in old["shapes"] if s["id"] not in changed_ids]
    new_rest = [key(s) for s in new["shapes"] if not (s["arm"] in SIDES and s["part"].startswith("link") and s["part"][4:].isdigit()
                                                      and (s["arm"], int(s["part"][4:])) in CHANGED_LINKS)]
    same_rest = old_rest == new_rest
    ok = ok and same_rest
    print(f"shapes not on a changed link identical in both files: {same_rest} ({len(new_rest)} shapes)")
    print(f"ALL NEW LINK SHAPES ENCLOSE THEIR MESHES: {ok}")
    if args.out:
        Path(args.out).write_text(json.dumps({"tolerance_m": TOL, "rows": rows, "unchanged_identical": same_rest, "all_enclose": ok},
                                             indent=1) + "\n", encoding="utf-8")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
