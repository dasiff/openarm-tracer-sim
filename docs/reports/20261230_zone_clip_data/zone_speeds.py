"""usage: zone_speeds.py <root> <tag> <npz> [seed]: per robot part inside the zone round the hotplate, the fastest REQUESTED speed (the step the filter sent,
from the filter recording) and the fastest ACTUAL speed (observer, true simulator speed), and how long / how far the actual speed stays above 0.04 m/s
after entering the zone (throwaway analysis, read-only; row M1102)."""
import os, sys, json, csv
import numpy as np
from pathlib import Path
root, tag, npz = sys.argv[1:4]
seed = sys.argv[4] if len(sys.argv) > 4 else "2"
sys.path.insert(0, root)
from src.safety_filter import config as sfcfg
from src.safety_filter.robot_model import load_robot_only_model
from src.safety_filter.shapes import RobotShapes, RobotState
ZONE = float(os.environ.get("ZONE", 0.0745)); LIM = 0.04
o = json.load(open(f"{root}/data/m7/{tag}_seed{seed}_obs.json")); ot = np.array(o["t"])
z = np.load(f"{root}/{npz}", allow_pickle=True); zt = z["t"]
shapes = RobotShapes(load_robot_only_model(), Path(root) / sfcfg.SHAPES_FILE)
CLASSES = ["link7", "palm", "finger", "link5", "link6"]

def state(k, q):
    b = z["base"][k]
    return RobotState(base_xyz=tuple(b[:3]), base_quat=tuple(b[3:7]), pedestal_m=float(z["pedestal"][k]), q_left=tuple(q[0]), q_right=tuple(q[1]),
                      finger_left=float(z["fingers"][k, 0]), finger_right=float(z["fingers"][k, 1]))

def pts_of(k, q):
    """points of every left-arm part class and the hand frame, for arm poses q at tick k's base/pedestal/fingers."""
    placed = shapes.place(state(k, q))
    out = {c: [] for c in CLASSES}
    for s in placed:
        if s.arm != "left": continue
        for c in CLASSES:
            if s.part == c:
                out[c] += [np.asarray(s.a, float), np.asarray(s.b, float)] if s.kind == "capsule" else [np.asarray(s.centre, float)]
    return {c: np.array(v) for c, v in out.items() if v}, shapes.hand_frame("left")

# requested speed per filter row k: displacement from the pose sent at k-1 to the pose sent at k, over the row time
req = {c: np.full(len(zt), np.nan) for c in CLASSES + ["held_axis_ends", "held_centre"]}
for k in range(1, len(zt)):
    dt = zt[k] - zt[k - 1]
    if dt <= 0: continue
    p0, (h0, R0) = pts_of(k - 1, z["sent"][k - 1]); p1, (h1, R1) = pts_of(k - 1, z["sent"][k])
    for c in p0:
        req[c][k] = np.max(np.linalg.norm(p1[c] - p0[c], axis=1)) / dt
    he = z["held_ends"][k - 1, 0]            # a, b (axis ends of the held beaker, world, at the sensed pose), (r,0,0)
    if not np.isnan(he[0, 0]):
        a, b = he[0], he[1]; Rr = R1 @ R0.T
        mv = lambda p: Rr @ (p - h0) + h1 - p
        req["held_axis_ends"][k] = max(np.linalg.norm(mv(a)), np.linalg.norm(mv(b))) / dt
        req["held_centre"][k] = np.linalg.norm(mv((a + b) / 2)) / dt

rows = list(csv.DictReader(open(f"{root}/data/m7/{tag}_seed{seed}/episode_log.csv")))
ph_t = np.array([float(r["sim_time"]) for r in rows]); ph = [r["phase"] for r in rows]
phase = lambda x: ph[int(np.clip(np.searchsorted(ph_t, x), 0, len(ph) - 1))].split("[")[0].strip()
print(f"tag {tag} seed {seed}; zone {ZONE*1e3:.1f} mm; filter rows {len(zt)}; observer samples {len(ot)}")
print("part | fastest REQUESTED inside zone (m/s, when) | fastest ACTUAL inside zone (m/s, when) | entries | time above 0.04 s | distance above 0.04 m | last time above, after entry s")
keys = [("link7", "left|link7"), ("palm", "left|hand"), ("finger", "left|finger"), ("link5", "left|link5"), ("link6", "left|link6"), ("held_axis_ends", "held|beaker"), ("held_centre", "held|beaker")]
for rk, ok in keys:
    if ok not in o["speed"]: continue
    dk = "held|beaker|hotplate" if ok.startswith("held") else f"{ok.split('|')[0]}|{ok.split('|')[1] if ok.split('|')[1] != 'hand' else 'hand'}|hotplate"
    if dk not in o["dist"]: dk = f"left|{ok.split('|')[1]}|hotplate"
    if dk not in o["dist"]: print(rk, "no distance series", dk); continue
    d = np.array(o["dist"][dk], float); sp = np.array(o["speed"][ok], float)
    inz = d < ZONE
    # requested: filter rows whose time falls in an observer in-zone sample
    idx = np.clip(np.searchsorted(ot, zt), 0, len(ot) - 1)
    zin = inz[idx]
    r = np.where(zin, req[rk], np.nan) if rk in req else None
    rmax = np.nanmax(r) if r is not None and np.any(np.isfinite(r)) else float("nan")
    rt = zt[int(np.nanargmax(r))] if np.isfinite(rmax) else float("nan")
    amax = sp[inz].max() if inz.any() else float("nan"); at = ot[inz][int(np.argmax(sp[inz]))] if inz.any() else float("nan")
    # episodes: contiguous in-zone runs (merge gaps <= 0.5 s)
    ii = np.flatnonzero(inz); eps = np.split(ii, np.flatnonzero(np.diff(ot[ii]) > 0.5) + 1) if len(ii) else []
    tab = tabd = 0.0; last = []
    for e in eps:
        dts = np.diff(ot[e], prepend=ot[e][0]); above = sp[e] > LIM
        tab += float(np.sum(dts[above])); tabd += float(np.sum((sp[e] * dts)[above]))
        last.append(float(ot[e][above][-1] - ot[e][0]) if above.any() else 0.0)
    print(f"{rk:15s}| {rmax:.3f} @ {rt:.2f} [{phase(rt) if np.isfinite(rt) else ''}] | {amax:.3f} @ {at:.2f} [{phase(at) if np.isfinite(at) else ''}] | {len(eps)} | {tab:.2f} | {tabd*1e3:.1f} mm | " + ", ".join(f"{x:.2f}" for x in last))
    if tab > 0:
        above = inz & (sp > LIM); g = np.split(np.flatnonzero(above), np.flatnonzero(np.diff(np.flatnonzero(above)) > 3) + 1)
        for gg in g:
            print(f"      above 0.04 {ot[gg[0]]:.2f}-{ot[gg[-1]]:.2f} s [{phase(ot[gg[0]])}], max {sp[gg].max():.3f}, dist {d[gg].min()*1e3:.0f}-{d[gg].max()*1e3:.0f} mm")
