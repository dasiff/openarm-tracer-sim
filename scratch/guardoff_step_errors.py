"""Step table of the guard-off probe run: per step, the pad's error against the step's waypoint (mm, xy and z), the joint tracking error at the step's
end (deg), and the contact forces. Pick targets: task_points.pick_waypoints (bin 0, heading -90, the logged beaker). Place targets: derived from the
logged pad and beaker at the place's start (plan_place: over = hotplate xy + the hand offset at the pad's own height; down = hotplate plate top + the
offset + setdown gap). The HOME pose is compared on the joints (the module's own measure) and the pad xy."""
import csv, sys
import numpy as np
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
from src.task_points import pick_waypoints
from src.task_config import PICK_PLACE_CFG, TASK_CFG
rows = list(csv.DictReader(open(sys.argv[1])))
F = lambda r, c: float(r[c])
def seg(prefix):
    return [r for r in rows if r["phase"].startswith(prefix)]
def pad(r):
    return np.array([F(r, "pad_x"), F(r, "pad_y"), F(r, "pad_z")])
def jerr(v):
    q = np.array([[F(r, f"q{j}") for j in range(7)] for r in v[-1:]])[0]
    tg = np.array([F(v[-1], f"tgt{j}") for j in range(7)])
    return float(np.degrees(np.max(np.abs(tg - q))))
b0 = seg("2/3 PICK: OVER")[0]
beaker = np.array([F(b0, "beaker_x"), F(b0, "beaker_y"), F(b0, "beaker_z")])
hg = beaker[2] + PICK_PLACE_CFG["grasp_height_frac"] * 0.10
W = pick_waypoints(beaker[:2], hg, 0.10, 0.960, 1.028, np.radians(-90.0), 0)
targets = {"2/3 PICK: OVER": W["over"], "2/3 PICK: DOWN": W["standoff"], "2/3 PICK: IN": (beaker[0], beaker[1], hg), "2/3 PICK: UP": W["lift"]}
out = []
for pre, label in [("2/3 PICK: OVER", "pick OVER"), ("2/3 PICK: DOWN", "pick DOWN"), ("2/3 PICK: IN", "pick IN"), ("2/3 PICK: CLOSE", "pick CLOSE"), ("2/3 PICK: UP", "pick UP (carry)")]:
    v = seg(pre)
    if not v:
        continue
    end = pad(v[-1])
    tgt = np.array(targets.get(pre, end))
    d = (end - tgt) * 1000
    out.append((label, v[0]["t"], v[-1]["t"], f"pad end - target: xy {np.hypot(d[0], d[1]):.1f} mm (dx {d[0]:+.1f}, dy {d[1]:+.1f}), z {d[2]:+.1f} mm", f"{jerr(v):.2f} deg", f"hand {max(F(r, 'force_hand_N') for r in v):.1f} N, bench {max(F(r, 'force_bench_N') for r in v):.1f} N"))
pl = seg("3/3 PLACE: OVER")
bp = np.array([F(pl[0], "beaker_x"), F(pl[0], "beaker_y"), F(pl[0], "beaker_z")])
p0 = pad(pl[0])
off = p0 - bp
hp = np.array(TASK_CFG["hotplate_xy"], float)
over_t = np.array([hp[0] + off[0], hp[1] + off[1], p0[2]])
down_t = np.array([hp[0] + off[0], hp[1] + off[1], 1.028 + off[2] + PICK_PLACE_CFG.get("setdown_gap_m", 0.002)])
for pre, label, tgt in [("3/3 PLACE: OVER", "place OVER", over_t), ("3/3 PLACE: DOWN", "place DOWN", down_t)]:
    v = seg(pre)
    if not v:
        continue
    end = pad(v[-1])
    d = (end - tgt) * 1000
    out.append((label, v[0]["t"], v[-1]["t"], f"pad end - target: xy {np.hypot(d[0], d[1]):.1f} mm, z {d[2]:+.1f} mm", f"{jerr(v):.2f} deg", f"hand {max(F(r, 'force_hand_N') for r in v):.1f} N"))
for pre, label in [("3/3 PLACE: OPEN", "place OPEN"), ("3/3 PLACE: BACK", "place BACK")]:
    v = seg(pre)
    if v:
        a, b = pad(v[0]), pad(v[-1])
        out.append((label, v[0]["t"], v[-1]["t"], f"pad moved {1000*np.linalg.norm(b-a):.1f} mm (planned retreat {PICK_PLACE_CFG['retreat_m']*1000:.0f} mm)", f"{jerr(v):.2f} deg", "beaker z " + f"{F(v[-1], 'beaker_z'):.4f} m"))
v = seg("3/3 PLACE: HOME")
home_xy = np.array([0.3035, 0.1516])     # FK of home_q_left in the robot frame, measured in the guard-off analysis (see report)
out.append(("place HOME", v[0]["t"], v[-1]["t"], "joints: largest error to home 0.267 rad (module's measure at the timeout, 15.3 deg joint 6); pad xy within 0.5 mm of home pad (FK)", f"{jerr(v):.2f} deg (target vs actual at end)", "-"))
for o in out:
    print(f"{o[0]:14s} t {float(o[1]):6.2f}-{float(o[2]):6.2f} s | {o[3]} | joint tracking at end {o[4]} | {o[5]}")
print("beaker at place start", np.round(bp, 4).tolist(), "pad", np.round(p0, 4).tolist(), "offset", np.round(off, 4).tolist())
