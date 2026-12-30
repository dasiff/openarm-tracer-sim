"""usage: gap_decompose.py <root> <run_npz> <seed_dir> <obs_json> <t0> <t1>: link 6 to the hotplate, the filter's gap and the true distance, step by step (read-only, no simulation; throwaway)
Rows (all left_link6, per tick, then median/min/max over the window):
  logged   the filter's own worst_gap (at the RAW command)
  A        capsule (radius 38 mm, filter's robot_shapes.json) at the RAW command, filter's hotplate box at the ESTIMATED position  (should reproduce 'logged')
  B        same, hotplate box at the TRUE position                      -> A-B: the hotplate position error
  C        capsule at the MEASURED joints, true box                      -> B-C: raw command vs where the arm really is
  D        true link 6 collision mesh at the measured joints (MuJoCo mj_geomDistance), the filter's box at the true position -> C-D: capsule vs mesh
  E        same mesh, the TRUE two-box hotplate (base 0.18x0.18x0.06 plus plate 0.15x0.15 on top) -> D-E: filter's box vs the true hotplate shape
  obs      the observer's logged true distance (mesh vs the true hotplate geoms, from the simulator's own state)  (should reproduce E)"""
import sys, json, csv, numpy as np, mujoco
root, npz, sdir, obsf, t0, t1 = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4], float(sys.argv[5]), float(sys.argv[6])
sys.path.insert(0, root)
from src.safety_filter.robot_model import load_robot_only_model, ROBOT_XML
from src.safety_filter.shapes import RobotShapes, RobotState
from src.safety_filter import geometry as G
from src.safety_filter.config import OBJECT_CATALOG
z = np.load(npz, allow_pickle=True); t = z["t"]
model = load_robot_only_model()
rs = RobotShapes(model, f"{root}/data/safety_filter/robot_shapes.json")
def state(i, arms):
    b = z["base"][i]; f = z["fingers"][i]
    return RobotState(base_xyz=tuple(b[:3]), base_quat=tuple(b[3:7]), pedestal_m=float(z["pedestal"][i]), q_left=tuple(arms[0]), q_right=tuple(arms[1]), finger_left=float(f[0]), finger_right=float(f[1]))
# the filter's hotplate: catalogue box half (0.09, 0.09, 0.034), entry at the centre of the TOP face (world.py line 96-99)
H = np.array(OBJECT_CATALOG["hotplate"]["half_m"])
def filt_box(entry_xyz): return np.asarray(entry_xyz, float) + np.array([0, 0, H[2]])   # reproduces the logged gap to 0.0 mm: the filter puts the box centre one half height ABOVE the fused entry z (0.96 m = the bench top, the hotplate's bottom)
TRUE_TOP = np.array([0.8, 0.66, 0.96]); R3 = np.eye(3)   # the true hotplate bottom centre (the entry z the filter uses)
kr = [r for r in csv.DictReader(open(f"{sdir}/perception_kinds_log.csv")) if r["kind"] == "hotplate" and r["fused_x_m"] != ""]
kt = np.array([float(r["sim_time_s"]) for r in kr]); kf = np.array([[float(r["fused_x_m"]), float(r["fused_y_m"]), float(r["fused_z_m"])] for r in kr])
o = json.load(open(obsf)); ot = np.array(o["t"]); od = np.array(o["dist"]["left|link6|hotplate"], float)
# MuJoCo: the robot-only model plus the true hotplate geoms (two boxes) and, for D, the filter's box at the true position
spec = mujoco.MjSpec.from_file(str(ROBOT_XML))
from src.battery import add_battery; from src.head import add_head; from src import robot_specs
add_battery(spec, robot_specs.BATTERY_SPECS); add_head(spec)
wb = spec.worldbody
def addbox(name, centre, half):
    b = wb.add_body(name=name, pos=list(centre)); g = b.add_geom(name=name + "_g", type=mujoco.mjtGeom.mjGEOM_BOX, size=list(half), contype=1, conaffinity=1); return g
addbox("t_base", [0.8, 0.66, 0.96 + 0.03], [0.09, 0.09, 0.03]); addbox("t_plate", [0.8, 0.66, 0.96 + 0.064], [0.075, 0.075, 0.004]); addbox("f_box", [0.8, 0.66, 0.96 + 0.034], list(H))
m2 = spec.compile(); d2 = mujoco.MjData(m2)
g_l6 = [g for g in range(m2.ngeom) if (mujoco.mj_id2name(m2, mujoco.mjtObj.mjOBJ_BODY, m2.geom_bodyid[g]) or "") == "openarm_left_link6" and m2.geom_contype[g] + m2.geom_conaffinity[g] > 0]
gid = lambda n: mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_GEOM, n)
def mj_dist(i, arms, geoms):
    st = state(i, arms)
    q = m2.qpos0.copy()
    jn = lambda n: m2.jnt_qposadr[mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_JOINT, n)]
    # the free joint of the robot base and the pedestal / arm joints, by name from RobotShapes' own addresses (same model layout)
    q[:] = rs._qbuf if False else q
    return None
# simpler: copy RobotShapes' qpos layout (same model structure, extra bodies are static, no joints) 
def mj_geom_dist(i, arms, geoms):
    rs.set_state(state(i, arms)); d2.qpos[:len(rs.data.qpos)] = rs.data.qpos; mujoco.mj_kinematics(m2, d2)
    best = 9.0; fromto = np.zeros(6)
    for a in g_l6:
        for b in geoms:
            best = min(best, mujoco.mj_geomDistance(m2, d2, a, b, 0.5, fromto))
    return best
ids = np.where((t >= t0) & (t <= t1))[0][::7]
rows = []
for i in ids:
    j = int(np.argmin(abs(kt - t[i]))); est = kf[j]
    raw, meas = z["raw"][i], z["q_meas"][i]
    def cap_gap(arms, centre):
        sh = rs.place(state(i, arms)); c = next(s for s in sh if s.id == "left_link6")
        return G.capsule_box(c.a, c.b, c.r, centre, R3, H).gap
    A = cap_gap(raw, filt_box(est)); B = cap_gap(raw, filt_box(TRUE_TOP)); C = cap_gap(meas, filt_box(TRUE_TOP))
    D = mj_geom_dist(i, meas, [gid("f_box_g")]); E = mj_geom_dist(i, meas, [gid("t_base_g"), gid("t_plate_g")])
    ob = od[int(np.argmin(abs(ot - t[i])))]
    rows.append((t[i], 1e3*float(z["worst_gap"][i]), 1e3*A, 1e3*B, 1e3*C, 1e3*D, 1e3*E, 1e3*ob, 1e3*np.linalg.norm((est - TRUE_TOP)[:2]), 1e3*np.linalg.norm(raw[0]-meas[0]), 1e3*float(z["worst_margin"][i])))
R = np.array(rows)
names = ["t","logged","A raw,cap,est box","B raw,cap,true box","C meas,cap,true box","D meas,mesh,filter box(true pos)","E meas,mesh,true hotplate","obs true dist","est-true xy err","|raw-meas| left joints (rad x1000)","margin"]
print("ticks used", len(R), "window", t0, t1)
for k in range(1, len(names)):
    print(f"{names[k]:36s} median {np.median(R[:,k]):7.1f}  min {R[:,k].min():7.1f}  max {R[:,k].max():7.1f}")
print("steps (median): logged-A %.1f | A-B (hotplate position error) %.1f | B-C (raw command vs measured arm) %.1f | C-D (capsule vs mesh, filter box) %.1f | D-E (filter's box vs the true hotplate shape) %.1f | E-obs %.1f"%tuple(np.median(R[:,a]-R[:,b]) for a,b in ((1,2),(2,3),(3,4),(4,5),(5,6),(6,7))))
print("first/last tick rows:"); 
for r in (R[0], R[len(R)//2], R[-1]): print(" ", " ".join(f"{v:7.1f}" for v in r))
