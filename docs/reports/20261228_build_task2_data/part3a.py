"""usage: part3a.py <root> <tag> <seed> <t0> <t1>: hotplate looks in [t0, t1] from the saved logs; offline re-run of the locator and edge fit on the SAVED box and camera pose (no simulation). throwaway"""
import sys, csv, json, math, numpy as np
sys.path.insert(0, ".")
from src.task_config import PERCEPTION_CFG
from src.perception.locator import locate, known_footprint, known_height
from src.perception.visible_features import visible_fix, model_edges, _project
from src import robot_specs
root, tag, seed, t0, t1 = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
spec = next(c for c in robot_specs.CAMERA_SPECS if c["name"] == "eagle_cam"); W, H = (int(v) for v in spec["resolution"]); FOVY = float(spec["fovy"])
d = f"{root}/data/m7/{tag}_seed{seed}"
kr = [r for r in csv.DictReader(open(f"{d}/perception_kinds_log.csv")) if r["kind"] == "hotplate"]
pl = list(csv.DictReader(open(f"{d}/perception_log.csv"))); pcap = np.array([float(r["camera_capture_t_s"]) if r["camera_capture_t_s"] not in ("", "nan") else np.nan for r in pl])
ep = list(csv.DictReader(open(f"{d}/episode_log.csv"))); et = np.array([float(r["sim_time"]) for r in ep])
def cam_R(fwd):
    f = np.asarray(fwd, float); f /= np.linalg.norm(f); right = np.cross(f, [0, 0, 1.0]); right /= np.linalg.norm(right); up = np.cross(right, f)
    return np.stack([right, up, -f], axis=1)
fp, hh = known_footprint("hotplate"), known_height("hotplate"); coef = float(PERCEPTION_CFG["box_bias_coef"])
print(f"{tag} seed {seed}: footprint {fp} height {hh}; columns: t | look err mm, claimed look sd mm (locate) | edge fit: used edges, shift mm, fit err mm, fit sd mm | box seen vs model box of the TRUE plate (edge residuals px: u0,v0,u1,v1; + = seen edge inside the model box) | beaker box overlap of the plate's box | fused err/sd mm")
for r in kr:
    t = float(r["sim_time_s"])
    if not (t0 <= t <= t1): continue
    cap = float(r["capture_t_s"]); k = int(np.nanargmin(np.abs(pcap - cap))) if np.isfinite(pcap).any() else None
    if k is None or abs(pcap[k] - cap) > 0.002: print(f"t={t:.2f}: no camera pose row for capture {cap:.3f}"); continue
    p = pl[k]; cb = np.array([float(p["camera_x_m"]), float(p["camera_y_m"]), float(p["camera_z_m"])]); Rb = cam_R([float(p["camera_fwd_x"]), float(p["camera_fwd_y"]), float(p["camera_fwd_z"])])
    ct = np.array([float(p["oracle_camera_x_m"]), float(p["oracle_camera_y_m"]), float(p["oracle_camera_z_m"])]); Rt = cam_R([float(p["oracle_camera_fwd_x"]), float(p["oracle_camera_fwd_y"]), float(p["oracle_camera_fwd_z"])])
    box = tuple(float(r[c]) for c in ("box_u0_px", "box_v0_px", "box_u1_px", "box_v1_px")); sp = float(r["sigma_px"])
    tp = np.array([float(r["oracle_x_m"]), float(r["oracle_y_m"])]); sz = float(r["oracle_z_m"])
    cam_b = (cb, Rb, FOVY, W, H); cam_t = (ct, Rt, FOVY, W, H)
    hit = locate(((box[0]+box[2])/2, (box[1]+box[3])/2) if False else (float(r["center_u_px"]), float(r["center_v_px"])), sp, cb, Rb, FOVY, W, H, sz, hh, fp, coef)
    fix = None
    if hit is not None:
        try: fix = visible_fix(box, sp, sp * 0.5, cb, Rb, FOVY, W, H, sz, hh, fp, coef, hit[0][:2], PERCEPTION_CFG["visible_feature_tol_px"], PERCEPTION_CFG["visible_feature_max_shift_m"], PERCEPTION_CFG["visible_feature_min_edges"], cfg=PERCEPTION_CFG, hidden_extra=None, occ_px=0.0)
        except Exception as e: fix = None
    me = model_edges(tp, sz, ct, Rt, FOVY, W, H, hh, fp)
    res = [box[0]-me[0], box[1]-me[1], me[2]-box[2], me[3]-box[3]] if me is not None else None
    # beaker (true) projected box, from the episode log
    j = int(np.searchsorted(et, cap)); bx, by, bz = (float(ep[j][c]) for c in ("beaker_x", "beaker_y", "beaker_z"))
    bk = model_edges(np.array([bx, by]), bz, ct, Rt, FOVY, W, H, 0.10, 0.035)
    ov = ""
    if me is not None and bk is not None:
        iu = max(0, min(me[2], bk[2]) - max(me[0], bk[0])); iv = max(0, min(me[3], bk[3]) - max(me[1], bk[1])); ov = f"{100*iu*iv/max(1e-9,(me[2]-me[0])*(me[3]-me[1])):.0f}% of the plate's box"
    fx = "no fix" if fix is None else f"edges {','.join(fix.edges)} shift {1000*fix.shift_m:.1f} err {1000*np.linalg.norm(np.array(fix.pos[:2])-tp):.1f} sd {1000*fix.sigma_m:.1f}"
    lk = "no hit" if hit is None else f"{1000*np.linalg.norm(np.array(hit[0][:2])-tp):.1f}, {1000*hit[1]:.1f}"
    print(f"t={t:6.2f} | logged look err {1000*float(r['error_xy_m']):5.1f} sd {1000*float(r['sigma_m']):5.1f} (recomputed box-centre {lk}) | {fx} | resid {None if res is None else [round(x,1) for x in res]} | beaker covers {ov} | fused {1000*float(r['fused_error_xy_m']):.1f}/{1000*float(r['fused_sigma_m']):.1f} {r['fused_status']}")
