"""Throwaway (outside the repo): replays the hotplate reads of a recorded run through the real PerceptionFusion with the box-centre bias term in four versions.
usage: replay_fusion.py <run_dir> [...]   as_is must reproduce the logged fused estimate and sigma (checked); the other versions change only sigma and floor of each read."""
import sys, csv, math, numpy as np
sys.path.insert(0, "/home/vboxuser/projects/ot-hotplate-camera")
from src.perception.fusion import PerceptionFusion, Sighting
from src.perception.locator import footprint_along
from src.task_config import PERCEPTION_CFG
COEF = float(PERCEPTION_CFG["box_bias_coef"]); H = 0.068; FOOT = (0.09, 0.09)
def run(d):
    rows = [r for r in csv.DictReader(open(f"{d}/perception_kinds_log.csv")) if r["kind"] == "hotplate"]
    pl = {round(float(r["camera_capture_t_s"]), 3): r for r in csv.DictReader(open(f"{d}/perception_log.csv"))}
    out = {}
    for variant, scale in (("as_is", None), ("removed", 0.0), ("literal_x_r", "r"), ("scaled_r2", "r2")):
        fu = PerceptionFusion(PERCEPTION_CFG); res = []
        for r in rows:
            c = pl.get(round(float(r["capture_t_s"]), 3))
            if c is None: continue
            cam = np.array([float(c["camera_x_m"]), float(c["camera_y_m"]), float(c["camera_z_m"])]); fwd = np.array([float(c["camera_fwd_x"]), float(c["camera_fwd_y"]), float(c["camera_fwd_z"])])
            pos = np.array([float(r["located_x_m"]), float(r["located_y_m"]), float(r["located_z_m"])]); sig = float(r["sigma_m"])
            mid = pos + np.array([0, 0, 0.5 * H]); v = mid - cam; v = v / np.linalg.norm(v); t = (mid[2] - cam[2]) / v[2]
            rr = footprint_along(FOOT, v[:2]); b = COEF * rr / t                   # the as-is bias term of this read (m), as locator.py:201
            bv = b if scale is None else (0.0 if scale == 0.0 else b * (rr if scale == "r" else rr / 0.035))
            pix2 = max(sig * sig - b * b, (0.25 * sig) ** 2)                       # pixel-only part (the larger axis of the fit covariance ~ quadrature sum)
            sig_v = math.sqrt(pix2 + bv * bv)
            floor_v = math.sqrt((0.866 * math.sqrt(pix2)) ** 2 + bv * bv)           # detector: offset_sigma_px / sigma_px = 3 / sqrt(9 + 3) = 0.866 (task_config 1257-1258, 1201)
            fu.update([Sighting(label="hotplate", pos=pos, sigma_m=sig_v, floor_m=floor_v)], float(r["sim_time_s"]), cam, fwd)
            o = next(iter(fu.objects.values()))
            res.append((float(r["sim_time_s"]), o.estimate.copy(), o.sigma_m, float(r["fused_sigma_m"]) if r["fused_sigma_m"] else float("nan"), float(r["fused_x_m"]) if r["fused_x_m"] else float("nan"), float(r["fused_y_m"]) if r["fused_y_m"] else float("nan"), sig_v, b, bv))
        out[variant] = res
    return out
TRUE = np.array([0.80, 0.66])
if __name__ == "__main__":
    for d in sys.argv[1:]:
        o = run(d); print("==", d)
        a = o["as_is"]; dev = max(abs(x[2] - x[3]) for x in a if x[3] == x[3]); dpos = max(math.hypot(x[1][0] - x[4], x[1][1] - x[5]) for x in a if x[4] == x[4])
        print(f"  check: as_is replay vs logged fused sigma max diff {1000*dev:.2f} mm, position max diff {1000*dpos:.2f} mm over {len(a)} reads")
        import json
        hand = float(json.load(open(f"{d}/summary.json"))["handoff_time_s"])
        for k, res in o.items():
            pre = [x for x in res if x[0] <= hand] or res[:1]
            t, est, sg = pre[-1][0], pre[-1][1], pre[-1][2]               # the last read before the hand-off to the pick (the estimate the pick starts from)
            e_all = np.array([math.hypot(x[1][0] - TRUE[0], x[1][1] - TRUE[1]) for x in res]); s_all = np.array([x[2] for x in res])
            print(f"  {k:12s} AT HAND-OFF t={t:6.1f}: fused sigma {1000*sg:6.1f} mm, true error {1000*math.hypot(est[0]-TRUE[0], est[1]-TRUE[1]):5.1f} mm, zone 10+3sd {10+3000*sg:6.1f} mm | whole run: fused error <= 1 sd on {100*np.mean(e_all<=s_all):.0f} % of reads, <= 3 sd on {100*np.mean(e_all<=3*s_all):.0f} %, max error/sigma {np.max(e_all/s_all):.2f}")
            t, est, sg = res[-1][0], res[-1][1], res[-1][2]
            err = math.hypot(est[0] - TRUE[0], est[1] - TRUE[1])
            print(f"  {k:12s} last read t={t:6.1f}: fused sigma {1000*sg:6.1f} mm, true error {1000*err:5.1f} mm, error/sigma {err/sg:5.2f}, zone 10+3sd {10+3000*sg:6.1f} mm | mean single-read sigma {1000*np.mean([x[6] for x in res]):5.1f} mm (bias term mean {1000*np.mean([x[8] for x in res]):5.1f} mm)")
