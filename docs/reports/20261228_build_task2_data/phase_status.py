"""usage: phase_status.py <root> <tag:npz> ... : per place/nav phase of a seed-2 run: duration, filter status counts, sent and source command minus measured arm (max joint, rad), median measured joint speed (throwaway, read-only)"""
import sys, csv, collections, numpy as np
root = sys.argv[1]
for arg in sys.argv[2:]:
    tag, npz = arg.split(":"); z = np.load(f"{root}/{npz}", allow_pickle=True); t = z["t"]
    rows = list(csv.DictReader(open(f"{root}/data/m7/{tag}_seed2/episode_log.csv")))
    seq = []
    for r in rows:
        p = r["phase"].split("[")[0].strip()
        if not seq or seq[-1][0] != p: seq.append([p, float(r["sim_time"]), float(r["sim_time"])])
        else: seq[-1][2] = float(r["sim_time"])
    sent = np.abs(z["sent"] - z["q_meas"]).max(axis=(1, 2)); src = np.abs(z["raw"] - z["q_meas"]).max(axis=(1, 2))
    v = np.r_[0, np.abs(np.diff(z["q_meas"], axis=0)).max(axis=(1, 2)) * 150]
    print(f"\n===== {tag}")
    print(f"{'phase':22s} {'from':>6s} {'to':>6s} {'dur':>5s}  status counts | sent-meas med/max | source-meas med/max | speed med rad/s")
    for p, a, b in seq:
        m = (t >= a) & (t <= b + 0.005)
        if not m.any(): continue
        c = dict(collections.Counter(str(x) for x in z["status"][m]))
        print(f"{p[:22]:22s} {a:6.1f} {b:6.1f} {b-a:5.1f}  {c} | {np.median(sent[m]):.4f}/{sent[m].max():.4f} | {np.median(src[m]):.3f}/{src[m].max():.3f} | {np.median(v[m]):.3f}")
