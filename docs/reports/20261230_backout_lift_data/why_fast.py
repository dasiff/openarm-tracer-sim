"""usage: why_fast.py <root> <tag> <npz> [seed]: parts above 0.04 m/s inside the zone, with the filter's own tool speed/limit at the same times (throwaway, read-only)"""
import sys, json, csv, numpy as np
root, tag, npz = sys.argv[1:4]; seed = sys.argv[4] if len(sys.argv) > 4 else "2"
o = json.load(open(f"{root}/data/m7/{tag}_seed{seed}_obs.json")); t = np.array(o["t"])
z = np.load(f"{root}/{npz}", allow_pickle=True); zt = z["t"]
rows = list(csv.DictReader(open(f"{root}/data/m7/{tag}_seed{seed}/episode_log.csv")))
ph_t = np.array([float(r["sim_time"]) for r in rows]); ph = [r["phase"] for r in rows]
def phase(x): return ph[int(np.clip(np.searchsorted(ph_t, x), 0, len(ph) - 1))].split("[")[0].strip()
import os; ZONE = float(os.environ.get("ZONE", 0.0745))
parts = [k for k in o["speed"] if k.startswith("left|") or k.startswith("held|")]
print("tag", tag, "n obs", len(t), "filter rows", len(zt))
for k in parts:
    cls = k.split("|", 1)[1]
    dk = f"{k}|hotplate" if k.startswith("held") else f"left|{cls}|hotplate"
    if k.startswith("held"): dk = "held|beaker|hotplate"
    if dk not in o["dist"]: continue
    d = np.array(o["dist"][dk], float); sp = np.array(o["speed"][k], float)
    inz = d < ZONE; over = inz & (sp > 0.04)
    print(f"{k}: inside zone {inz.sum()} samples, max speed inside {sp[inz].max() if inz.any() else float('nan'):.3f}, above 0.04: {over.sum()}")
    if over.any():
        idx = np.flatnonzero(over)
        # group into intervals
        grp = np.split(idx, np.flatnonzero(np.diff(idx) > 3) + 1)
        for g in grp:
            a, b = t[g[0]], t[g[-1]]
            j = (zt >= a - 0.05) & (zt <= b + 0.05)
            bs = z["brake_speed"][j, 0]; bl = z["brake_limit"][j, 0]
            st = ", ".join(f"{s}:{int((z['status'][j]==s).sum())}" for s in np.unique(z["status"][j]))
            print(f"   {a:.2f}-{b:.2f} s [{phase(a)}] n={len(g)} max {sp[g].max():.3f} dist {1e3*d[g].min():.0f}-{1e3*d[g].max():.0f} mm; filter rows {j.sum()}"
                  + (f"; tool speed {np.nanmin(bs):.3f}-{np.nanmax(bs):.3f}, limit {np.nanmin(bl):.3f}-{np.nanmax(bl):.3f}; {st}" if j.any() else "; NO filter rows"))
