"""usage: forearm_check.py <root> <tag> <npz> : forearm (links 5 and 6) against the hotplate in a seed-2 run (throwaway, read-only)
true distance (observer), contacts and peak force, forearm body speed while inside the zone and above 0.04 m/s, the filter's own record of the exemption"""
import sys, json, csv, re, collections, numpy as np
root, tag, npz = sys.argv[1], sys.argv[2], sys.argv[3]; SEED = sys.argv[4] if len(sys.argv) > 4 else "2"
o = json.load(open(f"{root}/data/m7/{tag}_seed{SEED}_obs.json")); sm = json.load(open(f"{root}/data/m7/{tag}_seed{SEED}/summary.json"))
z = np.load(f"{root}/{npz}", allow_pickle=True); zt = z["t"]
ex = json.load(open(f"{root}/{npz[:-4]}.exempt.json"))
t = np.array(o["t"])
print(f"== {tag}: outcome {sm.get('outcome')}, place offset {sm.get('place_offset_mm')} mm, end {sm.get('episode_end_time_s'):.1f} s")
rows = list(csv.DictReader(open(f"{root}/data/m7/{tag}_seed{SEED}/episode_log.csv")))
seq = []
for r in rows:
    p = r["phase"].split("[")[0].strip()
    if not seq or seq[-1][0] != p: seq.append([p, float(r["sim_time"]), float(r["sim_time"])])
    else: seq[-1][2] = float(r["sim_time"])
print("  phases:", " > ".join(f"{p.split(':')[1].strip() if ':' in p else p} {a:.1f}-{b:.1f}" for p, a, b in seq if p[0] in "23"))
zones = [float(m) for m in re.findall(r"danger zone \(([\d.]+) mm\)", " ".join(x for _, _, x in ex["events"]))]
print("  zone widths in the exemption events (mm):", sorted(set(zones)))
ZONE = 1e-3 * (max(zones) if zones else 74.5)
for side in ("left", "right"):
    for cls in ("link4", "link5", "link6"):
        d = np.array(o["dist"][f"{side}|{cls}|hotplate"], float)
        if d.min() >= 0.299 and side == "right": continue
        sp = np.array(o["speed"].get(f"{side}|{cls}", []), float)
        inz = d < ZONE
        s = f"  {side} {cls}: closest TRUE distance to hotplate {1e3*d.min():.1f} mm (t={t[int(np.argmin(d))]:.2f} s)"
        if len(sp) == len(d) and inz.any():
            s += f"; inside the {1e3*ZONE:.1f} mm zone on {int(inz.sum())} samples: speed median {np.median(sp[inz]):.4f}, max {sp[inz].max():.4f} m/s, samples above 0.04: {int((sp[inz] > 0.04).sum())}"
            if (sp[inz] > 0.04).any():
                tt = t[inz][sp[inz] > 0.04]; s += f" (t {tt.min():.2f}-{tt.max():.2f} s)"
        elif len(sp) != len(d): s += "; speed not recorded"
        print(s)
for k, c in o["contacts"].items():
    if c and c.get("ticks"): print(f"  contact {k}: peak {c['max_normal_N']:.2f} N, t {c['first_t']:.2f}-{c['last_t']:.2f}, {c['ticks']} ticks")
print("  hotplate moved max (mm):", round(1000 * o["hotplate_moved_max_m"], 3))
print("  filter record: zone speed", ex.get("zone_speed"), "limit", ex.get("zone_speed_limit_m_s"))
sg = {k: round(1e3 * v, 1) for k, v in ex["smallest_gap_m"].items() if "hotplate" in k and "|left|" not in k and k.startswith("left")}
print("  filter smallest gaps to hotplate per part class (mm, estimated pose):", sg)
print("  filter status over the run:", dict(collections.Counter(map(str, z["status"]))))
