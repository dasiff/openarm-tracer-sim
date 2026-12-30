"""usage: cmp_m12_m13.py <root> <tagA:npzA> <tagB:npzB> : DOWN-window comparison of two seed-2 runs (throwaway, read-only)
Per run: phase windows from episode_log.csv; in the DOWN window and the whole run: filter status counts, link 6 gap (filter's worst_gap on ticks whose worst link is link 6, and
the observer's true link 6 to hotplate distance), how far the sent command and the source command are ahead of the measured arm (max joint, rad), beaker height, contacts, peak force."""
import sys, json, csv, collections, numpy as np
root = sys.argv[1]; REST_Z = 1.0277
def phases(rows):
    seq = []
    for r in rows:
        p = r["phase"].split("[")[0].strip()
        if not seq or seq[-1][0] != p: seq.append([p, float(r["sim_time"]), float(r["sim_time"])])
        else: seq[-1][2] = float(r["sim_time"])
    return seq
for arg in sys.argv[2:]:
    tag, npz = arg.split(":")
    z = np.load(f"{root}/{npz}", allow_pickle=True); t = z["t"]
    o = json.load(open(f"{root}/data/m7/{tag}_seed2_obs.json")); sm = json.load(open(f"{root}/data/m7/{tag}_seed2/summary.json"))
    rows = list(csv.DictReader(open(f"{root}/data/m7/{tag}_seed2/episode_log.csv")))
    ph = phases(rows)
    print(f"\n===== {tag}: outcome {sm.get('outcome')}, place offset {sm.get('place_offset_mm')} mm, end {sm.get('episode_end_time_s'):.1f} s")
    print("  place phases:", " > ".join(f"{p.split(':')[1].strip() if ':' in p else p} {a:.1f}-{b:.1f}" for p, a, b in ph if p.startswith("3/3")))
    downs = [(a, b) for p, a, b in ph if "PLACE: DOWN" in p]
    ot = np.array(o["t"]); d6 = np.array(o["dist"]["left|link6|hotplate"], float)
    ahead_sent = np.max(np.abs(z["sent"] - z["q_meas"]), axis=(1, 2)); ahead_raw = np.max(np.abs(z["raw"] - z["q_meas"]), axis=(1, 2))
    bt = np.array([float(r["sim_time"]) for r in rows]); bz = np.array([float(r["beaker_z"]) for r in rows])
    wins = [("first DOWN", downs[0])] if downs else []
    wins += [("whole run", (t[0], t[-1]))]
    for name, (a, b) in wins:
        m = (t >= a) & (t <= b + 0.005); mo = (ot >= a) & (ot <= b + 0.005); mb = (bt >= a) & (bt <= b + 0.005)
        print(f"  -- {name}: {a:.2f} to {b:.2f} s ({int(m.sum())} filter ticks)")
        print("     filter status:", dict(collections.Counter(z["status"][m])))
        l6 = m & np.array(["link6" in s for s in z["worst_link"]])
        if l6.any(): print(f"     filter worst pair was link 6 on {int(l6.sum())} ticks: its gap min/median/max {1e3*z['worst_gap'][l6].min():.1f}/{1e3*np.median(z['worst_gap'][l6]):.1f}/{1e3*z['worst_gap'][l6].max():.1f} mm; margin median {1e3*np.median(z['worst_margin'][l6]):.1f} mm")
        else: print("     filter worst pair was never link 6")
        print("     filter worst pair (ticks):", dict(collections.Counter(z["worst_pair"][m]).most_common(3)))
        wp = z["worst_gap"][m]; print(f"     filter worst gap (any pair) min/median {1e3*np.nanmin(wp):.1f}/{1e3*np.nanmedian(wp):.1f} mm")
        if mo.any(): print(f"     TRUE link 6 to hotplate distance min/median/max {1e3*d6[mo].min():.1f}/{1e3*np.median(d6[mo]):.1f}/{1e3*d6[mo].max():.1f} mm")
        print(f"     sent command minus measured arm (max joint, rad): median {np.median(ahead_sent[m]):.4f}, p95 {np.percentile(ahead_sent[m],95):.4f}, max {ahead_sent[m].max():.4f}")
        print(f"     source command minus measured arm (max joint, rad): median {np.median(ahead_raw[m]):.4f}, p95 {np.percentile(ahead_raw[m],95):.4f}, max {ahead_raw[m].max():.4f}")
        if mb.any(): print(f"     beaker base height above its resting height on the plate (mm): at start {1e3*(bz[mb][0]-REST_Z):.1f}, at end {1e3*(bz[mb][-1]-REST_Z):.1f}, lowest {1e3*(bz[mb].min()-REST_Z):.1f}")
    print("  contacts (peak N, first-last t, ticks):", {k: (round(c["max_normal_N"], 2), f'{c["first_t"]:.2f}-{c["last_t"]:.2f}', c["ticks"]) for k, c in o["contacts"].items() if c and c.get("ticks")})
    print("  hotplate moved max (mm):", round(1000 * o["hotplate_moved_max_m"], 3))
