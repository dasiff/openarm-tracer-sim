"""usage: summ.py <root> <tag> [seeds]  -> compact table of the seed metrics from the observer outputs (throwaway, outside repo)"""
import sys, json, csv, os, numpy as np
root, tag = sys.argv[1], sys.argv[2]; seeds = sys.argv[3:] or ["1","2","3"]
for s in seeds:
    p = f"{root}/data/m7/{tag}_seed{s}_obs.json"
    if not os.path.exists(p): print(tag, s, "missing"); continue
    o = json.load(open(p)); sm = json.load(open(f"{root}/data/m7/{tag}_seed{s}/summary.json"))
    print(f"== {tag} seed {s}: {sm.get('outcome')} place_offset {sm.get('place_offset_mm')} mm, end {sm.get('episode_end_time_s'):.1f} s, handoff {sm.get('handoff_time_s')}")
    mins = {}
    for k, v in o["dist"].items():
        side, cls, obj = k.split("|")
        if obj != "hotplate": continue
        mins[k] = float(np.min(v))
    best = sorted(mins.items(), key=lambda kv: kv[1])
    print("  smallest true distance to hotplate (mm):", ", ".join(f"{k.rsplit('|',1)[0]} {1000*v:.1f}" for k, v in best))
    print("  top speed (m/s):", ", ".join(f"{k} {np.max(v):.3f}" if isinstance(v, list) and v else f"{k} {v}" for k, v in o["speed"].items()))
    print("  contacts (robot part | surface: peak N, first-last t s, ticks):", {k: (round(c["max_normal_N"], 2), f'{c["first_t"]:.2f}-{c["last_t"]:.2f}', c["ticks"]) for k, c in o["contacts"].items()})
    print("  hotplate moved max (mm):", round(1000*o["hotplate_moved_max_m"], 3), "| tilt max (deg):", o.get("hotplate_tilt_max_deg"), "| turn max (deg):", o.get("hotplate_turn_max_deg"))
    t = np.array(o["t"])
    for zone in (0.06, 0.03):
        out = []
        for side in ("left", "right"):
            for cls in ("link7", "hand", "finger"):
                d = np.array(o["dist"][f"{side}|{cls}|hotplate"]); sp = np.array(o["speed"][f"{side}|{cls}"]); m = d < zone
                if m.any(): out.append(f"{side}|{cls} {sp[m].max():.3f} ({int(m.sum())} ticks)")
        print(f"  top true speed while within {int(zone*1000)} mm of the hotplate (m/s):", ", ".join(out) or "never inside")
    rows = [r for r in csv.DictReader(open(f"{root}/data/m7/{tag}_seed{s}/perception_kinds_log.csv")) if r["kind"] == "hotplate"]
    if rows:
        e = np.array([float(r["error_xy_m"]) for r in rows]); fe = np.array([float(r["fused_error_xy_m"]) for r in rows]); fs = np.array([float(r["fused_sigma_m"]) for r in rows]); sg = np.array([float(r["sigma_m"]) for r in rows])
        print(f"  hotplate single reads n={len(rows)}: mean err {1000*e.mean():.1f} mm, mean sigma {1000*sg.mean():.1f} mm | fused last: err {1000*fe[-1]:.1f} mm, sigma {1000*fs[-1]:.1f} mm, d={fe[-1]/fs[-1]:.2f} | fused over all: max d {np.max(fe/fs):.2f}")
