"""usage: track_check.py <root> <tag> [seeds]: hotplate looks from the kinds log: did a second track form (exported track's look count drops / error jumps)? throwaway"""
import sys, csv, numpy as np
root, tag = sys.argv[1], sys.argv[2]; seeds = sys.argv[3:] or ["1","2","3"]
for s in seeds:
    rows = [r for r in csv.DictReader(open(f"{root}/data/m7/{tag}_seed{s}/perception_kinds_log.csv")) if r["kind"] == "hotplate"]
    f = lambda r, k: float(r[k]) if r[k] not in ("", "nan") else np.nan
    t = np.array([f(r, "sim_time_s") for r in rows]); n = np.array([f(r, "fused_n") for r in rows]); fe = np.array([f(r, "fused_error_xy_m") for r in rows])*1e3
    fs = np.array([f(r, "fused_sigma_m") for r in rows])*1e3; le = np.array([f(r, "error_xy_m") for r in rows])*1e3; ls = np.array([f(r, "sigma_m") for r in rows])*1e3
    late = t >= 80
    nmax = np.nanmax(n); drop = late & (n < 100)   # after 80 s the first track has 230+ looks; an exported track with under 100 looks is a younger (second) track
    over = fe > 3 * fs
    print(f"== {tag} seed {s}: {len(rows)} hotplate looks, t {t[0]:.1f}-{t[-1]:.1f}")
    print(f"   exported track look count: max {nmax:.0f}; looks exporting a younger track (under 100 looks): {int(drop.sum())} (after 80 s: {int((drop&late).sum())})")
    print(f"   fused error: max {np.nanmax(fe):.1f} mm overall; after 80 s max {np.nanmax(fe[late]):.1f} mm; looks with error > 3 sd: {int(np.nansum(over))} (after 80 s: {int(np.nansum(over & late))})")
    print(f"   fused sd after 80 s: {np.nanmin(fs[late]):.1f}-{np.nanmax(fs[late]):.1f} mm; single-look error after 80 s: max {np.nanmax(le[late]):.1f} mm, claimed sd {np.nanmin(ls[late]):.1f}-{np.nanmax(ls[late]):.1f} mm; looks with single error > 3 claimed sd: {int(np.nansum((le>3*ls)&late))}")
    bad = np.where(drop | (over & late))[0]
    if len(bad): print(f"   first/last flagged look times: {t[bad[0]]:.1f}-{t[bad[-1]]:.1f} s")
