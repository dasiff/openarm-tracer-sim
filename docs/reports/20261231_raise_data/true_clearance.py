"""True clearance of the held beaker over the hotplate during a back-out, from a safety-filter recording (the filter's own held-beaker axis ends, simulator truth).

usage: python true_clearance.py <run.npz> <t_start> <t_end>
The plate numbers are the true and the believed (world-model estimate) hotplate of seed 2 as in the study report 20261230_1625 (true centre (0.800, 0.660), top 1.0278; believed centre (0.8267, 0.6745), top 1.028, 180 mm square).
"""
import sys
import numpy as np
z = np.load(sys.argv[1], allow_pickle=True)
t0, t1 = float(sys.argv[2]), float(sys.argv[3])
t = z["t"]
PLATE = {"true": ((0.800, 0.660), 1.0278), "believed": ((0.8267, 0.6745), 1.028)}
HALF = 0.09
MARGIN = 0.010 + 3 * 0.02148


def distance_to_square(xy, centre):
    d = np.maximum(np.abs(np.asarray(xy) - np.asarray(centre)) - HALF, 0.0)
    return float(np.hypot(*d))


rows = []
for k in np.flatnonzero((t >= t0) & (t <= t1)):
    ends = z["held_ends"][k, 0]                       # a, b, (radius, 0, 0)
    a, b, radius = ends[0], ends[1], float(ends[2][0])
    bottom = a if a[2] <= b[2] else b
    axis = (b - a) / max(np.linalg.norm(b - a), 1e-9)
    tilt = float(np.sqrt(max(0.0, 1 - axis[2] ** 2)))
    low = float(bottom[2]) - radius * tilt            # the lowest point of the beaker's bottom rim
    out = {"t": float(t[k]), "bottom_z": low, "ped": float(z["pedestal"][k])}
    for name, (c, top) in PLATE.items():
        horiz = distance_to_square(bottom[:2], c) - radius      # rim to footprint, horizontal (negative: over the plate)
        out[name] = (low - top, horiz)
    rows.append(out)
print("   t    pedestal  bottom_z | true: above top, rim-to-footprint | believed: above top, rim-to-footprint, above top+margin when within the margin reach")
for r in rows[::40]:
    (vt, ht), (vb, hb) = r["true"], r["believed"]
    reach = hb <= MARGIN
    print(f"{r['t']:7.2f} {r['ped']:.4f} {r['bottom_z']:.4f} | {1e3*vt:7.1f} {1e3*ht:7.1f} | {1e3*vb:7.1f} {1e3*hb:7.1f}  {(1e3*(vb-MARGIN)) if reach else float('nan'):7.1f}")
vt = [(r["true"][0], r["t"]) for r in rows if r["true"][1] <= MARGIN]
vb = [(r["believed"][0] - MARGIN, r["t"]) for r in rows if r["believed"][1] <= MARGIN]
print("smallest bottom height above the TRUE plate top while the rim is within the margin reach of the true footprint: %.1f mm at t=%.2f" % ((1e3 * min(vt)[0], min(vt)[1]) if vt else (float('nan'), float('nan'))))
print("smallest (bottom - believed top - margin) while within reach of the believed footprint: %.1f mm at t=%.2f" % ((1e3 * min(vb)[0], min(vb)[1]) if vb else (float('nan'), float('nan'))))
