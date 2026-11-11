import csv, sys
import numpy as np
rows = list(csv.DictReader(open(sys.argv[1])))
T = lambda r: float(r["t"])
def seg(prefix):
    return [r for r in rows if r["phase"].startswith(prefix)]
steps = [("2/3 PICK: OVER", "pick OVER"), ("2/3 PICK: DOWN", "pick DOWN"), ("2/3 PICK: IN", "pick IN"), ("2/3 PICK: CLOSE", "pick CLOSE"), ("2/3 PICK: UP", "pick UP (carry)"),
         ("3/3 PLACE: OVER", "place OVER"), ("3/3 PLACE: DOWN", "place DOWN"), ("3/3 PLACE: OPEN", "place OPEN"), ("3/3 PLACE: BACK", "place BACK"), ("3/3 PLACE: HOME", "place HOME")]
for pre, label in steps:
    v = seg(pre)
    if not v:
        # phase labels differ for the place: print what exists
        continue
    a, b = v[0], v[-1]
    q = np.array([[float(r[f"q{j}"]) for j in range(7)] for r in v])
    tg = np.array([[float(r[f"tgt{j}"]) for j in range(7)] for r in v])
    jerr = np.degrees(np.max(np.abs(tg[-1] - q[-1])))
    pad0 = [round(float(a[c]), 4) for c in ("pad_x", "pad_y", "pad_z")]
    pad1 = [round(float(b[c]), 4) for c in ("pad_x", "pad_y", "pad_z")]
    print(f"{label:16s} t {T(a):6.2f}-{T(b):6.2f} s  pad {pad0} -> {pad1}  beaker z {float(b['beaker_z']):.4f}  max joint err at end {jerr:5.2f} deg  hand N {max(float(r['force_hand_N']) for r in v):.1f}")
print("phase labels present:", sorted({r['phase'] for r in rows if 'PLACE' in r['phase'] or '3/3' in r['phase']})[:12])
