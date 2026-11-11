import sys, math
sys.path.insert(0, "scratch")
from scratch_loosen_lib import *
fc, pts, nonplace = build()
for x, y, hd, q in [(0.604,1.001,-60.0,0.1),(0.665,0.984,-70.0,0.2),(0.595,1.002,-60.0,0.1),(0.591,1.003,-60.0,0.1)]:
    r = fc.check((x, y, math.radians(hd), q), pts)
    print("HEAD", x, y, hd, q, "PASS" if r["ok"] else r["failed"], r.get("pick_bin"), r["reason"][:150], flush=True)
print("DONE", flush=True)
