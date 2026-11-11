import sys, math
sys.path.insert(0, "scratch")
from scratch_loosen_lib import *
fc, pts, nonplace = build()
x, y, hd, q = map(float, sys.argv[1:5])
r = fc.check((x, y, math.radians(hd), q), pts)
print("HEAD", x, y, hd, q, "PASS" if r["ok"] else r["failed"], r.get("pick_bin"), r["reason"][:160], flush=True)
print("DONE", flush=True)
