import sys, math
sys.path.insert(0, "scratch")
from loosen_lib import *
fc, pts, nonplace = build()
x, y, hd, q = map(float, sys.argv[1:5])
r = fc.check((x, y, math.radians(hd), q), pts)
print("NEW", x, y, hd, q, "PASS" if r["ok"] else r["failed"], [t.get("angles") for t in r.get("task_angle_lists", []) if t.get("kind") == "pick"], r["reason"][:160], flush=True)
print("DONE", flush=True)
