import sys, math, os, json
sys.path.insert(0, "scratch")
from loosen_lib import *
fc, pts, nonplace = build()
r = fc.check(STANCE, pts)
print("RESULT", r["ok"], r["failed"], r.get("pick_bin"), r["reason"][:200], flush=True)
