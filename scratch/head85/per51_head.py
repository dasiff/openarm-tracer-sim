"""The 51 stances (49 geometry-clean from docs/reports/reach_inverse_spread_candidates.xlsx, sheet "candidates standard", plus the staging stance and the
point 4 stance) through the per-task stance check (M279). Scratch; no source file is edited. Output: scratch/head85/head_51_reseed.json and a printed table."""
import sys, math, json, collections
import numpy as np
sys.path.insert(0, "scratch")
from scratch_loosen_lib import *
from openpyxl import load_workbook
fc, pts, nonplace = build()
wb = load_workbook("docs/reports/reach_inverse_spread_candidates.xlsx", read_only=True)
rows = list(wb["candidates standard"].iter_rows(values_only=True)); hdr = rows[0]; ix = {h: i for i, h in enumerate(hdr)}
sel = []
for r in rows[1:]:
    if r[ix["FULL CHECK passed"]] != "FAIL": continue
    geo = [r[ix[k]] for k in hdr if k and k.startswith("margin")]
    if any(v is not None and v < 0 for v in geo): continue
    sel.append((float(r[ix["base_x_m"]]), float(r[ix["base_y_m"]]), float(r[ix["heading_deg"]]), float(r[ix["pedestal_m"]])))
stances = [(x, y, hd, q, "candidate") for x, y, hd, q in sel]
stances.append((0.775, 1.105, -90.0, 0.12, "staging"))
stances.append((0.8697814538684719, 1.0722355522305604, -100.0, 0.10, "point 4"))
print("stances", len(stances), flush=True)
out = []
for x, y, hd, q, label in stances:
    fc.rng = np.random.default_rng(11)                 # reset to the generator seed before each stance: the same result as a fresh process (scratch only)
    r = fc.check((x, y, math.radians(hd), q), pts)
    lists = [{"task": t.get("task"), "kind": t.get("kind"), "angles": t.get("angles")} for t in r.get("task_angle_lists", [])]
    pl = r.get("place") or {}
    rec = {"label": label, "stance": [x, y, hd, q], "ok": r["ok"], "failed": r["failed"], "task_angle_lists": lists,
           "place_passing_deg": pl.get("passing_deg"), "place_theta_deg": pl.get("theta_deg"), "reason": r["reason"][:300]}
    out.append(rec)
    picks = [t["angles"] for t in lists if t["kind"] == "pick"]
    print("ST", label, round(x, 3), round(y, 3), hd, q, "PASS" if r["ok"] else "FAIL", r["failed"], "pick lists", picks, "place theta", pl.get("theta_deg"), flush=True)
    print("   reason:", r["reason"][:220], flush=True)
json.dump(out, open("scratch/head85/head_51_reseed.json", "w"), indent=1, default=float)
print("PASS", sum(o["ok"] for o in out), "of", len(out), collections.Counter(tuple(o["failed"]) for o in out), flush=True)
print("DONE", flush=True)
