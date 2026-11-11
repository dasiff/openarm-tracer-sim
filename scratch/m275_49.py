import sys, math, json, collections
sys.path.insert(0, "scratch")
from loosen_lib import *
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
out = []
for x, y, hd, q in sel:
    r = fc.check((x, y, math.radians(hd), q), pts)
    out.append({"stance": [x, y, hd, q], "ok": r["ok"], "failed": r["failed"], "pick_bin": r.get("pick_bin"), "reason": r["reason"][:160]})
    print("ST", round(x,3), round(y,3), hd, q, r["ok"], r["failed"], r.get("pick_bin"), flush=True)
json.dump(out, open("scratch/m275_49.json","w"), indent=1, default=float)
print("PASS", sum(o["ok"] for o in out), "of", len(out), collections.Counter(tuple(o["failed"]) for o in out), flush=True)
