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
sel.append((0.775, 1.105, -90.0, 0.12)); sel.append((0.8697814538684719, 1.0722355522305604, -100.0, 0.10))
out = []
for x, y, hd, q in sel:
    r = fc.check((x, y, math.radians(hd), q), pts, all_angles=True)
    out.append({"stance": [x, y, hd, q], "ok": r["ok"], "failed": r["failed"], "passing_angles": r.get("pick_bins_passing", []), "reason": r["reason"][:200],
                "place": (r.get("place") or {}).get("theta_deg") if r.get("place") else None})
    print("ST", round(x,4), round(y,4), hd, q, r["ok"], r["failed"], r.get("pick_bins_passing", []), flush=True)
json.dump(out, open("scratch/shared49.json","w"), indent=1, default=float)
print("PASS", sum(o["ok"] for o in out), "of", len(out), "pick-passing stances", sum(1 for o in out if o["passing_angles"]), flush=True)
print("DONE49", flush=True)
