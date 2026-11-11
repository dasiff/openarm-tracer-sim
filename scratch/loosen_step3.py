"""Scratch: step 3 only (steps 1 and 2 are in scratch/loosen_results.json). Same functions as scratch/loosen_run.py."""
import json, math, os, sys
sys.path.insert(0, "scratch")
import numpy as np
from openpyxl import load_workbook
from loosen_lib import *
OUT = "scratch/loosen_results.json"
R_out = json.load(open(OUT))
fc, pts, nonplace = build()
remember_bounds(fc)
wb = load_workbook("docs/reports/reach_inverse_spread_candidates.xlsx", read_only=True)
rows = list(wb["candidates standard"].iter_rows(values_only=True)); hdr = rows[0]; ix = {h: i for i, h in enumerate(hdr)}
sel = []
for r in rows[1:]:
    if r[ix["FULL CHECK passed"]] != "FAIL":
        continue
    geo = [r[ix[k]] for k in hdr if k and k.startswith("margin")]
    if any(v is not None and v < 0 for v in geo):
        continue
    sel.append((float(r[ix["base_x_m"]]), float(r[ix["base_y_m"]]), math.radians(float(r[ix["heading_deg"]])), float(r[ix["pedestal_m"]])))
print("stances", len(sel), flush=True)
stripped = [{k: v for k, v in p.items() if k != "pose"} for p in nonplace]
vm = R_out["step1_variant_margin_for_step3"]
variant_margin = vm if vm is not None else 0
R_out["step3_stances"] = len(sel); R_out["step3_variant_ii_margin_deg"] = variant_margin
v1, v2, v3 = [], [], []
for (x, y, h, q) in sel:
    st = (x, y, h, q)
    restore_margin(fc)
    r1 = path_test(fc, st, nonplace); v1.append({"stance": [x, y, math.degrees(h), q], **r1})
    set_margin(fc, variant_margin)
    r2 = path_test(fc, st, nonplace); v2.append({"stance": [x, y, math.degrees(h), q], **r2})
    bins = []
    for k in range(12):
        rk = path_test(fc, st, stripped, approach_bin=k); bins.append({"bin": k, **rk})
    v3.append({"stance": [x, y, math.degrees(h), q], "any_bin_passes": any(b["ok"] for b in bins), "bins": bins})
    restore_margin(fc)
    R_out["step3_v1"], R_out["step3_v2"], R_out["step3_v3"] = v1, v2, v3
    tmp = OUT + ".tmp"; json.dump(R_out, open(tmp, "w"), indent=1, default=float); os.replace(tmp, OUT)
    print("STEP3", len(v1), "v1", r1.get("ok"), r1.get("point"), "| v2", r2.get("ok"), r2.get("point"), "| v3", any(b["ok"] for b in bins), flush=True)
print("DONE", flush=True)
