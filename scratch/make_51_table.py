import json, re
new = json.load(open("scratch/per_task_51_reseed.json"))
head = {}
for line in open("scratch/head85/head_51_reseed.log"):
    if not line.startswith("ST "): continue
    m = re.match(r"ST (\S+) (\S+) (\S+) (\S+) (\S+) (\S+) (\S+) (.*)", line.strip())
    key = (round(float(m.group(2)),3), round(float(m.group(3)),3), float(m.group(4)), float(m.group(5)))
    head[key] = "PASS" if " PASS " in line else "FAIL " + re.search(r"\[(.*?)\]", line).group(1).replace("'", "")
rows = ["| # | stance (x, y, heading, ped) | status (per-task, reseeded) | pick approach-angle lists (bin indices) | place turns, first passing (deg) | first failing point | HEAD a85a070 (same reset) |", "|---|---|---|---|---|---|---|"]
for i, n in enumerate(new, 1):
    x, y, hd, q = n["stance"]
    key = (round(x,3), round(y,3), hd, q)
    st = "PASS" if n["ok"] else "FAIL " + ", ".join(n["failed"])
    picks = [t["angles"] for t in n["task_angle_lists"] if t["kind"] == "pick"]
    pl = [t["angles"] for t in n["task_angle_lists"] if t["kind"] == "place"]
    pls = (f"{pl[0][0]:g}..{pl[0][-1]:g} ({len(pl[0])} turns)" if pl and pl[0] else ("none" if pl else "-"))
    fp = ""
    if not n["ok"]:
        m = re.search(r"task (\d+) \((pick|place)\)(.*?)(?:point (\d+) \(([^,]+), ) ?", n["reason"])
        mm = re.search(r"at the stance '([^']+)' point (\d+) \((\w+)", n["reason"])
        fp = (f"task {n['reason'].split()[1]}: stance '{mm.group(1)}' point {mm.group(2)} ({mm.group(3)})" if mm else n["reason"][:60])
        if "place" in n["failed"][0]:
            fp = "place window: " + n["reason"].split(":",1)[1][:70].strip()
    label = n["label"] if n["label"] != "candidate" else ""
    rows.append(f"| {i} | {label} ({x:.3f}, {y:.3f}, {hd:g}, {q:g}) | {st} | {' / '.join(str(p) for p in picks) if picks else '-'} | {pls} | {fp} | {head.get(key,'?')} |")
open("scratch/table51.md", "w").write("\n".join(rows) + "\n")
print(len(rows)-2, "rows written to scratch/table51.md")
