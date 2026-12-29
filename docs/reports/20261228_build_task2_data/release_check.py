"""usage: release_check.py <root> <tag> [seeds]: release height, beaker speed at first plate contact, peak force, place offset (throwaway)"""
import sys, json, csv, numpy as np
root, tag = sys.argv[1], sys.argv[2]; seeds = sys.argv[3:] or ["1","2","3"]
REST_Z = 1.0277
for s in seeds:
    try:
        o = json.load(open(f"{root}/data/m7/{tag}_seed{s}_obs.json")); sm = json.load(open(f"{root}/data/m7/{tag}_seed{s}/summary.json"))
        rows = list(csv.DictReader(open(f"{root}/data/m7/{tag}_seed{s}/episode_log.csv")))
    except Exception as e:
        print(tag, s, "missing", e); continue
    t = np.array(o["t"]); sp = np.array(o["speed"]["held|beaker"]); c = o["contacts"]["held|beaker|hotplate"]
    t1 = c["first_t"]; i = int(np.argmin(abs(t - t1)))
    op = [r for r in rows if "PLACE: OPEN" in r["phase"]]
    # release moment: first tick of OPEN where the gripper command is open (cmd_left_gripper > 0.02)
    rel = op[0] if op else None
    zrel = float(rel["beaker_z"]) if rel else float("nan"); trel = float(rel["sim_time"]) if rel else float("nan")
    ph = [r["phase"].split("[")[0].strip() for r in rows]
    seq = []
    for p in ph:
        if not seq or seq[-1] != p: seq.append(p)
    print(f"== {tag} seed {s}: {sm.get('outcome')} place_offset {sm.get('place_offset_mm')} mm, end {sm.get('episode_end_time_s'):.1f} s")
    print(f"   the OPEN step starts at t={trel:.2f} s: beaker base height then above its resting height on the plate {1e3*(zrel-REST_Z):.1f} mm; first plate contact at {t1:.2f} s, beaker speed then (max within 0.05 s before to 0.01 s after) {np.nanmax(sp[max(i-8,0):i+3]):.3f} m/s; peak beaker-plate force {c['max_normal_N']:.2f} N")
    print("   place phases:", " > ".join(p for p in seq if p.startswith("3/3")))
