"""Throwaway observer (outside the repo): runs experiments/pipeline_pick_place_run.py unchanged and, through the extra-sources hook, logs the TRUE
(simulator) distances of robot parts and the beaker to the stack surfaces, the exempt parts' speeds, and contacts with force. Reads simulator truth, so it is
for measuring only (ORACLE); nothing here is imported by the repo.
usage: python seed_obs.py <obs_out.json> <pipeline_pick_place_run args...>"""
import sys, json, runpy, collections
import numpy as np
import mujoco
import os
root = os.environ.get("OBS_ROOT", "/home/vboxuser/projects/ot-hotplate-camera")
sys.path.insert(0, root); sys.path.insert(0, root + "/experiments")
obs_out = sys.argv[1]
sys.argv = ["pipeline_pick_place_run.py"] + sys.argv[2:]
import pipeline_pick_place_run as ppr

SURF = {"bench": ["bench_top"], "hotplate": ["task_hotplate_base", "task_hotplate_top_plate"]}
STATE = {}

def make(m, d):
    gid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n)
    bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
    beaker_b = bid("task_beaker")
    hot_b = bid("task_hotplate")
    bench_b = bid("bench") if bid("bench") >= 0 else None
    STATE["hot0"] = None
    parts = {}                    # (arm, class) -> list of geom ids
    for g in range(m.ngeom):
        bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
        for arm in ("left", "right"):
            p = f"openarm_{arm}_"
            if bn.startswith(p):
                s = bn[len(p):]
                cls = ("link7" if s == "link7" else "hand" if s == "hand" else "finger" if "finger" in s else
                       "link6" if s == "link6" else "link5" if s == "link5" else "link4" if s == "link4" else "upper_arm" if s in ("link1", "link2", "link3") else None)
                if cls and m.geom_contype[g] + m.geom_conaffinity[g] > 0:
                    parts.setdefault((arm, cls), []).append(g)
    parts[("held", "beaker")] = [g for g in range(m.ngeom) if m.geom_bodyid[g] == beaker_b]
    surf = {k: [gid(n) for n in v] for k, v in SURF.items()}
    body_of = {(a, c): list({int(m.geom_bodyid[g]) for g in gs}) for (a, c), gs in parts.items()}
    STATE.update(dict(t=[], dist=collections.defaultdict(list), speed=collections.defaultdict(list), contacts={}, model=m))
    fromto = np.zeros(6)
    robot_geoms = {g: k for k, gs in parts.items() for g in gs}
    surf_geoms = {g: k for k, gs in surf.items() for g in gs}
    prev = {}
    def step(obs):
        t = float(obs["time"])
        STATE["n"] = STATE.get("n", 0) + 1
        sample = STATE["n"] % 4 == 0
        if sample:
            STATE["t"].append(t)
            hp = d.xpos[hot_b].copy()
            if STATE.get("hot0") is None:
                STATE["hot0"] = hp.copy(); STATE["hot_max"] = 0.0; STATE["hot_last"] = hp.copy()
            STATE["hot_max"] = max(STATE["hot_max"], float(np.linalg.norm(hp - STATE["hot0"]))); STATE["hot_last"] = hp.copy()
            R = d.xmat[hot_b].reshape(3, 3).copy()                    # orientation of the hotplate: tilt = angle between its z axis now and at the start; turn = yaw change
            if STATE.get("hot_R0") is None:
                STATE["hot_R0"] = R.copy(); STATE["hot_tilt_max"] = 0.0; STATE["hot_turn_max"] = 0.0
            STATE["hot_tilt_max"] = max(STATE["hot_tilt_max"], float(np.degrees(np.arccos(np.clip(float(R[:, 2] @ STATE["hot_R0"][:, 2]), -1.0, 1.0)))))
            STATE["hot_turn_max"] = max(STATE["hot_turn_max"], float(np.degrees(np.arccos(np.clip(float(R[:2, 0] @ STATE["hot_R0"][:2, 0]) / max(float(np.linalg.norm(R[:2, 0])), 1e-12), -1.0, 1.0)))))
        for (arm, cls), gs in (parts.items() if sample else ()):
            for sname, sgs in surf.items():
                best = 9.9
                for g1 in gs:
                    for g2 in sgs:
                        dd = mujoco.mj_geomDistance(m, d, g1, g2, 0.3, fromto)
                        best = min(best, dd)
                STATE["dist"][f"{arm}|{cls}|{sname}"].append(best if best < 9 else None)
        # speed of the exempt parts: link7, hand, beaker body centre velocity (world, linear), and the largest of the group
        for (arm, cls) in ((("left", "link7"), ("left", "hand"), ("left", "finger"), ("right", "link7"), ("right", "hand"), ("right", "finger"), ("held", "beaker")) if sample else ()):
            sp = 0.0
            for b in body_of[(arm, cls)]:
                vel = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, b, vel, 0)
                sp = max(sp, float(np.linalg.norm(vel[3:])))
            STATE["speed"][f"{arm}|{cls}"].append(sp)
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            for a, b in ((g1, g2), (g2, g1)):
                if a in robot_geoms and b in surf_geoms:
                    f = np.zeros(6); mujoco.mj_contactForce(m, d, i, f)
                    k = f"{robot_geoms[a][0]}|{robot_geoms[a][1]}|{surf_geoms[b]}"
                    e = STATE["contacts"].setdefault(k, {"max_normal_N": 0.0, "first_t": t, "last_t": t, "ticks": 0})
                    e["max_normal_N"] = max(e["max_normal_N"], abs(float(f[0]))); e["last_t"] = t; e["ticks"] += 1
                    e["last_normal_N"] = abs(float(f[0]))
                    ser = e.setdefault("series_first60", [])
                    if len(ser) < 60: ser.append([round(t, 3), round(abs(float(f[0])), 3)])
                    if abs(float(f[0])) > 4.0 and len(e.setdefault("above_4N", [])) < 40: e["above_4N"].append([round(t, 3), round(abs(float(f[0])), 3)])
    return {"name": "seed observer", "step": step}

orig = ppr.run_episode
def wrapped(task, model, data, **kw):
    ex = kw["extra_sources"]
    kw["extra_sources"] = lambda m, d: {**ex(m, d), "seed observer": make(m, d)}
    return orig(task, model, data, **kw)
ppr.run_episode = wrapped
ok = None
try:
    ok = ppr.main()
finally:
    S = STATE
    if S.get("t"):
        t = np.array(S["t"])
        out = {"n": len(t), "t0": float(t[0]), "t1": float(t[-1]), "t": [round(float(x), 3) for x in t],
               "dist": {k: [None if v is None else round(v, 5) for v in vs] for k, vs in S["dist"].items()},
               "speed": {k: [round(v, 4) for v in vs] for k, vs in S["speed"].items()}, "contacts": S["contacts"], "hotplate_moved_max_m": S.get("hot_max"), "hotplate_tilt_max_deg": S.get("hot_tilt_max"), "hotplate_turn_max_deg": S.get("hot_turn_max"), "hotplate_start": None if S.get("hot0") is None else [float(x) for x in S["hot0"]], "hotplate_end": None if S.get("hot0") is None else [float(x) for x in S["hot_last"]]}
        tmp = obs_out + ".tmp"; json.dump(out, open(tmp, "w")); import os; os.replace(tmp, obs_out)
sys.exit(0 if ok in (True, None) else 1)
