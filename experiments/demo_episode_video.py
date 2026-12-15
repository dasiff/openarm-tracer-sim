"""DEMO VIDEO of one normal episode (David's Dec 14 brief, final item). Two passes, so the overlays cannot change the episode:

  run      the normal episode (the scripted MPVI pipeline, perception stand-in ON for the beaker, the localizer on the robot's own estimate,
           route follower ON, camera position check ON (config default), neck as on main), with the physics recording kept. No overlay here.
           With --no-record nothing is recorded: this is the comparison run for the with / without check.
  render   the recording is replayed in the live viewer's layout (src/viewer_composite.py) at 640 x 480 with the overlays added to the
           render scene only: the BLUE ghost at the localizer's estimate, the GREEN ghost at the chosen stance, the planned route as a thin
           line, the caption panel and the video-only truth line. The replay verifies the states against the recording (src/replay.py), so the
           video shows the checked run. Nothing is added to the model; the ghosts are drawn after mjv_updateScene and never collide.

    source .venv/bin/activate && MUJOCO_GL=egl
    CAP_GB=6 bash experiments/run_capped.sh <log> python experiments/demo_episode_video.py run --seed S --out <folder> [--no-record]
    CAP_GB=6 bash experiments/run_capped.sh <log> python experiments/demo_episode_video.py render --run <folder> --name <stem>
    python experiments/demo_episode_video.py compare <folder A> <folder B>

Stance source (the known limit): the stance search keeps the simulator's truth whatever the perception switch says (src/stance_select.py,
Job 13 step 2, interim decision); there is no switch that makes it read the world model. The run's stance source is written to summary.json.
"""

import argparse
import bisect
import csv
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import src.replay as replay_mod  # noqa: E402
from src import base_pose_source, nav_follower, oracle, perception_source  # noqa: E402
from src import episode_runner  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.perception.log import make_perception_log  # noqa: E402
from src.stance_select import StanceSelectionError  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402


def write_json(path, obj):
    """Writes a JSON file through a temporary name (CLAUDE.md rule 4)."""
    tmp = f"{path}.tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True, default=str)
    os.replace(tmp, path)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run_mode(args):
    """One normal episode. Writes summary.json in the folder (outcome, stance, source settings, counts from the logs)."""
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    NAV_CFG["follow"] = True                                          # route follower ON (the flag of pipeline_pick_place_run --follow)
    perception_source.set_setting(perception_source.PERCEPTION)       # perception ON: the beaker in the world model comes from the stand-in
    sim = load_task(TASK_CFG, cameras=True)
    rec = {"seed": args.seed, "record": not args.no_record, "stance_source": "simulator truth (stance search keeps truth under the perception switch)",
           "object_source": perception_source.setting(), "base_pose_source": base_pose_source.setting(), "planner": NAV_CFG["planner"],
           "follow": NAV_CFG["follow"], "layout": "default bench (TASK_CFG positions)", "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    try:
        task = make_pipeline_task(task_cfg=TASK_CFG, run_dir=out / "search", stance_seed=args.seed)
    except StanceSelectionError as e:
        rec.update(outcome="no_stance", stop=str(e))
        write_json(out / "summary.json", rec)
        print(f"NO STANCE: {e}", flush=True)
        return 1
    task["localizer_seed"] = args.seed
    chosen = (task.get("stance_selection") or {}).get("chosen")
    rec["chosen_stance"] = chosen
    clock = {"t": 0.0}
    captured = {}
    orig_register, orig_route_controller = base_pose_source.register, nav_follower.route_controller

    def register_and_keep(runtime):                                  # keeps the localizer's own log rows (src/localizer_runtime.py: rows, events); nothing is changed
        captured["localizer"] = runtime
        orig_register(runtime)

    def route_controller_keep(cfg, plan_fn, final_ctl, clearance_at=None, max_ang=0.4):
        def plan_and_keep(x, y, yaw):                                # keeps the route the planner returned, with its time (the route line of the video)
            r = plan_fn(x, y, yaw)
            samples = r.get("samples")
            routes.append({"t": clock["t"], "ok": bool(r.get("ok")), "reason": r.get("reason"), "length": r.get("length"),
                           "xy": [[float(p[0]), float(p[1])] for p in samples] if samples is not None else []})
            return r
        return orig_route_controller(cfg, plan_and_keep, final_ctl, clearance_at, max_ang=max_ang)

    routes = []
    orig_make_localizer = episode_runner.make_localizer_runtime

    def make_localizer_keep(model, data, seed=None, **kw):           # keeps the localizer the runner builds (its log rows; nothing is changed)
        rt = orig_make_localizer(model, data, seed=seed, **kw)
        captured["localizer"] = rt
        print("DIAG make_localizer built", type(rt).__name__, flush=True)
        return rt

    episode_runner.make_localizer_runtime = make_localizer_keep
    base_pose_source.register, nav_follower.route_controller = register_and_keep, route_controller_keep
    def extra(model, data):                                          # the passive log sources (the runner calls this with the model and data)
        print("DIAG extra: registered", type(base_pose_source.registered()).__name__, "setting", base_pose_source.setting(), flush=True)
        return {"perception log": make_perception_log(model, data, out / "perception_log.csv"),
                "demo clock": {"name": "demo clock", "step": lambda obs: clock.__setitem__("t", float(obs["time"]))}}
    try:
        s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", extra_sources=extra,
                        record_dir=(out / "recording") if not args.no_record else None)
    finally:
        base_pose_source.register, nav_follower.route_controller = orig_register, orig_route_controller
        episode_runner.make_localizer_runtime = orig_make_localizer
    loc = captured.get("localizer")
    if loc is not None:
        write_json(out / "localizer_rows.json", {"rows": loc.rows, "events": loc.events, "relocations": loc.relocations})
    write_json(out / "route_log.json", {"routes": routes})
    state = task["pipeline"]["orchestrator"]["state"]
    ok, diag = task["check_success"](sim.model, sim.data)
    rec.update(outcome=s["outcome"], handoff_time_s=s.get("handoff_time"), success_check=bool(ok), plan_finished=bool(state.get("finished")),
               plan_failure=state.get("failure"), finished=time.strftime("%Y-%m-%d %H:%M:%S"), stance_search_dir=task.get("stance_search_dir"))
    rec["orchestrator_state_keys"] = sorted(state.keys())
    write_json(out / "summary.json", rec)
    print(f"outcome {s['outcome']}; success check {ok}; plan finished {state.get('finished')}; failure {state.get('failure')}", flush=True)
    return 0 if s["outcome"] == "SUCCESS" else 1


def compare_mode(args):
    """With / without: the episode log, the outcome, the chosen stance and the final poses of two runs of the same seed."""
    a, b = Path(args.a), Path(args.b)
    res = {"log_identical": sha(a / "episode" / "episode_log.csv") == sha(b / "episode" / "episode_log.csv") if (a / "episode" / "episode_log.csv").exists() and (b / "episode" / "episode_log.csv").exists() else None}
    sa, sb = json.loads((a / "summary.json").read_text()), json.loads((b / "summary.json").read_text())
    for k in ("outcome", "chosen_stance", "success_check", "plan_failure", "handoff_time_s"):
        res[k] = {"a": sa.get(k), "b": sb.get(k), "same": sa.get(k) == sb.get(k)}
    print(json.dumps(res, indent=1, default=str))
    return 0 if res["log_identical"] else 1

# ---------------------------------------------------------------- render pass (offline, from the recording and the run's logs)
VIDEO_CFG = {                                  # display only (not MPVI decisions): picture size, rates and colours of the demo
    "size": (640, 480),                        # pixels, the video frame
    "picture_hz": 10.0,                        # pictures per simulated second (the replay's rendering rate)
    "fps": 30.0,                               # video frames per second: 30 / 10 = 3x speed
    "blue": (0.10, 0.35, 1.00, 0.30),          # GHOST 1, the localizer's estimate (rgba, alpha 0.3)
    "green": (0.10, 0.85, 0.25, 0.30),         # GHOST 2, the chosen stance (rgba, alpha 0.3)
    "fade_s": 1.0,                             # seconds for the old stance ghost to fade out when the choice changes
    "route_rgba": (1.00, 0.80, 0.10, 1.0),     # the planned route, a thin line on the floor
    "route_width_m": 0.008,                    # radius of the route line (thin)
    "route_every": 4,                          # every 4th route sample is a line segment
    "event_window_s": 2.0,                     # an event stays on caption line 4 for this long
}
CAM_AZIMUTH_DEG = 135.0                    # high three-quarter view (MuJoCo azimuth, degrees); tuned on stills
CAM_ELEVATION_DEG = -35.0                  # the view looks down at this angle
CAPTION = {"lines": ["", "", "", ""], "t": 0.0}
STILLS = {"times": [], "dir": None, "name": None}

PHASE_TEXT = {"DRIVE": "DRIVING: following route", "OPERATOR": "OPERATOR control", "HANDOFF": "HANDOFF to the arm stage"}


def _f(x, default=float("nan")):
    try:
        v = float(x)
        return v if v == v else default
    except (TypeError, ValueError):
        return default


def load_run(run):
    """Reads the run folder's logs (all written by the normal run; nothing is recomputed)."""
    run = Path(run)
    d = {"summary": json.loads((run / "summary.json").read_text())}
    with open(run / "episode" / "episode_log.csv") as f:
        d["episode"] = list(csv.DictReader(f))
    d["perception"] = []
    if (run / "perception_log.csv").exists():
        with open(run / "perception_log.csv") as f:
            d["perception"] = list(csv.DictReader(f))
    loc = json.loads((run / "localizer_rows.json").read_text()) if (run / "localizer_rows.json").exists() else {"rows": [], "events": [], "relocations": []}
    d["loc_rows"], d["loc_events"] = loc["rows"], loc["events"]
    d["routes"] = json.loads((run / "route_log.json").read_text())["routes"] if (run / "route_log.json").exists() else []
    return d


def _at(times, t):
    """Index of the last entry with time <= t (times sorted), or -1."""
    return bisect.bisect_right(times, t) - 1


def make_overlay_hook(d, model_holder):
    """The per-picture display hook: fills the ghosts, the route and the caption (info_hook of replay_run). Reads the logs above and the
    replayed simulator state only; it never writes to the model or the data."""
    ep = d["episode"]
    ep_t = [_f(r["sim_time"]) for r in ep]
    loc = d["loc_rows"]
    loc_t = [_f(r["t"]) for r in loc]
    per = d["perception"]
    per_t = [_f(r["sim_time_s"]) for r in per]
    routes = d["routes"]
    route_t = [_f(r["t"]) for r in routes]
    s = d["summary"]
    chosen = s.get("chosen_stance")
    events = []                                                      # (t, text) for caption line 4
    for t, name, detail in d["loc_events"]:
        text = name if not isinstance(detail, dict) else f"{name}"
        events.append((_f(t), f"LOCALIZER: {text}"))
    for r in routes:
        events.append((_f(r["t"]), f"REPLAN: route ({'ok' if r['ok'] else 'failed'}, {_f(r.get('length')):.2f} m)" if r.get("length") is not None else f"REPLAN: route ({'ok' if r['ok'] else 'failed'})"))
    events.sort(key=lambda e: e[0])
    ev_t = [e[0] for e in events]
    stance_hist = [(0.0, chosen)] if chosen else []                  # one stance per run (the pipeline chooses it once); changes would be listed here
    state = {"last_stance": None, "stance_changed_t": None}

    def hook(info, data, tick):
        model = data.model
        t = float(data.time)
        i = _at(ep_t, t)
        phase = ep[i]["phase"] if i >= 0 else "n/a"
        ped = _f(ep[i]["pedestal_m"], None) if i >= 0 else None
        # truth (video only): the oracle pose of the base
        bx, by, bh = oracle.base_pose(model, data)[:3]
        hot = data.site("hotplate_top").xpos
        # GHOST 1: the localizer's estimate (its own belief, from its own log rows)
        j = _at(loc_t, t)
        est = loc[j] if j >= 0 else None
        if est is not None and est["x"] is not None and _f(est["x"]) == _f(est["x"]) and ped is not None:
            info["ghost"] = ({"x": _f(est["x"]), "y": _f(est["y"]), "yaw": _f(est["h"]), "pedestal": ped}, VIDEO_CFG["blue"])
        # GHOST 2: the chosen stance (green); the old one, if the choice changed, fades for fade_s
        cur = [h for h in stance_hist if h[0] <= t]
        if cur:
            _, st = cur[-1]
            xy, yaw, q = st["xy"], st["yaw"], st["pedestal_q"]
            info["ghost2"] = ({"x": xy[0], "y": xy[1], "yaw": yaw, "pedestal": q}, VIDEO_CFG["green"])
        # the planned route: the latest route planned by time t (redrawn when replanned)
        k = _at(route_t, t)
        route_xy = routes[k]["xy"] if k >= 0 and routes[k]["ok"] else []
        info["decor"] = make_route_decor(route_xy, model)
        # camera: high three-quarter, keeps the base and the hotplate in frame
        mid = [(bx + hot[0]) / 2, (by + hot[1]) / 2, 0.3]
        dist = math.hypot(bx - hot[0], by - hot[1])
        info["camera"] = {"lookat": mid, "distance": max(2.4, 1.6 + 0.9 * dist), "azimuth": CAM_AZIMUTH_DEG, "elevation": CAM_ELEVATION_DEG}
        info["tiles"] = False
        # caption
        line1 = f"{PHASE_TEXT.get(phase, phase)}  [t {t:6.1f} s]"
        if est is not None:
            sdxy, sdh = _f(est["sd_xy_m"]), _f(est["sd_heading_rad"])
            line2 = f"BELIEF: base +-{1000 * sdxy:.0f} mm, +-{math.degrees(sdh):.2f} deg, localizer {est['phase']}"
            err_xy = 1000 * math.hypot(_f(est["x"]) - bx, _f(est["y"]) - by)
            err_h = abs(math.degrees((_f(est["h"]) - bh + math.pi) % (2 * math.pi) - math.pi))
            line3 = f"truth, not used by robot: base estimate error {err_xy:.0f} mm, {err_h:.2f} deg"
        else:
            line2 = "BELIEF: n/a (no localizer rows)"
            line3 = "truth, not used by robot: n/a"
        p = _at(per_t, t)
        if p >= 0 and per[p].get("beaker_sigma_m"):
            line2 += f"; beaker +-{1000 * _f(per[p]['beaker_sigma_m']):.0f} mm"
            if per[p].get("error_m"):
                line3 += f"; beaker estimate error {1000 * _f(per[p]['error_m']):.0f} mm"
        else:
            line2 += "; beaker n/a"
            line3 += "; beaker estimate error n/a"
        if chosen and i >= 0 and phase == "DRIVE":
            d_go = math.hypot(chosen["xy"][0] - bx, chosen["xy"][1] - by)
            line1 = f"{PHASE_TEXT['DRIVE']}, {d_go:.2f} m to the stance (straight line)  [t {t:6.1f} s]"
        ev_now = [txt for (et, txt) in events if t - VIDEO_CFG["event_window_s"] <= et <= t + 1e-9]
        line4 = " | ".join(ev_now[-2:]) if ev_now else ""
        CAPTION["lines"] = [line1, line2, line3, line4]
        CAPTION["t"] = t

    return hook


def make_route_decor(route_xy, model):
    """A callable(scene, model) that appends the route as thin capsules to the render scene only (after mjv_updateScene)."""
    def decor(scene, _model):
        if not route_xy:
            return
        rgba = np.array(VIDEO_CFG["route_rgba"], dtype=np.float32)
        pts = route_xy[::VIDEO_CFG["route_every"]] + [route_xy[-1]]
        for a, b in zip(pts[:-1], pts[1:]):
            if scene.ngeom >= scene.maxgeom:
                break
            g = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).flatten(), rgba)
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, VIDEO_CFG["route_width_m"],
                                 np.array([a[0], a[1], 0.01]), np.array([b[0], b[1], 0.01]))
            g.dataid = -1
            scene.ngeom += 1
    return decor


class CaptionedWriter:
    """Writes the replayed pictures (BGR) to an MP4 at VIDEO_CFG fps, with the caption panel drawn on each one (OpenCV only: no mjr_overlay).
    The file is written under a temporary name and renamed on release (CLAUDE.md rule 4)."""

    def __init__(self, path, fps, size, codec=None, quality=None):
        self.path = Path(path)
        self.tmp = self.path.with_name(self.path.stem + ".part.mp4")
        self.w = cv2.VideoWriter(str(self.tmp), cv2.VideoWriter_fourcc(*"mp4v"), VIDEO_CFG["fps"], tuple(size))
        if not self.w.isOpened():
            raise RuntimeError("cv2.VideoWriter could not open the MP4 (mp4v)")
        self.n = 0

    def write(self, bgr):
        frame = np.ascontiguousarray(bgr)
        draw_caption(frame, CAPTION["lines"])
        t = CAPTION["t"]
        if STILLS["times"] and t >= STILLS["times"][0]:
            cv2.imwrite(str(Path(STILLS["dir"]) / f"{STILLS['name']}_t{STILLS['times'][0]:05.1f}.png"), frame)
            STILLS["times"].pop(0)
        self.w.write(frame)
        self.n += 1

    def release(self):
        self.w.release()
        os.replace(self.tmp, self.path)


def draw_caption(frame, lines):
    """The 4-line caption panel along the bottom (OpenCV text on a dark band)."""
    h, w = frame.shape[:2]
    band = 4 * 17 + 10
    y0 = h - band
    sub = frame[y0:h]
    frame[y0:h] = (sub * 0.35).astype(np.uint8)
    colours = [(255, 255, 255), (255, 220, 150), (120, 255, 255), (150, 255, 150)]
    for k, text in enumerate(lines[:4]):
        cv2.putText(frame, text[:98], (6, y0 + 16 + 17 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.38, colours[k], 1, cv2.LINE_AA)


def render_mode(args):
    """Replays the recording with the overlays (video only; the replay verifies the states, so the video shows the checked run)."""
    run = Path(args.run)
    d = load_run(run)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = args.name
    if args.stills:
        STILLS.update(times=sorted(float(x) for x in args.stills.split(",")), dir=str(out_dir), name=stem)
    rec_meta = json.loads((run / "recording" / "meta.json").read_text())
    max_ticks = int(args.until * rec_meta["source_hz"]) if args.until else None
    replay_mod.open_video = lambda path, fps, size, codec="mp4v", quality=None: CaptionedWriter(path, fps, size)
    holder = {}
    hook = make_overlay_hook(d, holder)
    t0 = time.perf_counter()
    r = replay_mod.replay_run(run / "recording", out_dir=out_dir, video="viewer", hz=VIDEO_CFG["picture_hz"], size=VIDEO_CFG["size"], shadows="off",
                              name=stem, quiet=True, info_hook=hook, tile_reuse_tol=1e9, max_ticks=max_ticks)
    facts = {"seed": d["summary"].get("seed"), "outcome": d["summary"].get("outcome"), "replay_ok": bool(r["ok"]), "mismatch": r.get("mismatch"),
             "frames": r.get("frames_rendered"), "render_wall_s": round(time.perf_counter() - t0, 1), "picture_hz": VIDEO_CFG["picture_hz"],
             "video_fps": VIDEO_CFG["fps"], "speed": VIDEO_CFG["fps"] / VIDEO_CFG["picture_hz"]}
    write_json(out_dir / f"{stem}_facts.json", facts)
    print(json.dumps(facts, default=str), flush=True)
    return 0 if r["ok"] else 1


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--seed", type=int, required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--no-record", action="store_true")
    g = sub.add_parser("render")
    g.add_argument("--run", required=True, help="the run folder of the run pass (recording/, episode/, logs)")
    g.add_argument("--out", required=True, help="folder for the video, the facts and the replay report")
    g.add_argument("--name", required=True, help="file stem, e.g. demo_seed20261216_SUCCESS")
    g.add_argument("--stills", default="", help="comma-separated sim times (s): save a PNG of each picture at or after the time, next to the video")
    g.add_argument("--until", type=float, default=None, help="render only up to this sim time (s), for stills and checks")
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    args = ap.parse_args()
    if args.cmd == "run":
        return run_mode(args)
    if args.cmd == "render":
        return render_mode(args)
    return compare_mode(args)


if __name__ == "__main__":
    sys.exit(main())
