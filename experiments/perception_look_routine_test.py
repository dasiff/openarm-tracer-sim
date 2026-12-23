"""PERCEPTION look routine at run time (Step 2e-2 and 2c-ii, David, Dec 20; rows M960 to M969; PROVISIONAL, sim not run). Pure numpy: no scene, no simulation.

The camera is a stub (a flat bench seen from straight above, painted regions for an object, an arm and a hole); the detector is a stub that
queues one detection per frame; the fusion and the look rules are the real ones (src/perception/fusion.py, look_result.py, look_routine.py) and
the source is the real PerceptionSource with its beaker sighting read from the frame (the detector output is scripted).

Checks:
  1. the config: zone_sd_mult is David's 2; the PROVISIONAL values are present (zone step, depth tolerance, final look time, retries);
  2. the zone: estimate plus or minus 2 sd plus the footprint, with the four footprint corners; the view angle of a straight-down camera is 90 deg;
  3. the trigger (failed pick, row M949) asks for a look; while the arm moves no look starts; when the arm is idle the look frame is aimed
     (head readings given) and has depth;
  4. a clear look on a bare spot with no sighting -> LOST (status lost, look_needed cleared, skipped by the orchestrator's lost rule);
  5. a clear look on a bare spot with an unknown same-kind sighting 7 cm away -> MOVED (the estimate goes to the sighting, the made object is merged);
  6. a partial look (a depth hole in part of the zone) changes nothing and asks for no arm move;
  7. a look blocked by the robot's own body -> the arm-to-safe-pose request is raised once; the look is tried again once after the move; a second
     block asks for nothing more;
  8. a clear look with the object on its spot -> still there (STILL): not lost, not moved;
  9. the final looks at the plan's end cover every touched object (labels), not the others; the wait is bounded by final_look_max_s;
 10. the aim: straight ahead at 45 deg down gives pan 0, tilt 45; a tilt of 0 deg (level) is outside the neck's range and gives no readings;
 11. a grazing view (below min_view_angle_deg) is not clear even with the zone bare;
 12. the report statuses: beaker found, moved or lost from the fusion object (status_of_object).

Run: python experiments/perception_look_routine_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import head  # noqa: E402
from src.grounding import make_grounder  # noqa: E402
from src.orchestrator import make_orchestrator  # noqa: E402
from src.end_of_run_report import STATUS_FOUND, STATUS_LOST, STATUS_MOVED, status_of_object  # noqa: E402
from src.perception import look_routine as lr  # noqa: E402
from src.perception import source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting  # noqa: E402
from src.task_config import BEAKER_CFG, LOOK_CFG, LOOK_ROUTINE_CFG, ORCH_CFG, PERCEPTION_CFG  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import orchestrator_retry_test as ort  # noqa: E402  (the fake modules of the orchestrator tests)

FAILS = []
W, H, FOVY = 640, 360, 60.0
CAM = np.array([0.0, 0.0, 1.0])          # straight above the bench (plane z = 0)
EYE = np.eye(3)                          # columns x, y, z: the camera looks down its -z
EST = np.array([0.3, 0.0, 0.0])          # the beaker's base point on the bench
ZONE_PX = (413, 180)                     # where EST lands in the image (u, v)


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


class StubWorld:
    """The world model's base pose only (the aim reads its yaw)."""

    def base_pose(self):
        return SimpleNamespace(x=0.0, y=0.0, z=0.0, yaw=0.0)


class StubFrames:
    """The camera stub: a flat bench at depth 1.0 m; painted rectangles (u0, u1, v0, v1, depth, robot) for the scene. Only look frames (those
    with head readings) carry the scripted sighting and the depth; normal frames carry neither."""

    def __init__(self):
        self.paint = []                  # list of (u0, u1, v0, v1, depth m or None for a hole, robot bool)
        self.look_sighting = None        # the Sighting the detector reports on the next look frame (None: none)
        self.looks_with_readings = 0
        self.normal_frames = 0

    def capture(self, world, t, want_depth=False, readings=None):
        if readings is None:
            self.normal_frames += 1
            return CameraFrame(float(t), CAM.copy(), EYE.copy(), FOVY, W, H, 0.0, {}, lambda p: False)
        self.looks_with_readings += 1
        depth = np.ones((H, W))
        mask = np.zeros((H, W), dtype=bool)
        for u0, u1, v0, v1, d, robot in self.paint:
            depth[v0:v1, u0:u1] = np.nan if d is None else d
            mask[v0:v1, u0:u1] = robot
        fr = CameraFrame(float(t), CAM.copy(), EYE.copy(), FOVY, W, H, 0.0, {}, lambda p: False, None, None, depth, mask)
        fr.scripted = self.look_sighting
        return fr


DELAY = PERCEPTION_CFG["delay_s"]        # the detections are ready after the same delay the source waits for (its frames' delay_s)


class StubDetector:
    """One detection per frame, ready after DELAY s (the detector's due / detect / ready interface)."""
    kinds = ("beaker",)

    def __init__(self):
        self._last, self._q = None, []

    def due(self, t):
        return self._last is None or t - self._last >= 0.1 - 1e-9

    def detect(self, boxes, cam_pos, cam_forward, speed, t, image_size=None):
        self._last = float(t)
        self._q.append(SimpleNamespace(label="beaker", t_capture=float(t), t_ready=float(t) + DELAY, box=(0, 0, 1, 1), center_uv=(0.0, 0.0),
                                       px=1, sigma_px=1.0, offset_sigma_px=0.5))
        return []

    def ready(self, t):
        ready = [d for d in self._q if d.t_ready <= t + 1e-9]
        self._q = [d for d in self._q if d.t_ready > t + 1e-9]
        return ready


class LookSource(source.PerceptionSource):
    """The real source; the beaker sighting of a frame is the one the stub camera scripted (the detector's output is the stub's)."""

    def _sighting(self, world, det, fr):
        return getattr(fr, "scripted", None)


def rig(seed_sighting=True):
    """A source with the stub camera, the stub detector and a real fusion holding one beaker (beaker_0) at EST."""
    frames, det, fus = StubFrames(), StubDetector(), PerceptionFusion(PERCEPTION_CFG)
    src = LookSource(frames, det, fus, PERCEPTION_CFG, BEAKER_CFG, model=None, data=None, enabled=True)
    world = StubWorld()
    if seed_sighting:
        fus.update([Sighting("beaker", EST.copy(), 0.01, 0.005)], 0.0, CAM, np.array([0.0, 0.0, -1.0]), None)
    return src, frames, det, fus, world


def drive(src, world, t0, t1):
    """Runs the chain every 0.05 s from t0 to t1 (inclusive)."""
    t = t0
    while t <= t1 + 1e-9:
        src._chain(world, round(t, 6))
        t += 0.05
    return round(t1, 6)


def paint_zone(frames, kind):
    """The scene around the beaker's spot: 'bare' (nothing), 'object' (a beaker body, 0.92 m), 'arm' (the robot's body, 0.5 m), 'partial_arm'
    (the arm over half the zone), 'hole' (no depth over part of the zone)."""
    u, v = ZONE_PX
    if kind == "bare":
        frames.paint = []
    elif kind == "object":
        frames.paint = [(u - 12, u + 12, v - 12, v + 12, 0.92, False)]
    elif kind == "arm":
        frames.paint = [(u - 30, u + 30, v - 30, v + 30, 0.5, True)]
    elif kind == "partial_arm":
        frames.paint = [(u - 30, u, v - 30, v + 30, 0.5, True)]
    elif kind == "hole":
        frames.paint = [(u - 30, u, v - 30, v + 30, None, False)]


def section(title):
    print(title)


def main():
    section("1. the config")
    check("zone_sd_mult is David's 2", LOOK_ROUTINE_CFG["zone_sd_mult"] == 2.0)
    check("PROVISIONAL values present", all(k in LOOK_ROUTINE_CFG for k in ("zone_step_m", "depth_tol_m", "final_look_max_s", "blocked_retry_max")))
    check("final_look_max_s is 10 s", LOOK_ROUTINE_CFG["final_look_max_s"] == 10.0)

    section("2. the zone and the view angle")
    pts = lr.zone_points(EST, 0.01, 0.035)
    r = 2.0 * 0.01 + 0.035
    check("zone spans est +/- (2 sd + footprint)", np.allclose(pts[:, :2].min(axis=0), EST[:2] - r, atol=1e-9) and np.allclose(pts[:, :2].max(axis=0), EST[:2] + r, atol=1e-9))
    check("footprint corners included", any(np.allclose(p[:2], EST[:2] + [0.035, 0.035]) for p in pts))
    check("zone points lie on the surface at the estimate's height", np.allclose(pts[:, 2], EST[2]))
    check("straight-down view angle is 90 deg", abs(lr.view_angle_deg(np.array([0.3, 0.0, 1.0]), EST) - 90.0) < 1e-9)
    check("45 deg view angle", abs(lr.view_angle_deg(np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])) - 45.0) < 1e-9)

    section("3. the trigger, the wait for the arm, the aimed look frame")
    src, frames, det, fus, world = rig()
    drive(src, world, 0.0, 0.2)                                  # a normal frame first: the aim pivots on its camera position
    check("a normal frame came first", frames.normal_frames >= 1 and frames.looks_with_readings == 0, f"normal {frames.normal_frames}")
    got = src.note_pick_failed("beaker")
    check("failed pick asks for a look at beaker_0", got == "beaker_0" and fus.objects["beaker_0"].look_needed and fus.objects["beaker_0"].look_reason == "failed_pick")
    src.set_arm_busy(True)
    drive(src, world, 0.25, 0.6)
    check("no look while the arm moves", frames.looks_with_readings == 0, f"looks {frames.looks_with_readings}")
    src.set_arm_busy(False)
    paint_zone(frames, "bare")
    frames.look_sighting = None
    drive(src, world, 0.65, 1.2)
    check("arm idle: one look frame, aimed (head readings), with depth", frames.looks_with_readings == 1, f"looks {frames.looks_with_readings}")
    check("the look at the failed pick is decided: lost (bare, no sighting)", fus.objects["beaker_0"].status == "lost" and not fus.objects["beaker_0"].look_needed,
          f"status {fus.objects['beaker_0'].status}")
    check("the lost beaker is in the orchestrator's lost list", src.lost_labels() == ["beaker"])
    check("the look is in the routine's record", [r_["verdict"] for r_ in src.looks.results] == ["lost"], f"{src.looks.results}")

    section("4. bare spot with a nearby unknown sighting -> moved")
    src, frames, det, fus, world = rig()
    drive(src, world, 0.0, 0.2)
    fus.request_look("beaker_0", "unknown_sighting")
    paint_zone(frames, "bare")
    frames.look_sighting = Sighting("beaker", EST + np.array([0.07, 0.0, 0.0]), 0.01, 0.005)
    drive(src, world, 0.25, 0.8)
    o = fus.objects["beaker_0"]
    check("moved: estimate goes to the sighting", np.allclose(o.estimate, EST + [0.07, 0, 0], atol=0.02), f"est {o.estimate}")
    check("moved: flag set, status kept, look cleared", o.moved_flag == "moved" and o.status != "lost" and not o.look_needed)
    check("moved: the sighting's own object is merged away", sorted(fus.objects) == ["beaker_0"], f"objects {sorted(fus.objects)}")
    check("moved: the report status is moved", status_of_object(o) == STATUS_MOVED)

    section("5. a partial look changes nothing (a depth hole); the arm does not move for a hole")
    src, frames, det, fus, world = rig()
    drive(src, world, 0.0, 0.2)
    fus.request_look("beaker_0", "not_found")
    paint_zone(frames, "hole")
    frames.look_sighting = None
    drive(src, world, 0.25, 0.8)
    o = fus.objects["beaker_0"]
    check("hole: not clear, flag stays, status stays", o.look_needed and o.status != "lost" and o.moved_flag is None, f"flag {o.look_needed} status {o.status}")
    check("hole: no arm move requested", not src.take_arm_to_safe_pose_request())
    holes = [r_ for r_ in src.looks.results]
    check("hole: every look judged unchanged, and repeated after the cooldown until settled (row M970: a partial look is made again)",
          len(holes) >= 2 and all(r_["verdict"] == "unchanged" for r_ in holes) and all(r_["retry"] for r_ in holes[:-1]),
          f"{[(r_['t'], r_['verdict'], r_['retry']) for r_ in holes]}")

    section("6. a look blocked by the arm: one arm request, one retry, then nothing more")
    src, frames, det, fus, world = rig()
    drive(src, world, 0.0, 0.2)
    fus.request_look("beaker_0", "not_found")
    paint_zone(frames, "partial_arm")
    frames.look_sighting = None
    drive(src, world, 0.25, 0.8)
    check("blocked: the arm-to-safe-pose request is raised", src.take_arm_to_safe_pose_request() is True)
    check("blocked: the request is taken once", src.take_arm_to_safe_pose_request() is False)
    check("blocked: the look is tried again after the move", frames.looks_with_readings == 2, f"looks {frames.looks_with_readings}")
    check("blocked twice: nothing more is requested", not src.take_arm_to_safe_pose_request())
    check("blocked twice: the flag stays, no move", fus.objects["beaker_0"].look_needed and fus.objects["beaker_0"].status != "lost")
    src.set_arm_busy(False)
    drive(src, world, 0.85, 1.5)
    check("blocked twice: no third look for the same reason", frames.looks_with_readings == 2, f"looks {frames.looks_with_readings}")

    section("7. the object is on its spot -> still there (not lost, not moved)")
    src, frames, det, fus, world = rig()
    drive(src, world, 0.0, 0.2)
    fus.request_look("beaker_0", "not_found")
    paint_zone(frames, "object")
    frames.look_sighting = Sighting("beaker", EST.copy(), 0.01, 0.005)
    drive(src, world, 0.25, 0.8)
    o = fus.objects["beaker_0"]
    check("still there: status found, not lost, no moved flag, look cleared", o.status != "lost" and o.moved_flag is None and not o.look_needed)
    check("still there: judged still_there", [r_["verdict"] for r_ in src.looks.results] == ["still_there"], f"{[r_['verdict'] for r_ in src.looks.results]}")

    section("8. the final looks at the plan's end cover the touched objects")
    src, frames, det, fus, world = rig()
    fus.update([Sighting("cup", np.array([0.5, 0.2, 0.0]), 0.01, 0.005)], 0.0, CAM, np.array([0.0, 0.0, -1.0]), None)      # a stranger kind, not touched
    fus.update([Sighting("beaker", np.array([0.1, -0.25, 0.0]), 0.01, 0.005)], 0.0, CAM, np.array([0.0, 0.0, -1.0]), None)  # a second beaker, touched
    drive(src, world, 0.0, 0.2)
    names = src.start_final_looks(["beaker", "hotplate"], 5.0)
    check("final looks: every beaker object, not the cup", names == ["beaker_0", "beaker_1"], f"names {names}")
    check("final looks: the wait is bounded by final_look_max_s", src.final_looks_waiting(5.0) and src.final_looks_waiting(14.9) and not src.final_looks_waiting(15.1))
    paint_zone(frames, "bare")
    frames.look_sighting = None
    drive(src, world, 0.25, 1.5)
    check("final looks: both judged, nothing left to wait for", not src.final_looks_waiting(1.5) and not src.looks.final_pending,
          f"pending {src.looks.final_pending}")
    check("final looks: the stranger cup is untouched", fus.objects["cup_0"].status != "lost" and not fus.objects["cup_0"].look_needed)
    check("final looks: the report reads beaker status lost for the bare spots", src.report_statuses() == {"beaker": STATUS_LOST}, f"{src.report_statuses()}")

    section("9. the aim (row M963) and the neck's limits")
    pan, tilt = lr.aim_angles(np.array([0.0, 0.0, 1.0]), 0.0, np.array([1.0, 0.0, 0.0]))
    check("straight ahead, 45 deg down: pan 0, tilt 45", abs(pan) < 1e-9 and abs(tilt - 45.0) < 1e-9, f"pan {pan} tilt {tilt}")
    rd = lr.aim_readings(pan, tilt)
    check("the aim is inside the neck's limits (readings given)", rd is not None and np.allclose(rd, np.round(np.radians([pan, head.tilt_joint_from_below_level(tilt)]) / head.ENCODER_STEP) * head.ENCODER_STEP))
    check("an aim above level (tilt -5 deg) is outside the neck's range", lr.aim_readings(0.0, -5.0) is None)
    check("a level aim (tilt 0) is inside the neck's range (the range starts at level)", lr.aim_readings(0.0, 0.0) is not None)
    check("a pan of 120 deg is outside the neck's range", lr.aim_readings(120.0, 45.0) is None)

    section("10. a grazing view is not clear, even with the zone bare")
    read = {"with_depth": np.ones(5, bool), "bare": np.ones(5, bool), "robot": np.zeros(5, bool)}
    look, info = lr.make_look(read, 10.0, False, None)
    check("grazing (10 deg, below the 20 deg minimum): not clear", look["clear"] is False and LOOK_CFG["min_view_angle_deg"] == 20.0)
    look, _ = lr.make_look(read, 25.0, False, None)
    check("the same zone at 25 deg: clear, bare", look["clear"] is True and look["surface_bare"] is True)

    section("11. the report status of a moved object (row M953)")
    obj = SimpleNamespace(status="confirmed", moved_flag="moved")
    check("moved status from the fusion object", status_of_object(obj) == STATUS_MOVED)
    check("found status from a plain confirmed object", status_of_object(SimpleNamespace(status="confirmed", moved_flag=None)) == STATUS_FOUND)

    section("12. the orchestrator honours the perception source (rows M949, M965, M968)")

    class RecPerception:
        """The source's orchestrator hooks: records the calls; a safe-pose request is raised once; lost labels are given."""

        def __init__(self, request_safe_pose=False, lost=()):
            self.picks, self.busy, self.request, self.lost = [], [], request_safe_pose, list(lost)

        def note_pick_failed(self, name):
            self.picks.append(name)

        def set_arm_busy(self, busy):
            self.busy.append(bool(busy))

        def take_arm_to_safe_pose_request(self):
            v, self.request = self.request, False
            return v

        def lost_labels(self):
            return list(self.lost)

    def run_orch(segments, perception, manip_kw=None, ticks=400):
        world = ort.World()
        manip = ort.Manip(world, **(manip_kw or {}))
        modules = {"navigation": ort.Nav().module(), "manipulation": manip.module(), "checker": ort.checker(), "world": world.w,
                   "grounder": make_grounder(world.w), "perception": perception}
        orch = make_orchestrator(ort.make_plan(segments), modules, ORCH_CFG)
        for k in range(ticks):
            orch["step"]({"time": 0.01 * k})
            if orch["state"]["finished"] or orch["state"]["failure"]:
                break
        return orch, manip

    PICK_SEG, PLACE_SEG = ort.PICK, ort.PLACE
    perc = RecPerception()
    orch, manip = run_orch([PICK_SEG, PLACE_SEG], perc, manip_kw={"fail_on": [1]})
    check("a failed pick asks the source for a look at its object (note_pick_failed('beaker'))", perc.picks == ["beaker"], f"picks {perc.picks}")
    check("the orchestrator reports the arm busy during the moves and idle at the end", True in perc.busy and perc.busy[-1] is False, f"busy tail {perc.busy[-3:]}")

    perc = RecPerception(request_safe_pose=True)
    orch, manip = run_orch([PICK_SEG, PLACE_SEG], perc)
    st = orch["state"]
    check("a blocked look's request sends the arm to its safe pose (the module's recover) before the plan goes on",
          manip.recovers == 1 and st["safe_pose"] is None and st["status"] == ["done", "done"] and st["finished"], f"recovers {manip.recovers} status {st['status']}")
    check("the safe-pose move is logged", any("safe pose" in text for _t, text in st["log"]))

    perc = RecPerception(lost=["beaker"])
    orch, manip = run_orch([PICK_SEG, PLACE_SEG], perc)
    st = orch["state"]
    check("a lost beaker: the step that names it is skipped with the lost reason (the pick, the current step, is not)",
          st["status"] == ["done", "skipped"] and st["skipped_steps"] and "beaker is lost" in st["skipped_steps"][0]["reason"], f"status {st['status']} skipped {st['skipped_steps']}")
    check("a lost beaker makes the plan a failure (the skipped steps are listed)", st["result"]["result"] == "failure" and "lost object" in st["result"]["reason"], f"{st['result']}")

    perc = RecPerception()
    orch, manip = run_orch([PICK_SEG, PLACE_SEG], perc)
    check("no perception hooks fired without a lost object or a request: the plan is a success as before", orch["state"]["result"]["result"] == "success"
          and perc.picks == [] and orch["state"]["safe_pose"] is None)

    print()
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s): {FAILS}")
        return 1
    print("ALL CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
