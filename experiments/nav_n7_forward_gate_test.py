"""Pure checks of the N7 rules (navigation no-peeking step 4; decision NAV-15): no forward move before confidence, and the confidence belt at the handover.

    python experiments/nav_n7_forward_gate_test.py

No MuJoCo model is loaded and no physics is stepped: the procedure is fed stub scans and a stub filter. Each check prints PASS or FAIL;
the exit code is 0 when all pass. The pinned (sim-truth) follow tests are not touched by this file.
"""

import copy
import math
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from src import robot_specs  # noqa: E402
from src.lidar import RANGE  # noqa: E402
from src.localizer_runtime import confidence_belt  # noqa: E402
from src.self_orientation import SelfOrientation, TWO_PI  # noqa: E402

RESULTS = []


def check(name, ok, detail):
    RESULTS.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


class _StubLoc:
    """A filter stand-in: no updates, a few guesses for the replay snapshot."""

    def __init__(self):
        self.particles = np.zeros((4, 3))
        self.weights = np.full(4, 0.25)
        self.phase = "lost"
        self.phase_log = []
        self.updates = 0

    def maybe_update(self):
        return None


def _procedure(allow_forward, remembered=None, clear=True, circle_m=0.6, allow_creep=None):
    """A SelfOrientation without its map or model: the clear circle is circle_m, the scan is clear (5 m returns) or blocked (0.3 m returns).
    allow_creep sets allow_creep_while_lost (NAV-40); None means the same as allow_forward, so the N7-off checks mean both switches off."""
    allow_creep = allow_forward if allow_creep is None else allow_creep
    n = 360
    lidar = SimpleNamespace(mount=(0.0, 0.0), beam_angles=np.linspace(-math.pi, math.pi, n, endpoint=False),
                            specs={"min_range_m": 0.15, "max_range_m": 10.0})
    rng_m = 5.0 if clear else 0.3
    scan = SimpleNamespace(ranges=np.full(n, rng_m), states=np.full(n, RANGE))
    so = SelfOrientation.__new__(SelfOrientation)
    so.so = dict(robot_specs.SELF_ORIENTATION_SPECS, allow_forward_before_confident=allow_forward, allow_creep_while_lost=allow_creep)
    so.lidar = lidar
    so.loc = _StubLoc()
    so.radius_m, so.clear_radius_m = circle_m, circle_m
    so.half_width_m, so.half_length_m = 0.31, 0.6
    so.state, so.status, so.reason = "idle", None, None
    so.tries, so.turn_done_rad, so.total_turn_rad = 0, 0.0, 0.0
    so.face_target_rad, so.face_done_rad, so.driven_m = 0.0, 0.0, 0.0
    so.confirm_run, so.lost_run, so.time_s, so.scan_count = 0, 0, 0.0, 0
    so.first_scan_time_s, so.confident_time_s, so.confident_estimate = None, None, None
    so.open_choices, so.cluster_log, so.tries_log, so.fit_log = [], [], [], []
    so.guess_snapshot, so.clear_nearest_m, so.creep_done_m, so.creep_first_nearest_m = None, None, 0.0, None
    so.search, so.confirmed_turn_rad = None, None
    so.handover_time_s, so.handover_estimate, so.handover_turn_rad = None, None, None
    so.remembered_pose = None if remembered is None else tuple(remembered)
    so.fallback_time_s = None
    so._whole_map_start = lambda: None                                     # the global start needs the map; not under test here
    so._latest_scan = lambda: scan
    so.depth = None                                                       # item 3g: no camera in this fixture (the lidar-only procedure)
    so.creep_entered = 0
    real_creep = SelfOrientation._creep_tests

    def counted_creep(self=so):
        so.creep_entered += 1
        return real_creep(so)
    so._creep_tests = counted_creep
    return so


def _tick_idle(so):
    """One idle tick with a scan: the clear-circle decision."""
    so.after_tick(True)


def main():
    # 1. config values (the belt and the switch as decided)
    LOC = robot_specs.LOCALIZER_SPECS
    SO = robot_specs.SELF_ORIENTATION_SPECS
    check("config: belt values 0.03 m and 0.02 rad, switch False (NAV-15)",
          LOC["drive_confident_pos_sd_m"] == 0.03 and LOC["drive_confident_heading_sd_rad"] == 0.02 and SO["allow_forward_before_confident"] is False,
          f"pos {LOC['drive_confident_pos_sd_m']}, heading {LOC['drive_confident_heading_sd_rad']}, switch {SO['allow_forward_before_confident']}")

    # 2. the belt decision (pure)
    b_in = confidence_belt(0.02, 0.01)
    b_edge = confidence_belt(0.03, 0.02)
    b_pos = confidence_belt(0.031, 0.01)
    b_head = confidence_belt(0.02, 0.021)
    b_nan = confidence_belt(float("nan"), 0.01)
    check("belt: inside passes, on the limit passes, over either limit fails, NaN fails",
          b_in["ok"] and b_edge["ok"] and (not b_pos["ok"]) and (not b_head["ok"]) and (not b_nan["ok"]),
          f"inside {b_in['ok']}, edge {b_edge['ok']}, pos over {b_pos['ok']}, heading over {b_head['ok']}, NaN {b_nan['ok']}")
    tight = confidence_belt(0.02, 0.01, specs={"drive_confident_pos_sd_m": 0.01, "drive_confident_heading_sd_rad": 0.02})
    check("belt: the limits come from the specs passed in", (not tight["ok"]) and tight["limit_pos_sd_m"] == 0.01,
          f"with a 1 cm limit, 2 cm spread is {'ok' if tight['ok'] else 'not ok'}")

    # 3. the forward-move gate, switch False (the build)
    so = _procedure(False, clear=False)
    _tick_idle(so)
    check("N7 gate off: a start that is not clear stops, no creep entered, reason says why",
          so.state == "stopped" and so.creep_entered == 0 and so.reason == "start not clear: N7 forbids the creep" and so.command() == ("stop", 0.0),
          f"state {so.state}, creep entered {so.creep_entered}, reason {so.reason!r}, command {so.command()}")
    check("N7 gate off: the not-clear start records its nearest return (the report keeps it)", so.clear_nearest_m is not None and so.creep_first_nearest_m is not None,
          f"nearest {so.creep_first_nearest_m}")

    so = _procedure(False, clear=True)
    _tick_idle(so)
    check("N7 gate off: a clear start turns in place (no forward move)", so.state == "turn" and so.command() == ("turn", math.radians(robot_specs.SELF_ORIENTATION_SPECS["turn_rate_deg_s"])),
          f"state {so.state}, command {so.command()}")

    # 4. the retry-drive gate, switch False: a full turn without confidence (not the remembered start)
    so = _procedure(False, clear=True)
    so.state, so.tries, so.turn_done_rad = "turn", 1, TWO_PI
    so.after_tick(False)
    check("N7 gate off: a failed full turn stops before the retry drive, reason says why",
          so.state == "stopped" and so.reason == "full turn failed: N7 forbids the retry drive" and so.open_choices == [] and so.command() == ("stop", 0.0),
          f"state {so.state}, reason {so.reason!r}, open choices {so.open_choices}")
    check("N7 gate off: the failed try is in the try log and the guesses are kept for replay", len(so.tries_log) == 1 and so.guess_snapshot is not None,
          f"tries_log {len(so.tries_log)}, snapshot {so.guess_snapshot is not None}")

    # 5. the same full turn with the switch True (David's comparison): the retry drive is chosen
    so = _procedure(True, clear=True)
    so.state, so.tries, so.turn_done_rad = "turn", 1, TWO_PI
    so.after_tick(False)
    check("N7 switch on: a failed full turn chooses the retry drive (old behaviour)", so.state in ("face", "drive") and len(so.open_choices) == 1,
          f"state {so.state}, open choices {so.open_choices}")
    so = _procedure(True, clear=False)
    _tick_idle(so)
    check("N7 switch on: a not-clear start creeps (old behaviour)", so.state == "creep" and so.creep_entered == 1, f"state {so.state}, creep entered {so.creep_entered}")

    # 6. the remembered start keeps its fallback (in place: the full procedure's whole-map start), with the switch off
    so = _procedure(False, remembered=(0.5, -0.3, 0.4), clear=True)
    so.state, so.tries, so.turn_done_rad = "turn", 1, TWO_PI
    so.after_tick(False)
    check("N7 gate off: a remembered start whose turn fails still falls back to the full procedure (no forward move, no stop)",
          so.fallback_time_s is not None and so.remembered_pose is None and so.state == "idle",
          f"fallback at {so.fallback_time_s}, state {so.state}, remembered {so.remembered_pose}")

    # 7. the build (NAV-40): the creep to clear space is on before confidence, the retry drive is off
    check("config: creep allowed before confidence (NAV-40), retry drive off (NAV-15)",
          SO["allow_creep_while_lost"] is True and SO["allow_forward_before_confident"] is False,
          f"creep {SO['allow_creep_while_lost']}, retry {SO['allow_forward_before_confident']}")
    n = 360
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    rear = np.full(n, 5.0)
    rear[np.abs(angles) > 2.5] = 0.3                        # a return close behind: the clear circle fails, the forward strip is clear
    states = np.full(n, RANGE)

    def _scan(ranges):
        return SimpleNamespace(ranges=ranges, states=states)

    so = _procedure(False, allow_creep=True, clear=False)
    so._latest_scan = lambda: _scan(rear)
    _tick_idle(so)
    check("NAV-40 build: a not-clear start creeps before confidence (clear space ahead)",
          so.state == "creep" and so.creep_entered == 1 and so.reason is None, f"state {so.state}, creep entered {so.creep_entered}, reason {so.reason!r}")
    so.after_tick(True)
    check("NAV-40 build: the creep keeps going while the forward strip is clear",
          so.state == "creep" and so.reason is None, f"state {so.state}, reason {so.reason!r}")
    blocked = rear.copy()
    blocked[n // 2] = 0.7                                   # a return 0.7 m straight ahead, inside the strip (half length 0.6 + step 0.1 + margin 0.1)
    so._latest_scan = lambda: _scan(blocked)
    so.after_tick(True)
    check("NAV-40 build: the creep re-checks the strip each scan and stops when it is blocked",
          so.state == "stopped" and so.reason == "no clear space to turn" and so.command() == ("stop", 0.0),
          f"state {so.state}, reason {so.reason!r}, command {so.command()}")

    so = _procedure(False, allow_creep=True, clear=False)
    so._latest_scan = lambda: _scan(rear)
    so.state, so.creep_done_m = "creep", float(robot_specs.SELF_ORIENTATION_SPECS["creep_max_m"])
    so.after_tick(True)
    check("NAV-40 build: the creep stops at creep_max_m without a clear circle",
          so.state == "stopped" and so.reason == "no clear space to turn", f"state {so.state}, reason {so.reason!r}")

    so = _procedure(False, allow_creep=True, clear=True)
    so.state, so.tries, so.turn_done_rad = "turn", 1, TWO_PI
    so.after_tick(False)
    check("NAV-40 build: with the creep on, a failed full turn still stops before the retry drive",
          so.state == "stopped" and so.reason == "full turn failed: N7 forbids the retry drive" and so.open_choices == [],
          f"state {so.state}, reason {so.reason!r}")

    failed = [n for n, ok in RESULTS if not ok]
    print(f"{len(RESULTS) - len(failed)} of {len(RESULTS)} checks passed")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
