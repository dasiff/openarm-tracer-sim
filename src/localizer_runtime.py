"""The robot's own pose estimate in an episode (navigation stage 6, decision NAV-10).

LocalizerRuntime runs the robot's localization from its sensors alone, once per control tick, from the staging source:
  * the odometry sensor (src/odometry.py): the reported motion of each tick (the live base is read through the sensor door only);
  * the lidar (src/lidar.py): a scan on the scan cadence (scan_due): the measured ranges and beam states only;
  * the self-orientation procedure (src/self_orientation.py), in this order:
      START      the remembered start: the guesses around the stored last parked pose; the turn stops at confidence; a full turn without
                 confidence falls back to the full procedure as built (the whole-map start, the retries, the operator stop).
      TRACKING   the filter keeps running on the motion; the good fit is watched (the lost-again rule).
      STOPPING   lost again: the base stops (the procedure's motion stops; the robot must be at rest for base_stop_dwell_s).
      RELOCATING the full procedure again (the whole-map start), from the new pose; on confidence the robot is tracking again.
  * the base pose the world model holds when base_pose_source is "localizer" (src/base_pose_source.py): the reported pose, its spread as the
    covariance, a level base. While relocating the pose is held at its last value (the robot does not know where it is).

The truth is never read here. The test harness may pass `truth` (a callable returning the true (x, y, heading) through the oracle) for the log only.

Every tick is logged in self.rows (time, phase, procedure state, reported pose, spreads, reported motion, scan flag, and the truth when given).
Every occurrence is logged in self.events (start, fallback, handover, lost again, relocation start and end, failure).
"""

import math

import numpy as np

from src import robot_specs
from src.localization_map import base_rest_height
from src.lidar import scan_due
from src.self_orientation import SelfOrientation
from src.world_model import BasePose

LOC = robot_specs.LOCALIZER_SPECS
WAITING, START, TRACKING, STOPPING, RELOCATING, FAILED = "waiting", "start", "tracking", "stopping", "relocating", "failed"


def confidence_belt(pos_sd_m, heading_sd_rad, specs=None):
    """The confidence belt at the handover (N7, David 2026-12-11; row NAV-15): the drive starts only if the estimate's position spread (m) and heading
    spread (rad) are both at or inside the belt limits (LOCALIZER_SPECS drive_confident_pos_sd_m and drive_confident_heading_sd_rad). A NaN spread fails.

    Args:
        pos_sd_m (float): The position spread of the estimate (the larger axis of the x-y spread), metres.
        heading_sd_rad (float): The heading spread of the estimate, radians.
        specs (dict or None): LOCALIZER_SPECS. Defaults to the config.

    Returns:
        dict: "ok" (bool), "pos_sd_m", "heading_sd_rad" (as given) and the two limits.
    """
    s = LOC if specs is None else specs
    lim_pos, lim_head = float(s["drive_confident_pos_sd_m"]), float(s["drive_confident_heading_sd_rad"])
    ok = bool(pos_sd_m <= lim_pos and heading_sd_rad <= lim_head)
    return {"ok": ok, "pos_sd_m": float(pos_sd_m), "heading_sd_rad": float(heading_sd_rad), "limit_pos_sd_m": lim_pos, "limit_heading_sd_rad": lim_head}


class LocalizerRuntime:
    """One robot's localization for one episode (see the module docstring). Create it before the episode; the staging source calls begin() at its
    START phase and step(t) every control tick; the world model reads base_pose() and the base motion is command()."""

    def __init__(self, model, data, maps, odometry, lidar, remembered_pose, seed, truth=None, tilt=None, camera=None):
        """Args:
            model (mujoco.MjModel): The compiled model (the robot's footprint and home sweep are read from it, as in the procedure).
            data (mujoco.MjData): The live state. Read only through the odometry sensor and the lidar.
            maps (dict): The localization map (src/localization_map.py).
            odometry (OdometrySensor): The robot's odometry (made with this model). Reset here to the remembered pose (the robot's belief).
            lidar (Lidar): The robot's lidar.
            remembered_pose (tuple): (x, y, heading) of the stored last parked pose (the robot's belief at the start).
            seed (int): The seed of the procedure's guesses (each full procedure after a lost-again takes the next seed).
            truth (callable or None): ORACLE, log only: returns the true (x, y, heading).
            tilt (TiltSensor or None): the simulated IMU (NAV-16) the staging's lean check reads in localizer mode. Not used by the filter.
            camera (object or None): the neck camera's depth stand-in (src/depth_camera.py SimDepthCamera), given to every procedure (NAV-75).
                None: no depth check (the lidar-only procedure). make_localizer_runtime builds it from the switch LOCALIZER_SPECS camera_position_check.
        """
        self.model, self.data, self.maps = model, data, maps
        self.odometry, self.lidar = odometry, lidar
        self.truth = truth
        self.tilt = tilt
        self.camera = camera
        self.seed = int(seed)
        self.base_z = base_rest_height(model)
        self.remembered_pose = tuple(float(v) for v in remembered_pose)
        self.odometry.reset(*self.remembered_pose)
        self.n = 0                      # control ticks stepped
        self.t = 0.0
        self.phase = WAITING
        self.so = SelfOrientation(lidar, maps, model, seed=self.seed, remembered_pose=self.remembered_pose, camera=self.camera)
        self.procedures = 1             # procedures made (the first is the remembered start)
        self.relocations = []           # one record per lost-again: lost at, reported pose, relocated at, pose, turn, duration
        self.events = []                # every occurrence: (time s, event name, detail)
        self.rows = []                  # every tick (dicts)
        self.fail_reason = None
        self._pose = self.remembered_pose
        self._spreads = (float("nan"), float("nan"))
        self._vel = (0.0, 0.0, 0.0)
        self._last_t = None
        self._fallback_logged = False
        self._held = False              # the pose is held (not updated from the procedure): while the full procedure runs after a fallback, and while relocating

    # ------------------------------------------------------------------ the procedure's clock
    def begin(self):
        """Starts the procedure (the staging source's START phase). Before it, only the odometry is followed."""
        if self.phase != WAITING:
            return
        self.phase = START
        self.events.append((self.t, "start", "remembered start, turn at 15 deg/s until confident"))

    def step(self, t):
        """One control tick: the odometry's motion, then the lidar scan when due, then the procedure's tests and state changes.

        Args:
            t (float): The simulation time of this tick (seconds).
        """
        self.t = float(t)
        n = self.n
        self.n += 1
        tick = self.odometry.update(self.data, self.t)            # the sensor door: the reported motion of this tick
        self.so.on_tick(tick)
        dt = self.t - self._last_t if self._last_t is not None else 0.0
        self._last_t = self.t
        if dt > 0.0:
            h = self._pose[2]
            fwd = float(tick.reported_forward_m) / dt
            self._vel = (fwd * math.cos(h), fwd * math.sin(h), float(tick.reported_turn_rad) / dt)
        scanned = False
        if self.phase in (START, TRACKING, RELOCATING) and scan_due(n):
            self.so.on_scan(self.lidar.scan(self.data))          # the lidar door: ranges and beam states
            scanned = True
        if self.phase in (START, TRACKING, RELOCATING):
            self.so.after_tick(scanned)
        self._advance()
        if self.phase in (WAITING, START, TRACKING, STOPPING) and not self._held:
            self._pose = self.so.reported_pose()
            self._spreads = self._spread_now()
        self._log(tick, scanned)

    def _advance(self):
        """The changes of phase that follow from the procedure's state (after the tick's tests)."""
        s = self.so.state
        if self.so.fallback_time_s is not None and not self._fallback_logged:
            self._fallback_logged = True
            self._held = True           # the whole-map start has no pose of its own until it is located: the last pose is held
            self.events.append((self.t, "fallback", {"text": "remembered start: no confidence in the full turn; full self-orientation from here",
                                                     "last fit (time, cluster share, good fit)": self.so.fit_log[-5:]}))
        if self.phase == START:
            if s == "confident":
                self._handover("start")
            elif s == "stopped":
                self._fail(self.so.reason)
        elif self.phase == TRACKING:
            if s == "lost":
                self._lost()
        elif self.phase == STOPPING:
            if self.at_rest():
                self._relocate()
        elif self.phase == RELOCATING:
            if s == "confident":
                self._handover("relocation")
            elif s == "stopped":
                self._fail(self.so.reason)

    def _handover(self, kind):
        """The procedure's estimate is handed over: the robot tracks from here on (the filter keeps running on the motion)."""
        self.so.start_tracking()
        self._held = False
        self.phase = TRACKING
        pose = self.so.handover_estimate
        turn = self.so.handover_turn_rad
        self.events.append((self.t, f"handover ({kind})", {"pose": [round(v, 4) for v in pose],
                                                          "turn_deg": None if turn is None else round(math.degrees(turn), 1)}))
        if kind == "relocation":
            rec = self.relocations[-1]
            rec.update(relocated_t=self.t, relocated_pose=[round(v, 4) for v in pose],
                       relocation_turn_deg=None if turn is None else round(math.degrees(turn), 1))
            rec["duration_s"] = round(self.t - rec["lost_t"], 2)

    def _lost(self):
        """Lost again while tracking: the base stops, then the full procedure runs from the new pose (STOPPING, then RELOCATING)."""
        fit = self.so.fit_log[-1] if self.so.fit_log else None
        self.phase = STOPPING
        self.events.append((self.t, "lost again", {"pose": [round(v, 4) for v in self._pose],
                                                  "last good fit": None if fit is None else fit[2]}))
        self.relocations.append({"lost_t": self.t, "lost_pose": [round(v, 4) for v in self._pose]})

    def _relocate(self):
        """The base is at rest: the full procedure (the whole-map start) from here, with the next seed."""
        self.procedures += 1
        self._held = True               # the pose is held until the new procedure hands over
        self.so = SelfOrientation(self.lidar, self.maps, self.model, seed=self.seed + 1000 * (self.procedures - 1), remembered_pose=None,
                                  camera=self.camera)
        self.phase = RELOCATING
        self.events.append((self.t, "relocation started (full self-orientation)", {"procedure": self.procedures}))

    def _fail(self, reason):
        """The procedure stopped without confidence (or on the operator's stop): the staging fails."""
        self.phase = FAILED
        self.fail_reason = reason
        self.events.append((self.t, "stopped", reason))

    # ------------------------------------------------------------------ what the rest of the robot reads
    def at_rest(self):
        """True when the base has been stopped for base_stop_dwell_s (the reported speeds are below the stop limits)."""
        return (not self.so.loc.is_moving) and self.so.loc.still_s >= float(LOC["base_stop_dwell_s"])

    def handover_belt(self):
        """The confidence belt the drive needs (N7, David 2026-12-11; row NAV-15), for the filter's current spreads (confidence_belt)."""
        pos_sd, head_sd = self._spreads
        return confidence_belt(pos_sd, head_sd)

    def pose_known(self):
        """True when the pose is the procedure's own estimate (not held): tracking, or the remembered start before any fallback. The staging's
        clearance watch needs it; while the pose is held the watch is skipped."""
        return self.phase in (START, TRACKING) and not self._held

    def command(self):
        """The base motion the procedure asks for now: ("turn", rad/s), ("drive", m/s) or ("stop", 0.0). Tracking and waiting: stop."""
        if self.phase in (START, RELOCATING):
            kind, value = self.so.command()
            return ("stop", 0.0) if kind not in ("turn", "drive") else (kind, value)
        return ("stop", 0.0)

    def reported_pose(self):
        """The robot's pose estimate now: (x, y, heading) in metres and radians."""
        return self._pose

    def base_pose(self):
        """The base pose the world model holds (src/world_model.BasePose): the estimate, its spread as the covariance (x, y, heading), a level base."""
        x, y, h = self._pose
        sd_xy, sd_h = self._spreads
        cov = np.diag([sd_xy * sd_xy, sd_xy * sd_xy, sd_h * sd_h])
        vx, vy, wz = self._vel if self.phase in (START, TRACKING, STOPPING) else (0.0, 0.0, 0.0)
        return BasePose(float(x), float(y), float(self.base_z), float(h), (math.cos(h / 2), 0.0, 0.0, math.sin(h / 2)),
                        float(vx), float(vy), float(wz), cov)

    def _spread_now(self):
        """The filter's spreads: position (m) and heading (rad) of the current estimate."""
        est = self.so.loc.estimate()
        return (float(est["position_spread_m"]), float(est["heading_spread_rad"]))

    # ------------------------------------------------------------------ log
    def _log(self, tick, scanned):
        row = {"t": self.t, "phase": self.phase, "state": self.so.state, "x": self._pose[0], "y": self._pose[1], "h": self._pose[2],
               "sd_xy_m": self._spreads[0], "sd_heading_rad": self._spreads[1], "odo_forward_m": float(tick.reported_forward_m),
               "odo_turn_rad": float(tick.reported_turn_rad), "scanned": bool(scanned), "tx": float("nan"), "ty": float("nan"),
               "th": float("nan"), "err_xy_m": float("nan"), "err_heading_deg": float("nan"),
               "held": bool(self._held), "located": self.so.loc.phase == "located",
               "fit_cluster": self.so.fit_log[-1][1] if self.so.fit_log else float("nan"),
               "fit_good": self.so.fit_log[-1][2] if self.so.fit_log else float("nan")}
        if self.truth is not None:
            tx, ty, th = self.truth()                                   # ORACLE: the log only
            row.update(tx=tx, ty=ty, th=th, err_xy_m=math.hypot(self._pose[0] - tx, self._pose[1] - ty),
                       err_heading_deg=abs(math.degrees((self._pose[2] - th + math.pi) % (2 * math.pi) - math.pi)))
        self.rows.append(row)
