"""The weighing at the controller's own lift (DECIDED by David, 2026-12-01; decisions-log M369). One helper per hand.

It replaces the lift-off weighing of src/weigh_helper.py (M258, removed), which added upward effort until the pad rose 0.3 mm. That test read
the pad's springiness, not the beaker's weight (it underestimated the 0.200 kg beaker by 19 to 66 %).

Inputs per control tick, all signals a real arm has: the time t (s); the hand's load in newtons (src/weight_estimate.live_held_weight: the
motor torque minus the arm's own gravity torque, projected on the pad's vertical direction; positive = hanging down); the slow-motion flag of the
arm (src/held_load_valid.HeldLoadValidity); the measured pad height (m); the holding verdict (src/holding.HoldDetector); and this tick's gripper
event for the hand, "close", "open" or None.

step() returns "pause" (the loop holds the source for the reading), "resume" (the loop ends the pause), or None. On "resume" the loop reads
`result`: kind "weighed" with "kg" (the caller switches on the weight support, the held-mass ramp-in), or kind "bad" (warning already printed; no support).

One grasp, in order:
  zero     at a gripper close command: the mean of the hand's load over the last zero_window_s before it (the hand is empty).
  grasp    the pad height when the holding verdict turns on.
  trigger  holding, the pad at least lift_trigger_m above the grasp height, and no weighing yet for this grasp. The loop never lifts the arm itself.
  still    the slow-motion flag must hold for still_dwell_s. If the arm is not still within still_timeout_s of the trigger: bad reading.
  read     the mean load over read_window_s, minus the zero, divided by g: the weight in kg.
  check    under min_kg or over max_kg: bad reading. Otherwise the reading is good.
Once per grasp. The flag is reset when the hand's gripper opens.
A bad reading warns (arm, time, reason, value), gives no support and resumes. It never fails the episode.
"""

from collections import deque

import numpy as np

from src.weight_estimate import G


class LiftWeigh:
    """The weighing of one hand (see the module docstring). cfg: LIFT_WEIGH_CFG."""

    def __init__(self, side, cfg):
        self.side, self.cfg = side, cfg
        self.zero_N = None            # the hand-empty load (N), set at the last gripper close
        self.buf = deque()            # (t, load N) of the last zero_window_s seconds
        self.grasp_z = None           # the pad height when the holding verdict turned on (m)
        self.holding_prev = False
        self.weighed = False          # True once this grasp has been weighed (or failed): no second trigger until the gripper opens
        self.state = "idle"           # "idle", "still" (paused, waiting for still), "read" (paused, averaging)
        self.t_trigger = None
        self.t_read0 = None
        self.still_t0 = None
        self.read = []
        self.result = None            # the last outcome: {"kind": "weighed" | "bad", "kg", "reason", "value", "t_trigger", "t_resume", "pause_s", "zero_N", "mean_N"}
        self.log = []                 # entries {"t", "kind", ...}

    def _warn(self, t, reason, value):
        """Prints one warning line and logs it: never fails the episode."""
        print(f"[lift-weigh] WARNING {self.side} t={t:.2f} s: {reason} (value {value}); no weight support for this grasp", flush=True)
        self.log.append({"t": round(float(t), 4), "kind": "warning", "reason": reason, "value": value})

    def _finish(self, t, kind, kg=None, reason=None, value=None, mean_N=None):
        """Ends the pause: records the outcome, returns "resume"."""
        pause_s = None if self.t_trigger is None else round(float(t - self.t_trigger), 4)
        self.result = {"side": self.side, "kind": kind, "kg": kg, "reason": reason, "value": value, "t_trigger": self.t_trigger, "t_resume": float(t),
                       "pause_s": pause_s, "zero_N": self.zero_N, "mean_N": mean_N}
        if kind == "weighed":
            print(f"[lift-weigh] {self.side}: weight {kg:.4f} kg (zero {self.zero_N:.2f} N, mean load {mean_N:.2f} N); the held-mass support starts; "
                  f"paused {pause_s:.2f} s", flush=True)
            self.log.append({"t": round(float(t), 4), "kind": "weighed", "kg": round(float(kg), 5), "pause_s": pause_s})
        else:
            self._warn(t, reason, value)
            self.log.append({"t": round(float(t), 4), "kind": "bad", "reason": reason, "value": value, "pause_s": pause_s})
        self.state = "idle"
        self.still_t0, self.read = None, []
        return "resume"

    def step(self, t, load_N, still, pad_z, holding, gripper):
        """One control tick. Returns "pause", "resume" or None (see the module docstring)."""
        cfg = self.cfg
        if gripper == "close":                               # zero: the hand empty, the mean of the window before this tick
            if self.buf:
                self.zero_N = float(np.mean([v for _, v in self.buf]))
            self.log.append({"t": round(float(t), 4), "kind": "zero", "zero_N": None if self.zero_N is None else round(self.zero_N, 4)})
        if gripper == "open":
            self.weighed = False                             # a new grasp can be weighed
        self.buf.append((float(t), float(load_N)))
        while self.buf and self.buf[0][0] < t - cfg["zero_window_s"] - 1e-9:
            self.buf.popleft()
        if holding and not self.holding_prev:                # the grasp begins: the grasp height
            self.grasp_z = float(pad_z)
        self.holding_prev = bool(holding)
        if self.state == "idle":
            if holding and not self.weighed and self.grasp_z is not None and pad_z >= self.grasp_z + cfg["lift_trigger_m"]:
                self.weighed = True
                self.state, self.t_trigger, self.still_t0, self.read = "still", float(t), None, []
                self.log.append({"t": round(float(t), 4), "kind": "pause_start", "grasp_z": round(self.grasp_z, 5), "pad_z": round(float(pad_z), 5)})
                return "pause"
            return None
        # paused: the source is held until the reading is over
        if not holding:                                      # the grasp was lost during the pause: no reading
            return self._finish(t, "bad", reason="grasp lost during the pause", value=None)
        if self.state == "still":
            if still:
                if self.still_t0 is None:
                    self.still_t0 = float(t)
                if t - self.still_t0 >= cfg["still_dwell_s"] - 1e-9:
                    self.state, self.t_read0, self.read = "read", float(t), []
                    return None
            else:
                self.still_t0 = None
            if t - self.t_trigger >= cfg["still_timeout_s"] - 1e-9:
                return self._finish(t, "bad", reason=f"arm not still within {cfg['still_timeout_s']:.1f} s of the trigger", value=None)
            return None
        # state "read": average the load over read_window_s
        self.read.append(float(load_N))
        if t - self.t_read0 >= cfg["read_window_s"] - 1e-9:
            mean_N = float(np.mean(self.read))
            if self.zero_N is None:
                return self._finish(t, "bad", reason="no hand-empty zero (no gripper close seen)", value=None, mean_N=mean_N)
            kg = (mean_N - self.zero_N) / G
            if kg < cfg["min_kg"]:
                return self._finish(t, "bad", reason=f"under {cfg['min_kg']:.2f} kg", value=round(kg, 4), mean_N=mean_N)
            if kg > cfg["max_kg"]:
                return self._finish(t, "bad", reason=f"over {cfg['max_kg']:.2f} kg", value=round(kg, 4), mean_N=mean_N)
            return self._finish(t, "weighed", kg=kg, mean_N=mean_N)
        return None
