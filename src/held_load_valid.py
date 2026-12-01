"""The held-load validity flag of the run record (M362, revised 2026-12-01 at David's request). Recording only: nothing reads it to control the arm.

The flag says when the held-load estimate can be trusted: the arm must be nearly still. It is computed from the MEASURED joint angles
only (the signals a real arm has), smoothed over a window of window_s seconds:
  speed: each joint's net change over the last window_s, divided by window_s (signed; joint chatter cancels out),
  acceleration: the change of that speed over one window, divided by window_s.
The estimate is valid while the largest joint speed is at most speed_rad_s AND the largest joint acceleration is at most acc_rad_s2.
Before a full window of history exists, the missing speed or acceleration counts as zero.
"""
from collections import deque

import numpy as np

_TOL_S = 0.01                                                # s: how far a stored sample may be from the wanted time


class HeldLoadValidity:
    """Per-arm validity from the measured joint angles of each side (one history per side)."""

    def __init__(self, sides, window_s, speed_rad_s, acc_rad_s2):
        self.sides = tuple(sides)
        self.window = float(window_s)
        self.speed_max = float(speed_rad_s)
        self.acc_max = float(acc_rad_s2)
        self.hist = {s: deque() for s in self.sides}           # (time, joint angles (7,)) for the last 2 windows

    def _at(self, buf, t, lag):
        """The stored sample closest to t - lag, or None when the history does not reach back that far."""
        target = t - lag
        if not buf or buf[0][0] > target + _TOL_S:                 # 10 ms: about 1.5 control ticks (the tick is 6.7 ms)
            return None
        best = min(buf, key=lambda e: abs(e[0] - target))
        return best[1]

    def update(self, t, q_by_side):
        """Adds this tick's measured joints ({side: (7,) radians}) at time t (s); returns {side: bool}, the validity of this tick."""
        out = {}
        w = self.window
        for s in self.sides:
            q = np.asarray(q_by_side[s], float)
            buf = self.hist[s]
            buf.append((float(t), q.copy()))
            while buf and buf[0][0] < t - 2 * w - _TOL_S:              # keep two windows of history
                buf.popleft()
            q_w = self._at(buf, t, w)
            q_2w = self._at(buf, t, 2 * w)
            v_now = (q - q_w) / w if q_w is not None else np.zeros_like(q)
            v_prev = (q_w - q_2w) / w if (q_w is not None and q_2w is not None) else np.zeros_like(q)
            a_now = (v_now - v_prev) / w
            out[s] = bool(np.max(np.abs(v_now)) <= self.speed_max and np.max(np.abs(a_now)) <= self.acc_max)
        return out
