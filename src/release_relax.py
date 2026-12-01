"""Relax the arm at release (M364, David, 2026-12-01). Source-independent: it uses only the arm command stream, the gripper command,
the holding verdict and the measured joint angles. Logic only; the control loop (src/control_loop.py) calls it.

Per hand, per control tick:
  1. Trigger: the gripper's close-to-open command goes through while the hand is holding (the open-catch release, src/open_catch.py).
     If the hand is not holding, nothing happens.
  2. On the trigger tick the hand's joint target becomes the MEASURED joint angles minus the sag offset that is added after it, so the
     command sent to the arm equals the measured angles (the sag offset is the same value on this tick and the next, the sag estimate being
     frozen while the open is caught).
  3. The relaxed target stays while the source keeps sending the command it sent at the trigger: a new source command is "the same" when
     no joint differs from the reference by more than TOL_RAD (the safety filter's src_diff_tol_rad rule, SF-111).
  4. The first source command that differs ends the relax; that command passes unchanged.
"""

import numpy as np

from src.safety_filter.config import BRAKING

TOL_RAD = float(BRAKING["src_diff_tol_rad"])       # rad: the same 1e-9 tolerance as the safety filter's stop-release-on-reversal rule


class ReleaseRelax:
    """The relax state of each hand (sides given at construction)."""

    def __init__(self, sides):
        self.state = {s: None for s in sides}      # None, or {"q": relaxed target (7,), "ref": source command at the trigger (7,) or None, "t": time}
        self.last_end = {s: None for s in sides}   # the reason the last relax ended ("different command"), None if never ended

    def active(self, side):
        return self.state[side] is not None

    def trigger(self, side, measured_q, sag_offset, source_ref, holding, t=None):
        """The open passes for this hand. Returns the relaxed target (7,) when the relax starts, None when it does not (not holding).

        measured_q: the measured joint angles of the hand's arm now (7,), radians.
        sag_offset: the sag trim the loop adds to this hand's target (7,), radians.
        source_ref: the source's last arm command for this hand (7,), or None if the source never sent one (the next source command then ends the relax).
        """
        if not holding:
            return None
        q = np.asarray(measured_q, float) - np.asarray(sag_offset, float)
        ref = None if source_ref is None else np.asarray(source_ref, float).copy()
        self.state[side] = {"q": q.copy(), "ref": ref, "t": t}
        return q.copy()

    def gripper_close(self, side):
        """2026-12-01 (M364 amended, item 4): this hand's gripper command changes to close. Ends the relax (whatever the arm command). Returns the reason ('gripper close') or None when no relax was on."""
        if self.state[side] is None:
            return None
        self.state[side] = None
        self.last_end[side] = "gripper close"
        return "gripper close"

    def source_command(self, side, target):
        """A new arm command of this hand from a source (7,), radians. Returns (target to use, ended_reason or None).
        While the relax is on: a command equal to the reference (no joint more than TOL_RAD away) gives the relaxed target; a different one
        ends the relax and passes unchanged. With no relax on: the command passes unchanged."""
        st = self.state[side]
        target = np.asarray(target, float)
        if st is None:
            return target, None
        ref = st["ref"]
        if ref is not None and float(np.max(np.abs(target - ref))) <= TOL_RAD:
            return st["q"].copy(), None
        self.state[side] = None
        self.last_end[side] = "different command"
        return target, "different command"
