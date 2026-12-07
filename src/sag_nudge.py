"""The nudging sag rule: the second option of the sag layer (SAG_LAYER_CFG["rule"] == "nudge"; row SF-139, David 2026-11-26).

It is the integrating rule of commit 8e45fac, moved here from the test-only patch experiments/sag_nudge_rule.py (retired with this change). The
measure rule (src/sag_layer.py, the default) and this rule share everything in the layer except the update of the learned correction, which is
described below. src/sag_layer.SagLayer.correct calls correct() here when the rule is "nudge".

What the rule does, per arm, every control tick:
  1. Expected joints: a first-order motor filter of the reference (REF = bridge output minus dq, the layer's stored reference), tau_j per joint
     (SagLayer.tau). Set to the measured joints on the first tick and after a non-finite tick.
  2. Leak: the learned hand-space correction C (p, r) decays by exp(-dt / nudge_leak_tau_s) on every tick, not while the release freeze or a
     held-mass ramp runs (the "5 s fade", SF-118).
  3. Error: e = J (expected - measured), the pad twist error in hand space (J = the pad Jacobian at the measured joints).
  4. Integral: C += gain * e * dt (gain PICK_PLACE_CFG sag_gain_per_s), each part clipped to its hand limit (sag_max_m, sag_max_rad). Not while the
     release freeze or a held-mass ramp runs (M226, M238).
  5. Command: the source target plus the damped straight-line joint change that gives C (MINK_CFG damping).

Shared with the measure rule (in src/sag_layer.py): every control tick; the reference REF = output - dq; the skip rules (no reference yet,
bridge suspension, non-finite values, held-mass ramps and the release freeze); the release freeze (M226: the estimate keeps its value from the
open catch's ramp-out until the gripper opens); no reset on release; the logging. The nudge's own skip keys are "held_ramp" and "open_hold",
the same as the measure rule's, so the logs read the same.
"""

import numpy as np

from src import robot_sensors as rs
from src import held_mass_ramp as hmr
from src.task_config import MINK_CFG, PICK_PLACE_CFG, SAG_LAYER_CFG


def _clip_norm(v, limit):
    """Scale vector v down to norm `limit` when it is longer (a vector of the same direction)."""
    n = float(np.linalg.norm(v))
    return v if n <= limit else v * (limit / n)


def correct(self, q_src, data, t, nominal_dt):
    """The command (7 joint targets) for the source's targets q_src (7), at time t, under the nudging rule. `self` is the SagLayer of one arm
    (its state and the shared helpers are used here; the caller checked the layer is enabled)."""
    q_src = np.asarray(q_src, float)
    dt = nominal_dt if self.t_last is None else min(t - self.t_last, nominal_dt)     # after a pause only one nominal period is integrated
    if dt <= 0.0:                                                                        # a second command in the same tick: nothing new to update
        self.guard_count += 1
        return q_src.copy() if self.last_cmd is None else self.last_cmd.copy()
    self.t_last = t
    q_meas = rs.joint_angles(data, self.arm.qadr)
    J = self._jacobian(data)
    # 1: the expected joints (motor filter of the reference)
    if getattr(self, "expected_reset", True) or self.expected is None:
        self.expected = q_meas.copy()
        self.expected_reset = False
    elif self.refs:
        self.expected = self.expected + (dt / self.tau) * (self.refs[-1][1] - self.expected)
    # the freeze: the release freeze (open_hold) or a held-mass ramp; neither the leak nor the integral runs while it lasts
    frozen_ramp = hmr.ramp_running(self.model, self.side, t)
    frozen = frozen_ramp or self.open_hold
    # 2: leak, on a trial copy
    trial = {"p": self.C["p"].copy(), "r": self.C["r"].copy()}
    if not frozen:
        decay = float(np.exp(-dt / float(SAG_LAYER_CFG["nudge_leak_tau_s"])))
        trial["p"] = trial["p"] * decay
        trial["r"] = trial["r"] * decay
    skip = None
    if len(self.refs) < 2:
        skip = "no_reference"
    elif self.suspended:
        skip = "suspended"
    elif self.nonfinite_last:
        skip = "nonfinite"
    if skip is None and not np.all(np.isfinite(self.expected)):
        skip = "nonfinite"
        self.expected_reset = True
    self.last_meas = q_meas.copy()
    if skip is None:
        # 3: the error in hand space
        e = J @ (self.expected - q_meas)
        if not np.all(np.isfinite(e)):
            skip = "nonfinite"
            self.nonfinite_last = True
        elif frozen:
            skip = "held_ramp" if frozen_ramp else "open_hold"
        else:
            # 4: the integral, clipped to the hand limits
            gain = float(PICK_PLACE_CFG["sag_gain_per_s"])
            trial["p"] = _clip_norm(trial["p"] + gain * e[:3] * dt, PICK_PLACE_CFG["sag_max_m"])
            trial["r"] = _clip_norm(trial["r"] + gain * e[3:] * dt, PICK_PLACE_CFG["sag_max_rad"])
            self.last_hand_error, self.last_expected = e.copy(), self.expected.copy()    # logging: the hand-space error (6); last_error stays the joint-space sag of the measure rule
    if skip is not None:
        self.skips[skip] += 1
    self.clip_scale = 1.0
    self.C["p"], self.C["r"] = trial["p"], trial["r"]
    # 5: the command: the damped straight-line joint change that gives C
    lam = float(MINK_CFG["damping"])
    e_off = np.concatenate([self.C["p"], self.C["r"]])
    dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), e_off)
    cmd = q_src + dq
    if not (np.all(np.isfinite(cmd)) and np.all(np.isfinite(dq))):
        cmd = q_src.copy()
        dq = np.zeros(7)
        self.nonfinite_count += 1
        self.nonfinite_last = True
    else:
        self.nonfinite_last = False
    self.dq = dq
    self.last_cmd = cmd.copy()
    return cmd
