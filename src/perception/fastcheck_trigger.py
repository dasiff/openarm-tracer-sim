"""Fast-check trigger for the perceived beaker estimate (Dec 14 run, item 2e; rows M750 to M752; PROVISIONAL values). Pure numpy.

The fast check is design tier (b) of the commit rule (design plan 17.7, row M561). It is NOT built, and nothing calls this module yet
(with the perception switch off the beaker estimate never changes, so nothing could fire). The rule:
  * the check re-runs when the object's estimate changes enough since the last fast check: the spread (sigma_m, the 1-D position sd the
    fusion keeps; the fusion has no covariance matrix) has shrunk by at least fastcheck_shrink_frac (sigma now <= (1 - frac) * sigma then),
    OR the position has moved by more than fastcheck_move_m;
  * a sighting from a viewpoint already used for the object never triggers (row M752): adds_evidence() is False for it, and so is any update
    to a held object (a held object takes no evidence);
  * before the first check (ran() never called) nothing is due: the first check belongs to the caller.
After a check, the caller calls ran() with the values the check used; the same change does not trigger twice.
"""

import numpy as np

from src.task_config import PERCEPTION_CFG as CFG


def adds_evidence(fusion, obj, cam, fwd):
    """True when a sighting of obj from (cam, fwd) would add evidence to it: the object is not held and the viewpoint is new (row M752).

    Args:
        fusion (PerceptionFusion): the fusion that holds obj.
        obj (WorldObject): the object the sighting claims.
        cam (array-like): the camera position of that frame, metres.
        fwd (array-like): the camera's forward direction of that frame (any length; normalised here).
    """
    fwd_unit = np.asarray(fwd, dtype=float)
    fwd_unit = fwd_unit / np.linalg.norm(fwd_unit)          # the same normalisation as the fusion's update()
    return (not obj.held) and fusion.is_new_viewpoint(obj, np.asarray(cam, dtype=float), fwd_unit)


class FastCheckTrigger:
    """Decides when the fast check re-runs for one object. Holds the sigma and estimate the last fast check used."""

    def __init__(self, cfg=CFG):
        """Args:
            cfg (dict): PERCEPTION_CFG: fastcheck_shrink_frac (fraction) and fastcheck_move_m (metres).
        """
        self.shrink_frac = float(cfg["fastcheck_shrink_frac"])
        self.move_m = float(cfg["fastcheck_move_m"])
        self.last = None          # (sigma_m, estimate) at the last fast check; None before the first

    def ran(self, sigma_m, estimate):
        """Records that a fast check ran with this sigma (metres) and estimate (3,) metres. The estimate is copied."""
        self.last = (float(sigma_m), np.asarray(estimate, dtype=float).copy())

    def due(self, sigma_m, estimate, new_evidence):
        """True when the fast check should re-run now.

        Args:
            sigma_m (float): the object's sigma now, metres.
            estimate (array-like): the object's estimate now (3,), metres.
            new_evidence (bool): True when this update added evidence from a new viewpoint (use adds_evidence()). False never triggers.

        Returns:
            bool: True if the spread shrank by at least shrink_frac, or the estimate moved more than move_m, since the last check.
        """
        if self.last is None or not new_evidence:
            return False
        sigma_then, est_then = self.last
        shrunk = float(sigma_m) <= (1.0 - self.shrink_frac) * sigma_then
        moved = float(np.linalg.norm(np.asarray(estimate, dtype=float) - est_then)) > self.move_m
        return bool(shrunk or moved)
