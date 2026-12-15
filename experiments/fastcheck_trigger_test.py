"""Fast-check trigger on the beaker estimate (Dec 14 run, item 2e; rows M750 to M752; PROVISIONAL values). Pure numpy, no MuJoCo.

Checks: the shrink rule (25 % triggers, 15 % does not), the move rule (11 mm triggers, 9 mm does not; the move is 3-D), a same-viewpoint
sighting never triggers (fusion's own same-viewpoint test, the sighting is claimed and adds no evidence), a new-viewpoint sighting that
shrinks the sigma triggers, a held object never triggers, nothing is due before the first check, and the same change does not trigger twice.

Run: python experiments/fastcheck_trigger_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception.fastcheck_trigger import FastCheckTrigger, adds_evidence  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting  # noqa: E402
from src.task_config import PERCEPTION_CFG as CFG  # noqa: E402

FAILS = []
DOWN = np.array([0.0, 0.0, -1.0])
CAM_A = np.array([0.0, 0.0, 1.0])      # the first viewpoint
CAM_B = np.array([0.5, 0.0, 1.0])      # 0.5 m away from CAM_A: beyond redraw_move_m (0.3 m), so a NEW viewpoint
P0 = np.zeros(3)


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def sighting(x, y=0.0, z=0.0, sigma=0.01):
    return Sighting(label="beaker", pos=np.array([x, y, z], dtype=float), sigma_m=sigma, floor_m=0.0)


def fresh(sigma=0.02, est=P0):
    """A trigger that has run one fast check at (sigma, est)."""
    t = FastCheckTrigger()
    t.ran(sigma, est)
    return t


def main():
    print("config (PROVISIONAL, rows M750 and M751)")
    check("config: shrink fraction is 0.20 and move is 0.010 m", abs(CFG["fastcheck_shrink_frac"] - 0.20) < 1e-12 and abs(CFG["fastcheck_move_m"] - 0.010) < 1e-12)
    check("trigger reads the config values", FastCheckTrigger().shrink_frac == CFG["fastcheck_shrink_frac"] and FastCheckTrigger().move_m == CFG["fastcheck_move_m"])

    print("shrink rule (M750)")
    t = fresh(sigma=0.020)
    check("shrink 25 % (0.020 to 0.015 m) triggers", t.due(0.015, P0, True) is True)
    check("shrink 15 % (0.020 to 0.017 m) does not trigger", t.due(0.017, P0, True) is False)
    check("sigma growing does not trigger", t.due(0.025, P0, True) is False)

    print("move rule (M751)")
    t = fresh(sigma=0.020)
    check("move 11 mm (along x) triggers", t.due(0.020, [0.011, 0.0, 0.0], True) is True)
    check("move 9 mm (along x) does not trigger", t.due(0.020, [0.009, 0.0, 0.0], True) is False)
    check("move is 3-D: 8 mm in x and 8 mm in y (11.3 mm) triggers", t.due(0.020, [0.008, 0.008, 0.0], True) is True)
    check("move is 3-D: 7 mm in x and 7 mm in y (9.9 mm) does not", t.due(0.020, [0.007, 0.007, 0.0], True) is False)

    print("same viewpoint never triggers (M752)")
    fus = PerceptionFusion(CFG)
    fus.update([sighting(0.0)], t=0.0, cam_pos=CAM_A, cam_forward=DOWN)
    obj = [o for o in fus.objects.values() if o.label == "beaker"][0]
    t = fresh(sigma=obj.sigma_m, est=obj.estimate)
    fus.update([sighting(0.03)], t=0.2, cam_pos=CAM_A, cam_forward=DOWN)       # 30 mm off, inside the gate: claimed, same viewpoint
    check("same viewpoint: the sighting is claimed and adds no evidence", obj.n_sightings == 2 and abs(obj.sigma_m - 0.01) < 1e-9 and np.allclose(obj.estimate, P0))
    check("same viewpoint: adds_evidence is False", adds_evidence(fus, obj, CAM_A, DOWN) is False)
    check("same viewpoint: the trigger does not fire", t.due(obj.sigma_m, obj.estimate, adds_evidence(fus, obj, CAM_A, DOWN)) is False)
    check("control: the same 30 mm move from a NEW viewpoint would fire", t.due(obj.sigma_m, obj.estimate + [0.03, 0.0, 0.0], True) is True)

    print("new viewpoint that shrinks the sigma (M750 and M752)")
    new_vp = adds_evidence(fus, obj, CAM_B, DOWN)
    check("new viewpoint: adds_evidence is True", new_vp is True)
    fus.update([sighting(0.0)], t=0.4, cam_pos=CAM_B, cam_forward=DOWN)        # fused: sigma 1 / sqrt(2 / 0.01^2) = 7.07 mm (shrink 29 %)
    check("new viewpoint: the fusion shrinks sigma by more than 20 %", obj.sigma_m < 0.8 * 0.01, f"sigma {obj.sigma_m * 1000:.2f} mm")
    check("new viewpoint: the trigger fires on the shrink", t.due(obj.sigma_m, obj.estimate, new_vp) is True)
    t.ran(obj.sigma_m, obj.estimate)
    check("after the check ran, the same state does not trigger again", t.due(obj.sigma_m, obj.estimate, True) is False)

    print("held objects and the first check")
    fus.set_held("beaker_0", (0.2, 0.0, 0.1))
    check("held: adds_evidence is False from a new viewpoint", adds_evidence(fus, obj, (CAM_B + [0.5, 0.0, 0.0]), DOWN) is False)
    t_new = FastCheckTrigger()
    check("before the first check nothing is due (shrink and move both large)", t_new.due(0.001, [1.0, 0.0, 0.0], True) is False)
    est = np.zeros(3)
    t_new.ran(0.020, est)
    est[0] = 1.0                                                              # the stored estimate is a copy
    check("the stored estimate is a copy", t_new.due(0.020, P0, True) is False)

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
