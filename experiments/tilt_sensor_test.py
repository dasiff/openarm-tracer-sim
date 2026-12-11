"""Pure checks of the simulated tilt sensor (navigation no-peeking step 5, N3; decision NAV-16): the noise and bias, the seeded repeat, the true lean,
the seeds, and the lean limit decision.

    python experiments/tilt_sensor_test.py

No MuJoCo model is loaded and no physics is stepped: the link pose is a stub (a data object with xpos and xmat per body, and a model with one base
body). Each check prints PASS or FAIL; the exit code is 0 when all pass.
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from src import localizer_setup, robot_specs  # noqa: E402
from src.task_config import STAGING_CFG  # noqa: E402
from src.tilt_sensor import TiltSensor, lean_trips  # noqa: E402

RESULTS = []


def check(name, ok, detail):
    RESULTS.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


def stub_model():
    """A model stand-in with one base body (id 1)."""
    return SimpleNamespace(body=lambda name: SimpleNamespace(id=1))


def stub_data(lean_deg):
    """A data stand-in whose base body (id 1) is tilted by lean_deg about the x axis (the up axis tips toward y)."""
    a = math.radians(lean_deg)
    xmat = np.zeros((3, 3, 3))
    xmat[1] = [[1.0, 0.0, 0.0], [0.0, math.cos(a), -math.sin(a)], [0.0, math.sin(a), math.cos(a)]]
    return SimpleNamespace(xpos=np.zeros((3, 3)), xmat=xmat.reshape(3, 9))


def specs(sd, bias=0.0):
    return {"sd_deg": sd, "bias_deg": bias}


# 1. The shipped values (PROVISIONAL, NAV-16).
check("TILT_SPECS values: sd 0.1 deg, bias 0.0 deg (NAV-16)",
      robot_specs.TILT_SPECS["sd_deg"] == 0.1 and robot_specs.TILT_SPECS["bias_deg"] == 0.0, str(robot_specs.TILT_SPECS))

# 2. True lean through the robot sensors door (no noise, no bias).
s0 = TiltSensor(stub_model(), seed=1, specs=specs(0.0))
for lean in (0.0, 0.7, 1.2):
    got = s0.read(stub_data(lean))
    check(f"a true lean of {lean} deg reads as {lean} deg with no noise and no bias", abs(got - lean) < 1e-9, f"read {got:.9f} deg")

# 3. Bias is added on every read.
sb = TiltSensor(stub_model(), seed=1, specs=specs(0.0, bias=0.3))
check("a bias of 0.3 deg shifts the reading by 0.3 deg", abs(sb.read(stub_data(0.5)) - 0.8) < 1e-9, f"read {sb.read(stub_data(0.5)):.9f} deg")

# 4. Noise statistics: 9000 reads (60 s at 150 Hz) on a level base with sd 0.1 deg.
sn = TiltSensor(stub_model(), seed=2026, specs=specs(0.1))
level = stub_data(0.0)
reads = np.array([sn.read(level) for _ in range(9000)])
mean, sd = float(reads.mean()), float(reads.std())
check("noise: mean of 9000 level reads is 0 (within 0.01 deg)", abs(mean) < 0.01, f"mean {mean:+.4f} deg")
check("noise: sd of 9000 level reads is 0.1 deg (within 5 %)", abs(sd - 0.1) < 0.005, f"sd {sd:.4f} deg")
peak = float(np.max(np.abs(reads)))
check("noise: the largest error in 60 s at 150 Hz is under the 1.0 deg lean limit (seed 2026)", peak < 1.0, f"peak {peak:.3f} deg")

# 5. Seeded repeat: the same seed gives the same readings; another seed does not.
a = TiltSensor(stub_model(), seed=7, specs=specs(0.1))
b = TiltSensor(stub_model(), seed=7, specs=specs(0.1))
c = TiltSensor(stub_model(), seed=8, specs=specs(0.1))
ra = [a.read(level) for _ in range(200)]
rb = [b.read(level) for _ in range(200)]
rc = [c.read(level) for _ in range(200)]
check("seeded: the same seed repeats the readings exactly", ra == rb, "200 reads")
check("seeded: another seed gives different readings", ra != rc, "200 reads")
check("seeded: the seed is kept on the sensor", a.seed == 7, f"seed {a.seed}")

# 6. Lean limit decision (pure): above the limit trips, at or below does not.
LIMIT = 1.0
check("limit: a lean of 1.2 deg trips the check (limit 1.0 deg)", lean_trips(1.2, LIMIT) is True, "1.2 > 1.0")
check("limit: a lean of 0.8 deg does not trip the check", lean_trips(0.8, LIMIT) is False, "0.8 < 1.0")
check("limit: a lean exactly at the limit does not trip (the check is 'above')", lean_trips(1.0, LIMIT) is False, "1.0 = 1.0")
check("limit: a reading through the sensor (true lean 1.2 deg, no noise) trips", lean_trips(TiltSensor(stub_model(), seed=1, specs=specs(0.0)).read(stub_data(1.2)), LIMIT),
      "true 1.2 deg")
check("limit: a reading through the sensor (true lean 0.8 deg, no noise) does not trip", not lean_trips(TiltSensor(stub_model(), seed=1, specs=specs(0.0)).read(stub_data(0.8)), LIMIT),
      "true 0.8 deg")
check("limit: the test's limit is the staging's drive_max_lean_deg (1.0 deg)", abs(float(STAGING_CFG["drive_max_lean_deg"]) - LIMIT) < 1e-12,
      f"STAGING_CFG drive_max_lean_deg {STAGING_CFG['drive_max_lean_deg']}")

# 7. Seeds: the tilt sensor gets S+5; the other seeds are unchanged.
sd5 = localizer_setup.seeds_for(5)
check("seeds: tilt is S+5 and the others keep their values (lidar S+1, odometry S+2, filter S+3, stored pose S+4)",
      sd5 == {"lidar": 6, "odometry": 7, "filter": 8, "remembered": 9, "tilt": 10}, str(sd5))
check("seeds: the default base seed gives tilt 5", localizer_setup.seeds_for(None)["tilt"] == 5, str(localizer_setup.seeds_for(None)))

n_pass = sum(ok for _, ok in RESULTS)
print(f"\n{n_pass}/{len(RESULTS)} checks passed")
sys.exit(0 if n_pass == len(RESULTS) else 1)
