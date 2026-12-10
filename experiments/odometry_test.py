"""Tests of the simulated wheel odometry (navigation stage 3; src/odometry.py). Tests 1 to 5 use synthetic true trajectories (pure math, no simulator),
so they run in seconds.

    python experiments/odometry_test.py

1  level "none": the odometry pose equals the true pose along a path with straights and turns in place (float precision).
2  bias only (random error off): a 3 m straight reads 3.015 m; a 90 degree turn reads 90.9 degrees; a 90 degree turn then 3 m ends about 4.7 cm sideways.
3  random only (bias off), 500 seeded trials: the standard deviation of the final distance error after 3 m is 0.03 m and of the final heading after a
   90 degree turn is 1.8 degrees (each within 10 percent).
4  tick-rate independence: the same trajectories sampled at 150 Hz and at 30 Hz (1000 seeded trials each) give final-error standard deviations within
   10 percent of each other.
5  replay: the same seed gives the same output, bit for bit; a different seed gives different output.

Tests 6 (the staging run in the simulator) and 7 (the manual baseline) are not here: see experiments/odometry_staging_run.py and docs/reports.
"""

import copy
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src import robot_specs  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

RATE_HZ = 150.0      # the command tick (src/control_loop.py source_hz)
SPEED_M_S = 1.0      # the base speed of the synthetic straights
results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""), flush=True)


def custom_specs(distance_bias, turn_bias, random_scale):
    """The odometry specs with one custom level (the targets stay the configured ones)."""
    specs = copy.deepcopy(robot_specs.ODOMETRY_SPECS)
    specs["levels"]["custom"] = {"distance_bias_ratio": distance_bias, "turn_bias_ratio": turn_bias, "random_error_scale": random_scale}
    specs["odometry_error_level"] = "custom"
    return specs


def level_specs(name):
    """The configured specs with the level set to `name` (none, realistic or harsh)."""
    specs = copy.deepcopy(robot_specs.ODOMETRY_SPECS)
    specs["odometry_error_level"] = name
    return specs


def sample_path(segments, rate_hz, start=(0.0, 0.0, 0.0)):
    """True base poses sampled at rate_hz along segments: ("straight", metres) or ("turn", radians, seconds). Returns (time, x, y, heading) rows,
    the first one at the start pose."""
    x, y, h = start
    t = 0.0
    rows = [(t, x, y, h)]
    for seg in segments:
        if seg[0] == "straight":
            n = max(1, round(seg[1] / SPEED_M_S * rate_hz))
            step = seg[1] / n
            for _ in range(n):
                x += step * math.cos(h)
                y += step * math.sin(h)
                t += 1.0 / rate_hz
                rows.append((t, x, y, h))
        else:  # ("turn", angle, duration): turns in place at a steady rate
            n = max(1, round(seg[2] * rate_hz))
            step = seg[1] / n
            for _ in range(n):
                h += step
                t += 1.0 / rate_hz
                rows.append((t, x, y, h))
    return rows


def run_sensor(sensor, rows):
    """Feeds the true poses to the sensor, tick by tick. Returns the list of TickMotion records."""
    sensor.reset(rows[0][1], rows[0][2], rows[0][3])
    return [sensor.step_true(t, x, y, h) for (t, x, y, h) in rows]


def final_errors(specs, rate_hz, seeds, segments):
    """For each seed: the final distance error (sum of reported forward minus sum of true forward, metres) and the final heading error (radians)."""
    rows = sample_path(segments, rate_hz)
    distance, heading = [], []
    for seed in seeds:
        sensor = OdometrySensor(seed=seed, specs=specs)
        out = run_sensor(sensor, rows)
        distance.append(sum(r.reported_forward_m for r in out) - sum(r.true_forward_m for r in out))
        heading.append(wrap_angle(out[-1].odometry_heading_rad - rows[-1][3]))
    return np.array(distance), np.array(heading)


def test_1_level_none():
    print("\n1. level none: odometry equals the true pose", flush=True)
    segments = [("straight", 2.0), ("turn", math.pi / 2, 1.0), ("straight", 1.0), ("turn", -3 * math.pi / 4, 1.5), ("straight", 0.5),
                ("turn", math.pi / 6, 0.5)]
    rows = sample_path(segments, RATE_HZ)
    sensor = OdometrySensor(seed=1, specs=level_specs("none"))
    out = run_sensor(sensor, rows)
    worst = 0.0
    for (t, x, y, h), r in zip(rows, out):
        worst = max(worst, math.hypot(r.odometry_x_m - x, r.odometry_y_m - y), abs(wrap_angle(r.odometry_heading_rad - h)))
    check("none: the odometry pose matches the true pose on every tick", worst < 1e-9, f"largest difference {worst:.2e} (metres or radians)")
    sensor.reset(5.0, -2.0, 0.3)
    reset_error = max(abs(sensor.odometry_x - 5.0), abs(sensor.odometry_y + 2.0), abs(sensor.odometry_heading - 0.3))
    check("reset starts the odometry pose at the given pose", reset_error < 1e-12, f"largest difference {reset_error:.1e}")


def test_2_bias_only():
    print("\n2. bias only (random error off)", flush=True)
    specs = custom_specs(1.005, 1.01, 0.0)
    out = run_sensor(OdometrySensor(seed=1, specs=specs), sample_path([("straight", 3.0)], RATE_HZ))
    reads = sum(r.reported_forward_m for r in out)
    check("a 3 m straight reads 3.015 m", abs(reads - 3.015) < 1e-9, f"reads {reads:.6f} m")
    out = run_sensor(OdometrySensor(seed=1, specs=specs), sample_path([("turn", math.pi / 2, 1.0)], RATE_HZ))
    turned = math.degrees(out[-1].odometry_heading_rad)
    check("a 90 degree turn reads 90.9 degrees", abs(turned - 90.9) < 1e-9, f"reads {turned:.6f} deg")
    rows = sample_path([("turn", math.pi / 2, 1.0), ("straight", 3.0)], RATE_HZ)
    out = run_sensor(OdometrySensor(seed=1, specs=specs), rows)
    true_x, true_y, true_h = rows[-1][1], rows[-1][2], rows[-1][3]
    dx, dy = out[-1].odometry_x_m - true_x, out[-1].odometry_y_m - true_y
    sideways = -math.sin(true_h) * dx + math.cos(true_h) * dy  # across the true final heading
    along = math.cos(true_h) * dx + math.sin(true_h) * dy
    check("a 90 degree turn then 3 m ends about 4.7 cm sideways from the truth", 0.045 <= abs(sideways) <= 0.050,
          f"sideways {100 * sideways:+.2f} cm, along the path {100 * along:+.2f} cm")


def test_3_random_only():
    print("\n3. random error only (bias off), 500 seeded trials", flush=True)
    specs = custom_specs(1.0, 1.0, 1.0)
    seeds = range(1, 501)
    distance, _ = final_errors(specs, RATE_HZ, seeds, [("straight", 3.0)])
    _, heading = final_errors(specs, RATE_HZ, seeds, [("turn", math.pi / 2, 1.0)])
    sd_d, sd_h = float(np.std(distance, ddof=1)), float(np.std(heading, ddof=1))
    check("3 m straight: standard deviation of the distance error is 0.03 m (within 10 percent)", abs(sd_d / 0.03 - 1) <= 0.10,
          f"measured {sd_d:.5f} m, ratio {sd_d / 0.03:.3f}")
    check("90 degree turn: standard deviation of the heading error is 1.8 degrees (within 10 percent)", abs(math.degrees(sd_h) / 1.8 - 1) <= 0.10,
          f"measured {math.degrees(sd_h):.4f} deg, ratio {math.degrees(sd_h) / 1.8:.3f}")


def test_4_tick_rate_independence():
    print("\n4. tick-rate independence: 150 Hz against 30 Hz, 1000 seeded trials each", flush=True)
    specs = custom_specs(1.0, 1.0, 1.0)
    seeds = range(1, 1001)
    sd = {}
    for rate in (150.0, 30.0):
        distance, _ = final_errors(specs, rate, seeds, [("straight", 3.0)])
        _, heading = final_errors(specs, rate, seeds, [("turn", math.pi / 2, 1.0)])
        sd[rate] = (float(np.std(distance, ddof=1)), float(np.std(heading, ddof=1)))
    ratio_d = sd[30.0][0] / sd[150.0][0]
    ratio_h = sd[30.0][1] / sd[150.0][1]
    check("straight: the 30 Hz distance spread is within 10 percent of the 150 Hz spread", abs(ratio_d - 1) <= 0.10,
          f"150 Hz {sd[150.0][0]:.5f} m, 30 Hz {sd[30.0][0]:.5f} m, ratio {ratio_d:.3f}")
    check("turn: the 30 Hz heading spread is within 10 percent of the 150 Hz spread", abs(ratio_h - 1) <= 0.10,
          f"150 Hz {math.degrees(sd[150.0][1]):.4f} deg, 30 Hz {math.degrees(sd[30.0][1]):.4f} deg, ratio {ratio_h:.3f}")


def test_5_replay():
    print("\n5. replay", flush=True)
    segments = [("straight", 2.0), ("turn", math.pi / 2, 1.0), ("straight", 1.0)]
    rows = sample_path(segments, RATE_HZ)

    def output_bytes(seed):
        out = run_sensor(OdometrySensor(seed=seed, specs=level_specs("realistic")), rows)
        return np.array([tuple(r) for r in out], dtype=float).tobytes()

    a, b = output_bytes(12345), output_bytes(12345)
    check("the same seed gives byte-identical output", a == b, f"{len(a)} bytes")
    check("a different seed gives different output", a != output_bytes(12346))


def main():
    print("Odometry tests (navigation stage 3)", flush=True)
    print(f"  configured level: {robot_specs.ODOMETRY_SPECS['odometry_error_level']}; sigma_distance and sigma_turn are derived in src/odometry.py", flush=True)
    test_1_level_none()
    test_2_bias_only()
    test_3_random_only()
    test_4_tick_rate_independence()
    test_5_replay()
    print(f"\n{sum(results)}/{len(results)} checks passed", flush=True)
    return all(results)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
