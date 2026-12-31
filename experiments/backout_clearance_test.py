"""Backout clearance checks (src/backout_clearance.py): geometry, no simulator.

Expected numbers are computed here from the formulas, not by calling the module.
Run: python experiments/backout_clearance_test.py (exit 0 = all pass).
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.backout_clearance import (  # noqa: E402
    distance_to_footprint, footprints_of, lagged_route_clearance, margin_of, plan_backout, route_clearance,
    segment_distance_to_footprint,
)
from src.safety_filter.world import WorldObject  # noqa: E402

GRIP_OFFSET_M = 0.0525
SWEPT_RADIUS_M = 0.045
BASE_MARGIN_M = 0.01
SURFACE_MARGIN_M = 0.0
SD_FACTOR = 3.0
N_SAMPLES = 20
IDENTITY = (1, 0, 0, 0, 1, 0, 0, 0, 1)
TOL = 1e-9

PLATE = WorldObject(id="plate", shape="box", size=(0.09, 0.09, 0.034), centre=(0.8, 0.66, 0.994), rot=IDENTITY)
PLATE_TOP = 0.994 + 0.034
PLATE_SD_WIDE = WorldObject(id="plate", shape="box", size=(0.09, 0.09, 0.034), centre=(0.8, 0.66, 0.994),
                            rot=IDENTITY, position_sd_m=0.02)
PLATE_SURFACE = WorldObject(id="plate", shape="box", size=(0.09, 0.09, 0.034), centre=(0.8, 0.66, 0.994),
                            rot=IDENTITY, position_sd_m=0.02, allowed_contact=True)
CAN = WorldObject(id="can", shape="cylinder", size=(0.03, 0.1), centre=(0.5, 0.5, 1.06), rot=IDENTITY)
ROT45 = (np.sqrt(0.5), -np.sqrt(0.5), 0, np.sqrt(0.5), np.sqrt(0.5), 0, 0, 0, 1)
TILTED = WorldObject(id="tilted", shape="box", size=(0.1, 0.1, 0.05), centre=(0.3, -0.2, 0.5), rot=ROT45)
FAR = WorldObject(id="far", shape="box", size=(0.1, 0.1, 0.1), centre=(2.8, 0.66, 0.5), rot=IDENTITY)
STAND = WorldObject(id="stand", shape="box", size=(0.05, 0.05, 0.05), centre=(0.3, 0.0, 1.0), rot=IDENTITY)
TALL = WorldObject(id="tall", shape="box", size=(0.05, 0.05, 0.1), centre=(0.55, 0.305, 1.10), rot=IDENTITY)

START = (0.8, 0.66, 1.081)
BACK_XY = (0.8, 0.61)
HOME = (0.3, 0.0, 1.1)

results = []


def check(name, condition, detail=""):
    """Prints PASS or FAIL for one check and records it."""
    ok = bool(condition)
    print(("PASS " if ok else "FAIL ") + name + (f"  [{detail}]" if detail else ""))
    results.append((name, ok))


def plan(objects, start=START, back_xy=BACK_XY, home=HOME):
    """Runs plan_backout with this file's fixed values."""
    return plan_backout(start, back_xy, home, GRIP_OFFSET_M, SWEPT_RADIUS_M, footprints_of(objects),
                        BASE_MARGIN_M, SURFACE_MARGIN_M, SD_FACTOR, N_SAMPLES)


def expected_tall_requirement():
    """Returns the highest lift the home segment needs over TALL, by formula."""
    need_z = 1.2 + BASE_MARGIN_M + GRIP_OFFSET_M
    reach_m = SWEPT_RADIUS_M + BASE_MARGIN_M
    best = -np.inf
    for k in range(N_SAMPLES):
        s = k / N_SAMPLES
        x, y = BACK_XY[0] + s * (HOME[0] - BACK_XY[0]), BACK_XY[1] + s * (HOME[1] - BACK_XY[1])
        dx = max(0.0, abs(x - 0.55) - 0.05)
        dy = max(0.0, abs(y - 0.305) - 0.05)
        if np.hypot(dx, dy) <= reach_m:
            best = max(best, (need_z - s * HOME[2]) / (1 - s))
    return best


# 1. footprint of a box
plate_fp = footprints_of([PLATE])[0]
xs, ys = plate_fp["polygon"][:, 0], plate_fp["polygon"][:, 1]
check("1 box footprint: top_z is 1.028", abs(plate_fp["top_z"] - PLATE_TOP) < TOL, f"{plate_fp['top_z']:.6f}")
check("1 box footprint: polygon x 0.71..0.89, y 0.57..0.75",
      abs(xs.min() - 0.71) < TOL and abs(xs.max() - 0.89) < TOL and abs(ys.min() - 0.57) < TOL
      and abs(ys.max() - 0.75) < TOL, f"x {xs.min():.4f}..{xs.max():.4f} y {ys.min():.4f}..{ys.max():.4f}")

# 2. footprint of a cylinder
can_fp = footprints_of([CAN])[0]
check("2 cylinder footprint: top_z is 1.16", abs(can_fp["top_z"] - 1.16) < TOL, f"{can_fp['top_z']:.6f}")
check("2 cylinder footprint: circle (0.5, 0.5, 0.03)",
      can_fp["circle"] is not None and np.allclose(can_fp["circle"], (0.5, 0.5, 0.03)), f"{can_fp['circle']}")

# 3. rotated box: polygon x extent is +-0.1*sqrt(2) about its centre
tilted_fp = footprints_of([TILTED])[0]
half_diagonal = 0.1 * np.sqrt(2)
txs = tilted_fp["polygon"][:, 0]
check("3 rotated box: polygon x extent is +-0.1414 about its centre (0.3)",
      abs(txs.min() - (0.3 - half_diagonal)) < TOL and abs(txs.max() - (0.3 + half_diagonal)) < TOL,
      f"x {txs.min():.5f}..{txs.max():.5f}")

# 4. point distance to footprint
check("4 point inside the plate: distance 0", distance_to_footprint(plate_fp, (0.8, 0.66)) == 0.0)
check("4 point 0.1 m beyond the plate's x edge: distance 0.1",
      abs(distance_to_footprint(plate_fp, (0.99, 0.66)) - 0.1) < TOL)
check("4 cylinder point 0.2 m from its centre: distance 0.17",
      abs(distance_to_footprint(can_fp, (0.7, 0.5)) - (0.2 - 0.03)) < TOL)

# 5. segment distance to footprint
check("5 segment crossing the plate: distance 0",
      segment_distance_to_footprint(plate_fp, (0.6, 0.66), (1.0, 0.66)) == 0.0)
check("5 segment parallel to the plate's bottom edge, 0.05 m away: distance 0.05",
      abs(segment_distance_to_footprint(plate_fp, (0.7, 0.52), (0.9, 0.52)) - 0.05) < TOL)
check("5 segment ending 0.13 m from the cylinder centre (0.10 m from its rim): distance 0.10",
      abs(segment_distance_to_footprint(can_fp, (0.5, 0.7), (0.5, 0.63)) - (0.13 - 0.03)) < TOL)

# 6. plan with the plate's sd 0: lift is top + base margin + grip offset
plan_6 = plan([PLATE])
expected_6 = PLATE_TOP + BASE_MARGIN_M + GRIP_OFFSET_M
check("6 plan (plate, sd 0): ok", plan_6["ok"], plan_6["reason"])
check("6 plan (plate, sd 0): z_up is 1.028 + 0.01 + 0.0525",
      abs(plan_6["z_up"] - expected_6) < TOL, f"z_up {plan_6['z_up']:.6f} expected {expected_6:.6f}")
check("6 plan (plate, sd 0): binding is plate", plan_6["binding"] == "plate", f"binding {plan_6['binding']}")
check("6 plan (plate, sd 0): route has 4 points", plan_6["route"] is not None and len(plan_6["route"]) == 4)
check("6 plan (plate, sd 0): route[1] is straight up from the start",
      np.allclose(plan_6["route"][1][:2], START[:2]) and abs(plan_6["route"][1][2] - plan_6["z_up"]) < TOL)

# 7. plate with sd 0.02: margin 0.07, so the hand must be at top + 0.07 + grip offset (1.1505 m) wherever the beaker's disc reaches the plate. The level part needs 1.1505,
# but the descending home segment is still within reach at 0.2 of its length (home z 1.1), where the hand height 1.1505 requires a lift of (1.1505 - 0.2 * 1.1) / 0.8.
plan_7 = plan([PLATE_SD_WIDE])
needed_7 = PLATE_TOP + (BASE_MARGIN_M + SD_FACTOR * 0.02) + GRIP_OFFSET_M
expected_7 = (needed_7 - 0.2 * HOME[2]) / (1.0 - 0.2)
check("7 plan (plate, sd 0.02): z_up is (1.028 + 0.07 + 0.0525 - 0.2 * home z) / 0.8",
      plan_7["ok"] and abs(plan_7["z_up"] - expected_7) < TOL,
      f"z_up {plan_7['z_up']:.6f} expected {expected_7:.6f}")

# 7a. the same plate as an allowed-contact surface (like the hotplate): margin SURFACE_MARGIN_M (0), no sd term,
# so the level part needs top + 0 + grip offset = 1.0805 m. The start (z 1.081) is above that, and the home-segment
# sample at 0.2 needs (1.0805 - 0.2 * home z) / 0.8, also below the start, so z_up stays at the start height.
plan_7a = plan([PLATE_SURFACE])
needed_7a = PLATE_TOP + SURFACE_MARGIN_M + GRIP_OFFSET_M
expected_7a = max(START[2], needed_7a, (needed_7a - 0.2 * HOME[2]) / (1.0 - 0.2))
check("7a plan (allowed-contact plate, sd 0.02): z_up is max(start z, 1.0805, (1.0805 - 0.2 * home z) / 0.8)",
      plan_7a["ok"] and abs(plan_7a["z_up"] - expected_7a) < TOL,
      f"z_up {plan_7a['z_up']:.6f} expected {expected_7a:.6f}")
# 7b. the same plate without allowed-contact keeps the larger lift of check 7, so the two differ.
check("7b allowed-contact plate lifts less than the same plate with the usual margin",
      abs(plan_7["z_up"] - expected_7) < TOL and plan_7a["z_up"] < plan_7["z_up"] - TOL,
      f"allowed-contact z_up {plan_7a['z_up']:.6f}, usual z_up {plan_7['z_up']:.6f}")
# 7c. footprints_of carries the allowed-contact flag: True for the surface, False for the plain plate and the can.
allowed_flags = [footprints_of([PLATE_SURFACE])[0]["allowed_contact"], footprints_of([PLATE])[0]["allowed_contact"],
                 footprints_of([CAN])[0]["allowed_contact"]]
check("7c footprints_of: allowed_contact is True, False, False for surface plate, plain plate, can",
      allowed_flags == [True, False, False], f"{allowed_flags}")

# 8. start already high: no lift
plan_8 = plan([PLATE], start=(0.8, 0.66, 1.3))
check("8 start at z 1.3: z_up stays 1.3", plan_8["ok"] and abs(plan_8["z_up"] - 1.3) < TOL, f"z_up {plan_8['z_up']}")

# 9. far object does not change the lift
plan_9 = plan([PLATE, FAR])
check("9 far object (2 m away): z_up unchanged from the plate-only lift",
      abs(plan_9["z_up"] - expected_6) < TOL, f"z_up {plan_9['z_up']:.6f}")

# 10. home pose too low over an object
plan_10 = plan([STAND])
check("10 home too low over 'stand': ok False and reason names it",
      (not plan_10["ok"]) and "stand" in plan_10["reason"] and plan_10["route"] is None, plan_10["reason"])

# 11. descending home segment forces a higher lift
start_11 = (0.8, 0.66, 1.3)
plan_11 = plan([TALL], start=start_11)
expected_11 = expected_tall_requirement()
check("11 tall box on the home segment: z_up above 1.3 and equal to the formula value",
      plan_11["ok"] and plan_11["z_up"] > 1.3 and abs(plan_11["z_up"] - expected_11) < TOL,
      f"z_up {plan_11['z_up']:.6f} expected {expected_11:.6f}")
clearance_11, id_11 = route_clearance(plan_11["route"][1:], GRIP_OFFSET_M, SWEPT_RADIUS_M,
                                      footprints_of([TALL]), BASE_MARGIN_M, SURFACE_MARGIN_M, SD_FACTOR, N_SAMPLES)
check("11 tall box: route_clearance on the planned route is >= -1e-9",
      clearance_11 >= -TOL, f"clearance {clearance_11:.6f} id {id_11}")

# 12. route clearance: high route passes; route through the plate violates
high_route = np.array([[0.3, 0.0, 1.3], [0.8, 0.66, 1.3]])
high_clearance, high_id = route_clearance(high_route, GRIP_OFFSET_M, SWEPT_RADIUS_M, [plate_fp],
                                          BASE_MARGIN_M, SURFACE_MARGIN_M, SD_FACTOR, N_SAMPLES)
check("12 route 0.2 m above everything: clearance is inf or >= 0.2",
      high_clearance == np.inf or high_clearance >= 0.2 - TOL, f"clearance {high_clearance:.6f} id {high_id}")
low_route = np.array([[0.3, 0.0, 1.0 + GRIP_OFFSET_M], [0.8, 0.66, 1.0 + GRIP_OFFSET_M]])
low_clearance, low_id = route_clearance(low_route, GRIP_OFFSET_M, SWEPT_RADIUS_M, [plate_fp],
                                        BASE_MARGIN_M, SURFACE_MARGIN_M, SD_FACTOR, N_SAMPLES)
check("12 route through the plate with bottom at 1.0: negative clearance with id plate",
      low_clearance < 0.0 and low_id == "plate", f"clearance {low_clearance:.6f} id {low_id}")

# T1. surface_margin_m None: the allowed-contact plate gets the full margin (0.01 + 3 * 0.02 = 0.07).
# A number still gives the surface margin (0.0) for it.
plate_surface_fp = footprints_of([PLATE_SURFACE])[0]
margin_none = margin_of(plate_surface_fp, BASE_MARGIN_M, SD_FACTOR, None)
check("T1 margin_of with surface_margin_m None: allowed-contact plate gets 0.01 + 3 * 0.02 = 0.07",
      abs(margin_none - (BASE_MARGIN_M + SD_FACTOR * 0.02)) < TOL, f"margin {margin_none:.6f}")
margin_number = margin_of(plate_surface_fp, BASE_MARGIN_M, SD_FACTOR, SURFACE_MARGIN_M)
check("T1 margin_of with surface_margin_m 0.0: allowed-contact plate still gets 0.0",
      abs(margin_number - SURFACE_MARGIN_M) < TOL, f"margin {margin_number:.6f}")

# T2. plan_backout with surface_margin_m None on the allowed-contact plate: same lift as check 7.
plan_t2 = plan_backout(START, BACK_XY, HOME, GRIP_OFFSET_M, SWEPT_RADIUS_M, [plate_surface_fp],
                       BASE_MARGIN_M, None, SD_FACTOR, N_SAMPLES)
check("T2 plan_backout (allowed-contact plate, surface_margin_m None): ok and z_up equals check 7's value",
      plan_t2["ok"] and abs(plan_t2["z_up"] - expected_7) < TOL,
      f"ok {plan_t2['ok']} z_up {plan_t2['z_up']:.6f} expected {expected_7:.6f}")

# T3. home shortfall. STAND's half size 0.05 on centre z 1.0 gives top 1.05; needed hand height is
# top + BASE_MARGIN_M + GRIP_OFFSET_M = 1.1125 and home z is 1.1, so the shortfall is 0.0125.
STAND_TOP = 1.0 + 0.05
plan_t3_stand = plan([STAND])
expected_shortfall_t3 = (STAND_TOP + BASE_MARGIN_M + GRIP_OFFSET_M) - HOME[2]
check("T3 home shortfall over stand: ok False, route None, shortfall 0.0125",
      (not plan_t3_stand["ok"]) and plan_t3_stand["route"] is None
      and abs(plan_t3_stand["home_shortfall_m"] - expected_shortfall_t3) < TOL,
      f"ok {plan_t3_stand['ok']} shortfall {plan_t3_stand['home_shortfall_m']:.6f} expected {expected_shortfall_t3:.6f}")
check("T3 home shortfall over stand: z_up is a float at or above the start height",
      isinstance(plan_t3_stand["z_up"], float) and plan_t3_stand["z_up"] >= START[2],
      f"z_up {plan_t3_stand['z_up']:.6f} start {START[2]}")
plan_t3_plate = plan([PLATE])
check("T3 home shortfall over plate: ok True and home_shortfall_m 0.0",
      plan_t3_plate["ok"] and plan_t3_plate["home_shortfall_m"] == 0.0,
      f"ok {plan_t3_plate['ok']} shortfall {plan_t3_plate['home_shortfall_m']}")

# T4. lagged route over the plate: the arm moves in a flat line at z 1.2 over the plate, so every chord
# has the same clearance as the flat line: 1.2 - grip offset - (plate top + base margin).
flat_pad = lambda q: np.array([q[0], q[1], q[2]])  # noqa: E731
rows_t4 = np.column_stack([np.linspace(0.7, 0.9, 21), np.full(21, 0.66), np.full(21, 1.2)])
flat_expected_t4 = 1.2 - GRIP_OFFSET_M - (PLATE_TOP + BASE_MARGIN_M)
flat_result_t4 = lagged_route_clearance([rows_t4], flat_pad, GRIP_OFFSET_M, SWEPT_RADIUS_M, footprints_of([PLATE]),
                                        BASE_MARGIN_M, None, SD_FACTOR, 10)
check("T4 lagged flat route over the plate: clearance equals the flat clearance",
      abs(flat_result_t4["clearance_m"] - flat_expected_t4) < TOL,
      f"clearance {flat_result_t4['clearance_m']:.6f} expected {flat_expected_t4:.6f}")
check("T4 lagged flat route over the plate: object_id plate and unchecked_chords 0",
      flat_result_t4["object_id"] == "plate" and flat_result_t4["unchecked_chords"] == 0,
      f"id {flat_result_t4['object_id']} unchecked {flat_result_t4['unchecked_chords']}")

# T5. joint-space dip: w is a fourth joint, 0 for rows 0..19 and 1 for row 20. The pad dips by
# 0.04 * w * (1 - w), largest at w = 0.5 (0.01 m), which only chords ending at row 20 reach. With
# n_samples 10, k = 5 is exactly w = 0.5, so the worst clearance is the flat value minus 0.01.
w_t5 = np.zeros(21)
w_t5[20] = 1.0
rows_t5 = np.column_stack([rows_t4, w_t5])
dip_pad = lambda q: np.array([q[0], q[1], q[2] - 0.04 * q[3] * (1.0 - q[3])])  # noqa: E731
dip_result_t5 = lagged_route_clearance([rows_t5], dip_pad, GRIP_OFFSET_M, SWEPT_RADIUS_M, footprints_of([PLATE]),
                                       BASE_MARGIN_M, None, SD_FACTOR, 10)
check("T5 lagged dip route: smallest clearance is the flat value minus 0.01",
      abs(dip_result_t5["clearance_m"] - (flat_expected_t4 - 0.04 * 0.5 * 0.5)) < TOL,
      f"clearance {dip_result_t5['clearance_m']:.6f} expected {flat_expected_t4 - 0.01:.6f}")
check("T5 lagged dip route: worst chord ends at row 20",
      dip_result_t5["to_row"] == 20, f"from {dip_result_t5['from_row']} to {dip_result_t5['to_row']}")
check("T5 lagged dip route: smaller than the flat route of T4",
      dip_result_t5["clearance_m"] < flat_result_t4["clearance_m"] - TOL,
      f"dip {dip_result_t5['clearance_m']:.6f} flat {flat_result_t4['clearance_m']:.6f}")

# T6. a NaN row (row 5) is not evaluated: its 20 chords (to each of the other 20 rows) are counted as unchecked.
rows_t6 = rows_t4.copy()
rows_t6[5, :] = np.nan
nan_result_t6 = lagged_route_clearance([rows_t6], flat_pad, GRIP_OFFSET_M, SWEPT_RADIUS_M, footprints_of([PLATE]),
                                       BASE_MARGIN_M, None, SD_FACTOR, 10)
check("T6 lagged route with a NaN row: no exception and 20 unchecked chords (chords touching row 5)",
      nan_result_t6["unchecked_chords"] == 20, f"unchecked {nan_result_t6['unchecked_chords']}")

passed = sum(1 for _, ok in results if ok)
print(f"{passed}/{len(results)} checks passed")
sys.exit(0 if passed == len(results) else 1)
