"""Read-only check: where the particle filter's score peaks sit relative to the true pose (navigation stage 4, source of the sideways bias).

    python experiments/localizer_bias_source_check.py --out <output folder>

Five checks at three true poses (the A2 drive's final pose, the staging stance, the middle of the room):
  1. Lidar origin: where the lidar module (src/lidar.py, Lidar.scan), the synthetic scan generator (lidar_test's synthetic_scan, which is
     predict_ranges' origin) and the filter (ParticleLocalizer's beam origins, for a particle exactly at the true pose) cast from; the beam-0
     angle and direction each uses. A direction check on the real scan: each hit must lie inside its hit geom's box for the counter-clockwise
     convention (the control: clockwise).
  2. Score peak, synthetic scans: one noise-free synthetic scan per pose; a grid of candidate poses (x and y from -5 cm to +5 cm in 2 mm steps,
     heading from -2 to +2 degrees in 0.1 degree steps) scored with the filter's scoring (the same usable beams, the same formula).
  3. Score peak, real scans: as check 2, with a noise-free scan from the stage 1 lidar (MuJoCo ray casts; the robot placed kinematically).
  4. Endpoint bias: the distance-grid value at the beam endpoints at the true pose, for both scan sources (0 means the endpoints land on mapped
     obstacles; a synthetic scan's endpoints lie in occupied cells by construction, so they read 0).
  5. Estimator: the A2 drive with the synthetic scans (seed 1001, the sweep's first seed): the particle cloud at the end, its clusters in a 2D
     histogram (across and along the true heading) and in the heading, and where the weighted mean sits.

Nothing is stepped: the robot is placed with kinematics (lidar_test.place) and the rays are cast on that state. No config value and no src/
file is changed. Positions are the filter's: along = forward, across = left (the same convention as the position error diagnosis).
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402
from scipy.signal import find_peaks  # noqa: E402

import lidar_test as lt  # noqa: E402
import localizer_test as LT  # noqa: E402
from src.lidar import Lidar, NO_RETURN, RANGE  # noqa: E402
from src.localization_map import FREE, OCCUPIED, base_rest_height, endpoint_distances, fixed_geoms, load_or_build_localization_map, room_bounds  # noqa: E402
from src.localizer import ParticleLocalizer  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

GRID_STEP_M = 0.002                       # m: the candidate grid's step in x and y (2 mm)
GRID_HALF_M = 0.05                        # m: the grid runs from -5 cm to +5 cm
DX = np.arange(-25, 26) * GRID_STEP_M     # 51 values: -5 cm .. +5 cm; index 25 is the true position
DH_DEG = np.arange(-20, 21) * 0.1         # 41 values: -2 deg .. +2 deg in 0.1 deg; index 20 is the true heading
CENTRE_I, CENTRE_H = 25, 20
SEED_SWEEP_FIRST = 1001                   # the sweep's first odometry seed (the filter seed is this + 1)


def read_pose(sim):
    """The base body's true pose (x, y, heading) from the current kinematics."""
    m, d = sim.model, sim.data
    b = m.body("base_link").id
    rot = d.xmat[b].reshape(3, 3)
    return (float(d.xpos[b][0]), float(d.xpos[b][1]), float(math.atan2(rot[1, 0], rot[0, 0])))


def place_true(sim, want):
    """Places the base kinematically at the wanted pose (arms at home, pedestal at the staging value) and returns the pose read back."""
    lt.place(sim, want[0], want[1], want[2], base_rest_height(sim.model), TASK_CFG["pedestal_q"])
    return read_pose(sim)


def room_middle_pose(sim, maps):
    """The free grid cell nearest the room's centre, heading 0. Returns (pose, room centre, distance from the centre to the pose, metres)."""
    inner, _ = room_bounds(sim.model, sim.data)
    cx, cy = 0.5 * (inner[0] + inner[1]), 0.5 * (inner[2] + inner[3])
    meta = maps["meta"]
    xs = meta["x0"] + (np.arange(meta["shape"][1]) + 0.5) * meta["cell_m"]
    ys = meta["y0"] + (np.arange(meta["shape"][0]) + 0.5) * meta["cell_m"]
    xx, yy = np.meshgrid(xs, ys)
    ok = (maps["state"] == FREE) & (maps["distance"] >= float(meta["base_half_width_m"]))
    d2 = (xx - cx) ** 2 + (yy - cy) ** 2
    d2[~ok] = np.inf
    iy, ix = np.unravel_index(np.argmin(d2), d2.shape)
    return (float(xx[iy, ix]), float(yy[iy, ix]), 0.0), (cx, cy), float(math.sqrt(d2[iy, ix]))


def usable_beams(loc, ranges, states):
    """The beams the filter uses for a scan: its beam_index (every 6th of 360) kept where the state is RANGE. Returns (ranges, angles, beam index)."""
    idx = loc.beam_index
    ok = np.asarray(states)[idx] == RANGE
    return np.asarray(ranges, float)[idx][ok], loc.beam_angles[idx][ok], idx[ok]


def filter_origin(loc, pose):
    """The beam origin the filter uses for a particle at this pose (the same arithmetic as ParticleLocalizer._correct)."""
    x, y, h = pose
    c, s = math.cos(h), math.sin(h)
    return np.array([x + c * loc.lidar_mount_x - s * loc.lidar_mount_y, y + s * loc.lidar_mount_x + c * loc.lidar_mount_y])


def filter_scores(loc, particles, ranges, angles, grid=None, absolute=False):
    """The filter's score for each particle: AMCL's sum of cubes of the likelihood-field values, over the given beams.

    Written out from ParticleLocalizer._correct (the same steps, without the weight update). Verified against _correct by verify_scoring().
    grid and absolute are for the counterfactual only (a signed field, read as its absolute value); the default is the filter's own field.
    """
    grid = loc.grid if grid is None else grid
    x, y, h = particles[:, 0], particles[:, 1], particles[:, 2]
    c, s = np.cos(h), np.sin(h)
    origin_x = x + c * loc.lidar_mount_x - s * loc.lidar_mount_y
    origin_y = y + s * loc.lidar_mount_x + c * loc.lidar_mount_y
    beam_heading = h[:, None] + angles[None, :]
    end_x = origin_x[:, None] + ranges[None, :] * np.cos(beam_heading)
    end_y = origin_y[:, None] + ranges[None, :] * np.sin(beam_heading)
    ix = np.floor((end_x - loc.grid_x0) / loc.cell_m).astype(int)
    iy = np.floor((end_y - loc.grid_y0) / loc.cell_m).astype(int)
    on_map = (ix >= 0) & (ix < loc.grid_nx) & (iy >= 0) & (iy < loc.grid_ny)
    distance = np.full(end_x.shape, float(loc.specs["max_distance_m"]))
    field = grid[iy[on_map], ix[on_map]]
    distance[on_map] = np.abs(field) if absolute else field
    sigma = float(loc.specs["hit_sd_m"])
    pz = (float(loc.specs["hit_weight"]) * np.exp(-distance * distance / (2.0 * sigma * sigma))
          + float(loc.specs["baseline_floor_weight"]) / loc.max_range_m)
    return np.sum(pz ** 3, axis=1)


def verify_scoring(loc, pose, ranges, states):
    """Largest difference between the normalised scores here and the filter's own weights (ParticleLocalizer._correct), over 2601 particles."""
    tx, ty, th = pose
    gx, gy = np.meshgrid(DX, DX, indexing="ij")
    parts = np.stack([tx + gx.ravel(), ty + gy.ravel(), np.full(gx.size, th)], axis=1)
    r_u, a_u, _ = usable_beams(loc, ranges, states)
    mine = filter_scores(loc, parts, r_u, a_u)
    n = parts.shape[0]
    loc.particles = parts.copy()
    loc.weights = np.full(n, 1.0 / n)
    loc.scan_ranges = np.asarray(ranges, float)
    loc.scan_states = np.asarray(states)
    loc._correct()
    return float(np.max(np.abs(loc.weights - mine / mine.sum())))


def score_grid(loc, pose, ranges, states):
    """Scores of every candidate pose in the grid: array (heading, x, y) of the filter's raw scores."""
    tx, ty, th = pose
    r_u, a_u, _ = usable_beams(loc, ranges, states)
    gx, gy = np.meshgrid(DX, DX, indexing="ij")
    gx, gy = gx.ravel(), gy.ravel()
    scores = np.empty((len(DH_DEG), len(DX), len(DX)))
    for k, dh in enumerate(DH_DEG):
        parts = np.stack([tx + gx, ty + gy, np.full(gx.size, th + math.radians(dh))], axis=1)
        scores[k] = filter_scores(loc, parts, r_u, a_u).reshape(len(DX), len(DX))
    return scores


def score_profile(scores):
    """The filter's score relative to the true pose's score, one candidate step away along each world axis and in heading: how strongly one scan
    pulls a particle back to the truth (1.0 means no pull)."""
    k, i, j = CENTRE_H, CENTRE_I, CENTRE_I
    true_score = scores[k, i, j]
    out = {}
    for step_cm in (1, 2, 3):
        n = step_cm * 5                                   # 2 mm grid steps
        out[f"x_plus_{step_cm}cm"] = float(scores[k, i + n, j] / true_score)
        out[f"x_minus_{step_cm}cm"] = float(scores[k, i - n, j] / true_score)
        out[f"y_plus_{step_cm}cm"] = float(scores[k, i, j + n] / true_score)
        out[f"y_minus_{step_cm}cm"] = float(scores[k, i, j - n] / true_score)
    for step_deg in (0.5, 1.0):
        n = int(round(step_deg / 0.1))
        out[f"heading_plus_{step_deg}deg"] = float(scores[k + n, i, j] / true_score)
        out[f"heading_minus_{step_deg}deg"] = float(scores[k - n, i, j] / true_score)
    return out


def peak_summary(scores, pose):
    """Where the best grid score sits, relative to the true pose, in the world and in the robot's frame."""
    k, i, j = np.unravel_index(int(np.argmax(scores)), scores.shape)
    dx, dy, dh = float(DX[i]), float(DX[j]), float(DH_DEG[k])
    th = pose[2]
    best = float(scores[k, i, j])
    true_score = float(scores[CENTRE_H, CENTRE_I, CENTRE_I])
    edge = bool(i in (0, len(DX) - 1) or j in (0, len(DX) - 1) or k in (0, len(DH_DEG) - 1))
    return {"best_x_mm": 1000 * dx, "best_y_mm": 1000 * dy, "best_heading_deg": dh,
            "best_along_mm": 1000 * (math.cos(th) * dx + math.sin(th) * dy),
            "best_across_mm": 1000 * (-math.sin(th) * dx + math.cos(th) * dy),
            "best_offset_mm": 1000 * math.hypot(dx, dy),
            "true_pose_score_over_best": true_score / best if best > 0 else float("nan"),
            "candidates_within_1_percent_of_best": int(np.count_nonzero(scores >= 0.99 * best)),
            "best_on_grid_edge": edge,
            "score_ratio_one_to_three_steps_from_truth": score_profile(scores)}


def endpoint_summary(maps, origin_xy, angles_world, ranges):
    """The distance-grid value at each usable beam's endpoint (cm): mean, spread, median, max, share within 1 cm, off-grid count."""
    ok = np.isfinite(ranges)
    if not ok.any():
        return {"n": 0}
    dirs = np.stack([np.cos(angles_world[ok]), np.sin(angles_world[ok])], axis=1)
    d = endpoint_distances(maps, origin_xy, dirs, ranges[ok])
    on = np.isfinite(d)
    return {"n": int(ok.sum()), "mean_cm": 100 * float(np.mean(d[on])), "spread_sd_cm": 100 * float(np.std(d[on])),
            "median_cm": 100 * float(np.median(d[on])), "max_cm": 100 * float(np.max(d[on])),
            "within_1_cm_share": float(np.mean(d[on] <= 0.01)), "off_grid": int(np.count_nonzero(~on))}


def beam_direction_check(sim, scan, lidar, sign):
    """Share of the scan's RANGE hits that lie inside their hit geom's box when beam k points at yaw + sign * beam_angle[k].

    sign +1 is the counter-clockwise convention the lidar module uses; -1 is the clockwise control.
    """
    m, d = sim.model, sim.data
    hit = np.flatnonzero((scan.states == RANGE) & (scan.hit_geom >= 0))
    if hit.size == 0:
        return {"share_inside": None, "hits": 0}
    th = scan.yaw + sign * lidar.beam_angles[hit]
    unit = np.stack([np.cos(th), np.sin(th), np.zeros_like(th)], axis=1)
    points = scan.origin[None, :] + scan.hit_dist[hit][:, None] * unit
    inside = 0
    for n, k in enumerate(hit):
        g = int(scan.hit_geom[k])
        local = d.geom_xmat[g].reshape(3, 3).T @ (points[n] - d.geom_xpos[g])
        if np.all(np.abs(local - m.geom_aabb[g, :3]) <= m.geom_aabb[g, 3:] + 0.002):
            inside += 1
    return {"share_inside": inside / hit.size, "hits": int(hit.size)}


class RecordingLocalizer(ParticleLocalizer):
    """The filter, keeping the cloud at two points of each update: the prior (after the motion prediction, before the scan correction) and the
    posterior (after the correction, before any resampling; this is what the update's estimate is made from)."""

    def _predict(self, rot1, trans, rot2):
        super()._predict(rot1, trans, rot2)
        self.prior_state = (self.particles.copy(), self.weights.copy())

    def estimate(self):
        self.pre_resample_state = (self.particles.copy(), self.weights.copy())
        return super().estimate()


def update_row(tick, truth, loc, rec):
    """One update's bias, in the robot's frame at the true pose of that tick: the prior and posterior means, and the posterior's best particle."""
    tx, ty, th = truth
    c, s_ = math.cos(th), math.sin(th)

    def along_across(x, y):
        dx, dy = x - tx, y - ty
        return c * dx + s_ * dy, -s_ * dx + c * dy   # (along, across); left is +across

    pp, pw = loc.prior_state
    pw = pw / pw.sum()
    qp, qw = loc.pre_resample_state
    qw = qw / qw.sum()
    p_along, p_across = along_across(pp[:, 0], pp[:, 1])
    q_along, q_across = along_across(qp[:, 0], qp[:, 1])
    near = np.hypot(q_along, q_across) <= 0.01
    best = int(np.argmax(qw))
    return {"tick": int(tick),
            "prior_mean_across_mm": 1000 * float(np.sum(pw * p_across)),
            "posterior_mean_across_mm": 1000 * float(np.sum(qw * q_across)),
            "posterior_mean_along_mm": 1000 * float(np.sum(qw * q_along)),
            "posterior_best_particle_across_mm": 1000 * float(q_across[best]),
            "posterior_weight_share_right_of_truth": float(np.sum(qw[q_across < 0])),
            "posterior_error_cm": 100 * math.hypot(rec.estimate_x_m - tx, rec.estimate_y_m - ty),
            "effective_particles": float(rec.effective_particles), "resampled": bool(rec.resampled),
            "particles_within_1cm_of_truth": int(near.sum()), "weight_share_within_1cm_of_truth": float(np.sum(qw[near])),
            "truth_xy_m": [float(tx), float(ty)], "prior_mean_xy_m": [float(np.sum(pw * pp[:, 0])), float(np.sum(pw * pp[:, 1]))],
            "posterior_mean_xy_m": [float(np.sum(qw * qp[:, 0])), float(np.sum(qw * qp[:, 1]))]}


def one_dimensional_modes(values, weights, lo, hi, step):
    """Weighted histogram of values; returns (bin centres, weights, mode centres with their mass share within 1.5 cm)."""
    edges = np.arange(lo, hi + 1e-9, step)
    hist, _ = np.histogram(values, bins=edges, weights=weights)
    centres = 0.5 * (edges[:-1] + edges[1:])
    smooth = np.convolve(hist, np.ones(3) / 3.0, mode="same")
    peaks, _ = find_peaks(smooth, prominence=0.1 * smooth.max())
    modes = [{"centre_mm": 1000 * float(centres[k]), "mass_share_within_1p5_cm": float(np.sum(weights[np.abs(values - centres[k]) <= 0.015]) / np.sum(weights))}
             for k in peaks]
    return centres, hist, modes


def signed_distance_grid(maps):
    """Counterfactual field: the distance outside the obstacles, and minus the depth inside them, so a beam that runs past a surface is
    penalised as much as one that stops short of it. Used only to test where the asymmetry comes from; the filter's field is unchanged."""
    occupied = maps["state"] == OCCUPIED
    cell = float(maps["meta"]["cell_m"])
    depth_inside = ndimage.distance_transform_edt(occupied) * cell
    return np.where(occupied, -depth_inside, maps["distance"].astype(float))


def along_across_asymmetry(loc, pose, ranges, states, grid=None, absolute=False):
    """The filter's score one to three centimetres ahead of and behind the true pose, and to its left and right, along the robot's own axes.

    asymmetry = (score at +d - score at -d) / (score at +d + score at -d): positive means the scan pulls the cloud forward (or left),
    negative means backward (or right). Synthetic scans, the filter's usable beams.
    """
    x, y, th = pose
    r_u, a_u, _ = usable_beams(loc, ranges, states)
    out = {}
    for axis, (ux, uy) in (("along", (math.cos(th), math.sin(th))), ("across", (-math.sin(th), math.cos(th)))):
        for d_cm in (1, 2, 3):
            d = d_cm / 100.0
            parts = np.array([[x + d * ux, y + d * uy, th], [x - d * ux, y - d * uy, th]])
            sp, sm = filter_scores(loc, parts, r_u, a_u, grid=grid, absolute=absolute)
            out[f"{axis}_{d_cm}cm_asymmetry"] = float((sp - sm) / (sp + sm))
    return out


def recorded_drive(maps, lidar, path, start):
    """The A2 drive with synthetic scans from the given filter start: returns (filter, last update as (tick, record), per-update history)."""
    sensor = OdometrySensor(None, seed=SEED_SWEEP_FIRST)
    sensor.reset(*path[0])
    loc = RecordingLocalizer(lidar, maps, start, seed=SEED_SWEEP_FIRST + 1)
    last = None
    history = []
    for i, pose in enumerate(path):
        t = i * LT.TICK_S
        loc.add_odometry(sensor.step_true(t, pose[0], pose[1], pose[2]))
        if i % LT.SCAN_EVERY_TICKS == 0:
            loc.add_scan(LT.synthetic_scan(maps, lidar, pose, t))
        rec = loc.maybe_update()
        if rec is not None:
            last = (i, rec)
            history.append(update_row(i, pose, loc, rec))
    return loc, last, history


def estimator_check(maps, lidar, path):
    """The A2 drive with synthetic scans, seed 1001 (the sweep's first seed), the cloud at the LAST UPDATE (the sweep's measuring point)."""
    start = (path[0][0] + 0.05, path[0][1], wrap_angle(path[0][2] + math.radians(2.0)))  # the sweep's start: 5 cm and 2 degrees off
    loc, last, history = recorded_drive(maps, lidar, path, start)
    index, rec = last
    perfect_loc, perfect_last, perfect_history = recorded_drive(maps, lidar, path, path[0])   # the filter starts on the true pose
    asymmetry = {}
    signed_grid = signed_distance_grid(maps)
    for label, k in (("first leg, middle (tick 125)", 125), ("turn start (tick 250)", 250), ("turn middle (tick 340)", 340),
                     ("second leg, middle (tick 555)", 555), ("final pose (tick 680)", len(path) - 1)):
        scan = LT.synthetic_scan(maps, lidar, path[k], 0.0)
        asymmetry[label] = {"tick": k, **along_across_asymmetry(loc, path[k], scan.ranges, scan.states),
                            **{f"symmetric_field_{key}": v for key, v in along_across_asymmetry(loc, path[k], scan.ranges, scan.states,
                                                                                            grid=signed_grid, absolute=True).items()}}
    tx, ty, th = path[index]
    c, s_ = math.cos(th), math.sin(th)

    def frame(x, y):
        dx, dy = x - tx, y - ty
        return c * dx + s_ * dy, -s_ * dx + c * dy   # along, across (left is +)

    p, w = loc.pre_resample_state
    w = w / w.sum()
    along_p, across_p = frame(p[:, 0], p[:, 1])
    head_dev_deg = np.degrees(np.mod(p[:, 2] - th + math.pi, 2 * math.pi) - math.pi)
    rec_along, rec_across = frame(rec.estimate_x_m, rec.estimate_y_m)
    best = int(np.argmax(w))
    med_across = float(np.median(across_p))
    med_along = float(np.median(along_p))
    centres_a, hist_a, modes_across = one_dimensional_modes(across_p, w, -0.10, 0.10, 0.005)
    _, _, modes_along = one_dimensional_modes(along_p, w, -0.10, 0.10, 0.005)
    end_x, end_y = path[-1][0], path[-1][1]
    return {"seed": SEED_SWEEP_FIRST, "filter_seed": SEED_SWEEP_FIRST + 1, "updates": int(loc.updates), "resamples": int(loc.resamples),
            "measuring_point_tick_index": index, "last_update_to_path_end_mm": 1000 * math.hypot(end_x - tx, end_y - ty),
            "update_resampled": bool(rec.resampled), "effective_particles_at_update": float(rec.effective_particles),
            "estimate_error_cm": 100 * math.hypot(rec.estimate_x_m - tx, rec.estimate_y_m - ty),
            "estimate_along_mm": 1000 * rec_along, "estimate_across_mm": 1000 * rec_across,
            "estimate_heading_error_deg": math.degrees(wrap_angle(rec.estimate_heading_rad - th)),
            "weighted_mean_across_mm": 1000 * float(np.sum(w * across_p)), "weighted_mean_along_mm": 1000 * float(np.sum(w * along_p)),
            "median_across_mm": 1000 * med_across, "median_along_mm": 1000 * med_along,
            "max_weight_particle_across_mm": 1000 * float(across_p[best]), "max_weight_particle_along_mm": 1000 * float(along_p[best]),
            "max_weight_particle_heading_dev_deg": float(head_dev_deg[best]),
            "weight_share_right_of_truth": float(np.sum(w[across_p < 0])), "weight_share_left_of_truth": float(np.sum(w[across_p > 0])),
            "weight_share_across_beyond_3_cm": float(np.sum(w[np.abs(across_p) > 0.03])),
            "weight_share_along_beyond_3_cm": float(np.sum(w[np.abs(along_p) > 0.03])),
            "weight_share_beyond_6_cm_any": float(np.sum(w[(np.abs(across_p) > 0.06) | (np.abs(along_p) > 0.06)])),
            "across_modes": modes_across, "along_modes": modes_along,
            "particle_count": int(p.shape[0]), "updates_history": history,
            "perfect_start_measuring_error_cm": perfect_history[-1]["posterior_error_cm"],
            "perfect_start_first_update_across_mm": perfect_history[0]["posterior_mean_across_mm"],
            "perfect_start_last_update_across_mm": perfect_history[-1]["posterior_mean_across_mm"],
            "perfect_start_updates_history": perfect_history, "score_asymmetry_along_path": asymmetry}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="the output folder (created): the JSON of the results")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    lidar = Lidar(sim.model, seed=0, noise=False)
    path = LT.choose_path(maps, seed=LT.A_FILTER_SEED)
    middle, room_centre, centre_gap = room_middle_pose(sim, maps)
    poses_wanted = {
        "A2 final pose": path[-1],
        "staging stance": (TASK_CFG["staging_xy"][0], TASK_CFG["staging_xy"][1], TASK_CFG["staging_yaw"]),
        "room middle": middle,
    }
    fixed = set(int(g) for g in fixed_geoms(sim.model))
    results = {"map_source": source, "lidar_mount_m": [float(v) for v in lidar.mount], "room_centre_m": list(room_centre),
               "room_middle_distance_from_centre_m": centre_gap, "check1": {},
               "check4_endpoints": {}, "check1_direction": {}, "scoring_verification_max_diff": {}, "peaks": {}, "estimator": None}
    print(f"map source {source}; lidar mount {np.round(lidar.mount, 5).tolist()} m; room centre ({room_centre[0]:.3f}, {room_centre[1]:.3f})",
          flush=True)
    for name, want in poses_wanted.items():
        pose = place_true(sim, want)
        placed_error_mm = 1000 * math.hypot(pose[0] - want[0], pose[1] - want[1])
        print(f"\n== {name}: true pose ({pose[0]:.4f}, {pose[1]:.4f}) heading {math.degrees(pose[2]):.2f} deg (placement error {placed_error_mm:.3f} mm)",
              flush=True)
        real = lidar.scan(sim.data)                                   # check 1a and 3: the stage 1 lidar, noise off
        synthetic = LT.synthetic_scan(maps, lidar, pose, 0.0)         # check 1b and 2: the synthetic generator
        loc = ParticleLocalizer(lidar, maps, pose, seed=1)            # check 1c: the filter's origin for a particle at the true pose
        origins = {"lidar_module": real.origin[:2].copy(), "synthetic_generator": np.asarray(LT.lidar_origin(pose, lidar.mount)),
                   "filter_particle_at_truth": filter_origin(loc, pose)}
        beam0_world = {"lidar_module": math.degrees(wrap_angle(real.yaw + lidar.beam_angles[0])),
                       "synthetic_generator": math.degrees(wrap_angle(pose[2] + lidar.beam_angles[0])),
                       "filter_particle_at_truth": math.degrees(wrap_angle(pose[2] + loc.beam_angles[loc.beam_index[0]]))}
        results["check1"][name] = {
            "true_pose": list(pose), "placement_error_mm": placed_error_mm,
            "origins_xy_m": {k: [float(v[0]), float(v[1])] for k, v in origins.items()},
            "difference_to_lidar_module_mm": {k: 1000 * float(np.hypot(*(v - origins["lidar_module"]))) for k, v in origins.items()},
            "beam0_world_angle_deg": beam0_world,
            "beam_angle_sign": "counter-clockwise (+1: beam k at heading + k degrees, seen from above)"}
        results["check1_direction"][name] = {
            "counter_clockwise": beam_direction_check(sim, real, lidar, +1),
            "clockwise_control": beam_direction_check(sim, real, lidar, -1)}
        map_only_states = np.where(np.isin(real.hit_geom, list(fixed)), real.states, NO_RETURN).astype(np.uint8)
        sources = (("synthetic", synthetic.ranges, synthetic.states), ("real_lidar", real.ranges, real.states),
                   ("real_lidar_map_beams_only", real.ranges, map_only_states))
        for source_name, scan_ranges, scan_states in sources:
            results.setdefault("scoring_verification_max_diff", {})[f"{name} | {source_name}"] = verify_scoring(loc, pose, scan_ranges, scan_states)
            r_u, a_u, idx_u = usable_beams(loc, scan_ranges, scan_states)
            scores = score_grid(loc, pose, scan_ranges, scan_states)
            peak = peak_summary(scores, pose)
            peak["usable_beams"] = int(r_u.size)
            results.setdefault("peaks", {})[f"{name} | {source_name}"] = peak
            origin_xy = origins["filter_particle_at_truth"]
            ends = {"all_usable_beams": endpoint_summary(maps, origin_xy, pose[2] + a_u, r_u)}
            if source_name == "real_lidar":
                on_map = np.isin(real.hit_geom[idx_u], list(fixed))
                ends["beams_hitting_map_geoms"] = endpoint_summary(maps, origin_xy, (pose[2] + a_u)[on_map], r_u[on_map])
                ends["beams_hitting_other_geoms"] = int(np.count_nonzero(~on_map))
            results["check4_endpoints"][f"{name} | {source_name}"] = ends
            print(f"  {source_name:<26} best x {peak['best_x_mm']:+.1f} mm  y {peak['best_y_mm']:+.1f} mm  heading {peak['best_heading_deg']:+.1f} deg  "
                  f"along {peak['best_along_mm']:+.1f}  across {peak['best_across_mm']:+.1f} mm  (usable beams {r_u.size}, "
                  f"true-pose score {peak['true_pose_score_over_best']:.4f} of best)", flush=True)
            print(f"  {source_name:<26} endpoints at truth: mean {ends['all_usable_beams'].get('mean_cm', float('nan')):.3f} cm, "
                  f"sd {ends['all_usable_beams'].get('spread_sd_cm', float('nan')):.3f} cm", flush=True)
    print("\n== check 5: the A2 drive, synthetic scans, seed 1001, cloud at the last update", flush=True)
    results["estimator"] = estimator_check(maps, lidar, path)
    e = results["estimator"]
    print(f"  estimate error {e['estimate_error_cm']:.3f} cm (along {e['estimate_along_mm']:+.1f}, across {e['estimate_across_mm']:+.1f} mm); "
          f"weighted mean across {e['weighted_mean_across_mm']:+.1f} mm, median across {e['median_across_mm']:+.1f} mm, "
          f"max-weight particle across {e['max_weight_particle_across_mm']:+.1f} mm; across modes {[round(m['centre_mm'], 1) for m in e['across_modes']]}",
          flush=True)
    results["time_s"] = round(time.time() - t0, 1)
    (out / "bias_source_check.json").write_text(json.dumps(results, indent=1, default=float))
    print(f"\nwrote {out / 'bias_source_check.json'} ({results['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
