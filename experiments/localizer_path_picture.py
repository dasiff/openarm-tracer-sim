"""Picture for test C (navigation stage 4): the realistic staging drive, seen from above over the localization map, with the filter's spread.

    python experiments/localizer_path_picture.py <run folder> <picture .png>

Panel 1 (top view, over the localization map): the true path (black), the odometry path (orange, dashed), the filter's estimate path (blue), and the
filter's 1-sigma position ellipses (its xy covariance, from the updates), one at every 0.5 m travelled along the true path.
Panel 2: the position error of the filter and of the odometry, and the filter's position spread (1 sigma), against time.
The title gives the final errors (at the end of the run).

Reads the run folder's localizer_log.npz, map_state.npz and summary.json (written by experiments/localizer_staging_run.py). No simulator is started.
ORACLE: the true path and errors are for the picture only.
"""

import json
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Ellipse  # noqa: E402
import numpy as np  # noqa: E402

from src.localization_map import FREE, OCCUPIED, OUTSIDE  # noqa: E402
from src.localizer_log import ROW_COLUMNS, UPDATE_COLUMNS, _errors, load_localizer_log  # noqa: E402

ELLIPSE_EVERY_M = 0.5


def main(run_dir, png):
    run = Path(run_dir)
    log = load_localizer_log(run / "localizer_log.npz")
    summary = json.loads((run / "summary.json").read_text())
    meta = json.loads(str(np.load(run / "map_state.npz")["meta"]))
    state = np.load(run / "map_state.npz")["state"]
    rows, ups = log["rows"], log["updates"]
    col = {name: i for i, name in enumerate(ROW_COLUMNS)}
    ucol = {name: i for i, name in enumerate(UPDATE_COLUMNS)}
    t = rows[:, col["sim_time_s"]]
    tx, ty, th = rows[:, col["true_x_m"]], rows[:, col["true_y_m"]], rows[:, col["true_heading_rad"]]
    ex, ey, eh = rows[:, col["estimate_x_m"]], rows[:, col["estimate_y_m"]], rows[:, col["estimate_heading_rad"]]
    ox, oy = rows[:, col["odometry_x_m"]], rows[:, col["odometry_y_m"]]
    end = len(rows) - 1
    fe_pos, fe_head = _errors(ex, ey, eh, tx, ty, th)[2:]
    oe_pos = _errors(ox, oy, rows[:, col["odometry_heading_rad"]], tx, ty, th)[2]
    spread = rows[:, col["position_spread_m"]]

    # the ellipses: at each update where the true path has crossed another 0.5 m
    ut = ups[:, ucol["sim_time_s"]]
    ui = np.searchsorted(t, ut)
    ui = np.clip(ui, 0, len(t) - 1)
    travelled = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(tx), np.diff(ty)))])
    along = travelled[ui]
    marks, next_mark = [], 0.0
    for k in range(len(ups)):
        if along[k] >= next_mark:
            marks.append(k)
            next_mark = (math.floor(along[k] / ELLIPSE_EVERY_M) + 1) * ELLIPSE_EVERY_M

    cell, x0, y0, (ny, nx) = float(meta["cell_m"]), float(meta["x0"]), float(meta["y0"]), meta["shape"]
    extent = [x0, x0 + nx * cell, y0, y0 + ny * cell]
    img = np.full(state.shape, 0.93)
    img[state == FREE] = 1.0
    img[state == OCCUPIED] = 0.35
    img[state == OUTSIDE] = 0.80

    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(14, 7.2), dpi=110, gridspec_kw={"width_ratios": [1.25, 1.0]})
    ax.imshow(img, cmap="gray", vmin=0.0, vmax=1.0, origin="lower", extent=extent, interpolation="nearest")
    ax.plot(tx, ty, color="black", lw=2.0, label="true path (through the oracle)")
    ax.plot(ox, oy, color="darkorange", lw=1.4, ls="--", label="odometry path (reported motion)")
    ax.plot(ex, ey, color="royalblue", lw=1.6, label="filter estimate path")
    for k in marks:
        w, h, angle = _ellipse_axes(ups[k, ucol["cov_xx_m2"]], ups[k, ucol["cov_xy_m2"]], ups[k, ucol["cov_yy_m2"]])
        ax.add_patch(Ellipse((ups[k, ucol["estimate_x_m"]], ups[k, ucol["estimate_y_m"]]), w, h, angle=angle, fill=False,
                             ec="royalblue", lw=1.2, alpha=0.9))
    ax.plot(tx[0], ty[0], "o", color="green", ms=9, label="start")
    ax.plot(tx[end], ty[end], "o", color="black", ms=9, mfc="white", label="true end of the run")
    ax.plot(ex[end], ey[end], "x", color="royalblue", ms=10, mew=2.5, label="filter estimate at the end")
    ax.set_xlim(min(tx.min(), ox.min()) - 0.4, max(tx.max(), ox.max()) + 0.4)
    ax.set_ylim(min(ty.min(), oy.min()) - 0.4, max(ty.max(), oy.max()) + 0.4)
    ax.set_aspect("equal")
    ax.set_xlabel("x, metres (world)")
    ax.set_ylabel("y, metres (world)")
    ax.set_title(f"Top view over the localization map\nEllipses: 1-sigma position spread, every 0.5 m ({len(marks)} shown)", fontsize=9)
    ax.legend(fontsize=7.5, loc="lower left")

    ax2.plot(t, 100 * fe_pos, color="royalblue", lw=1.4, label="filter position error (cm)")
    ax2.plot(t, 100 * spread, color="royalblue", lw=1.0, ls=":", label="filter position spread, 1 sigma (cm)")
    ax2.plot(t, 100 * oe_pos, color="darkorange", lw=1.2, ls="--", label="odometry position error (cm)")
    ax2.set_xlabel("simulation time, s")
    ax2.set_ylabel("cm")
    ax2.grid(True, alpha=0.3)
    handoff = summary.get("handoff_time_s")
    if handoff is not None:
        ax2.axvline(handoff, color="grey", lw=0.8, ls="-.", label="handoff")
    ax2.legend(fontsize=8, loc="upper left")
    fe_h = math.degrees(float(fe_head[end]))
    oe_h = math.degrees(float(_errors(ox, oy, rows[:, col["odometry_heading_rad"]], tx, ty, th)[3][end]))
    ax2.set_title(f"Final errors (end of run): filter {100 * fe_pos[end]:.2f} cm, {fe_h:+.2f} deg;\n"
                  f"odometry {100 * oe_pos[end]:.2f} cm, {oe_h:+.2f} deg. Level {summary['level']}, filter seed {summary['filter_seed']}",
                  fontsize=9, loc="right")
    fig.tight_layout()
    tmp = str(png)[:-4] + ".tmp.png"
    fig.savefig(tmp)
    plt.close(fig)
    Path(tmp).replace(png)
    print(f"wrote {png}", flush=True)


def _ellipse_axes(cxx, cxy, cyy):
    """The full width, full height (1 sigma, metres) and angle (degrees) of a 2 x 2 covariance's ellipse."""
    vals, vecs = np.linalg.eigh(np.array([[cxx, cxy], [cxy, cyy]]))
    vals = np.maximum(vals, 0.0)
    major = vecs[:, 1]
    return 2.0 * math.sqrt(vals[1]), 2.0 * math.sqrt(vals[0]), math.degrees(math.atan2(major[1], major[0]))


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: localizer_path_picture.py <run folder> <picture .png>")
    main(sys.argv[1], sys.argv[2])
