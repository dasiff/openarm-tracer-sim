"""Picture for test 6 (navigation stage 3): the true path and the odometry path of the staging run, seen from above, with the start, the handoff and the
end of the run marked and the final error drawn.

    python experiments/odometry_path_picture.py <run folder> <picture .png>

Reads the run folder's odometry_log.npz and test6_summary.json (written by experiments/odometry_staging_run.py). No simulator is started.
"""

import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from src.odometry_log import COLUMNS, load_odometry_log  # noqa: E402


def main(run_dir, png):
    run = Path(run_dir)
    log = load_odometry_log(run / "odometry_log.npz")
    summary = json.loads((run / "test6_summary.json").read_text())
    rows = log["rows"]
    col = {name: i for i, name in enumerate(COLUMNS)}
    tx, ty = rows[:, col["true_x_m"]], rows[:, col["true_y_m"]]
    ox, oy = rows[:, col["odometry_x_m"]], rows[:, col["odometry_y_m"]]
    t = rows[:, col["sim_time_s"]]
    end = summary["at_end"]
    fig, ax = plt.subplots(figsize=(8, 7), dpi=110)
    ax.plot(tx, ty, color="black", lw=2.0, label="true path (simulator, through the oracle)")
    ax.plot(ox, oy, color="darkorange", lw=1.5, ls="--", label="odometry path (what the sensor would report)")
    ax.plot(tx[0], ty[0], "o", color="green", ms=9, label="start")
    handoff = summary.get("at_handoff")
    if handoff is not None:
        i = int(np.argmin(np.abs(t - handoff["time_s"])))
        ax.plot(tx[i], ty[i], "s", color="royalblue", ms=9, label=f"handoff (t = {handoff['time_s']:.1f} s)")
    ax.plot(tx[-1], ty[-1], "o", color="black", ms=9, mfc="white", label="true end of the run")
    ax.plot(ox[-1], oy[-1], "x", color="red", ms=11, mew=2.5, label="odometry at the end of the run")
    ax.plot([tx[-1], ox[-1]], [ty[-1], oy[-1]], color="red", lw=1.0)
    ax.annotate(f"final error {100 * end['position_error_m']:.2f} cm\nheading error {end['heading_error_deg']:+.2f} deg",
                xy=((tx[-1] + ox[-1]) / 2, (ty[-1] + oy[-1]) / 2), xytext=(12, 12), textcoords="offset points", fontsize=9,
                bbox=dict(boxstyle="round", fc="white", ec="red"), arrowprops=dict(arrowstyle="-", color="red"))
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x, metres (world)")
    ax.set_ylabel("y, metres (world)")
    ax.set_title(f"Simulated odometry in the staging run (realistic level, seed {summary['seed']}): top view")
    ax.legend(fontsize=8, loc="best")
    fig.tight_layout()
    tmp = str(png)[:-4] + ".tmp.png"
    fig.savefig(tmp)
    plt.close(fig)
    Path(tmp).replace(png)
    print(f"wrote {png}", flush=True)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: odometry_path_picture.py <run folder> <picture .png>")
    main(sys.argv[1], sys.argv[2])
