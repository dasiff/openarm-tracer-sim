"""Pre-drive ghost check (item 2b, step 3; read-only: no src/ or config value is changed).

Runs experiments/pipeline_pick_place_run.py (its main, unchanged) with --perception for one seed, cut short at a sim time (--until-s):
a passive source raises an exception at that time, and run_loop ends the loop there (it prints the traceback and returns; the cut is the
only thing this wrapper adds). The run folder keeps perception_log.csv (the chart's columns, including the camera pose the robot believes
and the true one, from the Dec 14 logging change) and episode_log.csv up to the cut.

The pre-drive ghost (docs/reports/20261213_1209_perception_certainty_drivein.md, section 3.3): the first detection at 1.4 s makes a tentative beaker
about 1.1 m from the base, sigma 21 mm, 3.7 m from the true beaker. The cut time default covers the ghost and the drive's start.

Run (through the capped runner, alone at CAP_GB=6 per the Dec 14 brief, in tmux):
    CAP_GB=6 bash experiments/run_capped.sh data/logs/ghost_<tag>_seed<S>_<stamp>.log python experiments/locator_ghost_run.py --seed S --out data/ghost/<tag>_seed<S> --until-s 60
"""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import argparse  # noqa: E402

import pipeline_pick_place_run as ppr  # noqa: E402


class _Cut(Exception):
    """Raised by the passive cut source at the cut time; run_loop ends the loop on it."""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--until-s", type=float, default=60.0, help="sim time (s) at which the run is cut short")
    args = ap.parse_args()
    until = float(args.until_s)
    original_run_episode = ppr.run_episode

    def cut_run_episode(task, model, data, **kw):
        extra = kw.get("extra_sources")

        def with_cut(m, d):
            sources = extra(m, d) if extra else {}

            def step(obs):
                if float(obs["time"]) >= until:
                    print(f"GHOST CUT at sim time {float(obs['time']):.2f} s (cut {until} s)", flush=True)
                    raise _Cut()
            sources["ghost cut"] = {"name": "ghost cut", "step": step}
            return sources

        kw["extra_sources"] = with_cut
        return original_run_episode(task, model, data, **kw)

    ppr.run_episode = cut_run_episode
    sys.argv = ["pipeline_pick_place_run.py", "--seed", str(args.seed), "--out", args.out, "--perception"]
    return ppr.main()


if __name__ == "__main__":
    main()          # a cut run has no SUCCESS outcome by design; the exit code is 0 unless the script itself raises
    sys.exit(0)
