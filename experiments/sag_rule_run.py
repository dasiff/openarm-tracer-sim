"""Run one existing script or test under a chosen sag rule (SF-139, 2026-11-26), unchanged.

Sets SAG_LAYER_CFG["rule"] in this process (no source change, no patch), then runs the script as __main__. The script's exit code is the
process's exit code, so a test passes here exactly when it passes when run on its own.

    python experiments/sag_rule_run.py --rule measure|nudge -- experiments/<test>.py [args]

Used by the sag-rule test queue (data/logs/h2h_20261126/tests/). One MuJoCo process at a time: run one of these per job.
"""

import argparse
import runpy
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "experiments"))


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--rule", required=True, choices=["measure", "nudge"])
    a, rest = ap.parse_known_args(argv)
    if rest and rest[0] == "--":
        rest = rest[1:]
    if not rest:
        ap.error("give the script after --")
    from src.task_config import SAG_LAYER_CFG
    SAG_LAYER_CFG["rule"] = a.rule
    script = Path(rest[0]).resolve()
    sys.argv = [str(script)] + rest[1:]
    sys.path.insert(0, str(script.parent))
    print(f"[sag_rule_run] rule = {a.rule} for {script.name}", flush=True)
    runpy.run_path(str(script), run_name="__main__")


if __name__ == "__main__":
    main(sys.argv[1:])
