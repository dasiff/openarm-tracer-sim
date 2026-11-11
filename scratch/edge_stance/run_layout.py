"""Scratch (2026-11-10, M300): ONE end-to-end run of the beaker-on-hotplate task at one layout, with the stance chosen by the edge sampler inside the same run.

    python scratch/edge_stance/run_layout.py staging|moved <record folder>

staging: the staging layout (TASK_CFG, as the earlier pinned run). moved: the moved layout (demo_video.MOVED: beaker and hotplate 0.15 m along the bench).
Nothing in src/ is changed; the seed is the clock's (no pin).
"""
import argparse
import sys
from pathlib import Path

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
from src.task_config import TASK_CFG  # noqa: E402
import demo_video  # noqa: E402

layout, out = sys.argv[1], sys.argv[2]
if layout == "staging":
    demo_video.MOVED = TASK_CFG
elif layout != "moved":
    raise SystemExit("layout is staging or moved")
sys.exit(demo_video.main(argparse.Namespace(instruction="put the beaker on the hotplate", hz=30, name=layout, no_bridge=False, record_only=out)))
