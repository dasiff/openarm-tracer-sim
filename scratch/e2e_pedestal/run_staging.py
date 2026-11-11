# Measurement wrapper (M284 check): the demo_video pipeline run at the STAGING layout (TASK_CFG) with the default 200 g beaker.
# Nothing in src/ is changed; only demo_video's layout name is pointed at TASK_CFG for this process.
import argparse
import sys
from pathlib import Path

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

from src.task_config import TASK_CFG  # noqa: E402
import demo_video  # noqa: E402

demo_video.MOVED = TASK_CFG
out = sys.argv[1]
sys.exit(demo_video.main(argparse.Namespace(instruction="put the beaker on the hotplate", hz=30, name="staging", no_bridge=False, record_only=out)))
