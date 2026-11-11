# ONE end-to-end run at the staging layout with the 200 g beaker, pinned to the selection seed that passed (2986646089), so the pipeline draws the same stance.
# Nothing in src/ is changed: select_stance is wrapped in this process only.
import argparse, functools, sys
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "experiments"))
import src.stance_sampling as ss
from src.task_config import TASK_CFG
import demo_video
PINNED_SEED = 2986646089
_orig = ss.select_stance
ss.select_stance = functools.partial(_orig, seed=PINNED_SEED)
demo_video.MOVED = TASK_CFG
out = sys.argv[1]
sys.exit(demo_video.main(argparse.Namespace(instruction="put the beaker on the hotplate", hz=30, name="staging", no_bridge=False, record_only=out)))
