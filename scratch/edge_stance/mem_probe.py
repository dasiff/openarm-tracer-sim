"""Scratch (2026-11-10): memory of one full check and the size of its raw result."""
import pickle, resource, sys
sys.path.insert(0, ".")
from src.full_check import FullCheck
from src.task_config import TASK_CFG
from src.mpvi_plan import BEAKER_ON_HOTPLATE_PLAN
from src.mpvi_postprocess import postprocess
import src.stance_select as ss
def rss(): return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
print("before FullCheck MB %.0f" % rss(), flush=True)
fc = FullCheck(task_cfg=TASK_CFG, say=lambda *a, **k: None)
print("after FullCheck MB %.0f" % rss(), flush=True)
pts = []
stance = (0.9860, 1.0704, -1.7767, 0.1056)
r = fc.check(stance, pts)
print("after one check MB %.0f" % rss(), "raw pickle KB %.0f" % (len(pickle.dumps(r, protocol=4)) / 1024), flush=True)
print("keys", sorted(r.keys()))
print("cache size", len(fc.cache), "checkers", len(fc._checkers), "pose_ik_log", len(fc.pose_ik_log), "start_log", len(fc.start_log))
