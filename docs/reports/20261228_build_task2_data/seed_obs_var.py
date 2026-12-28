"""Throwaway wrapper (outside the repo): applies in-process config overrides from the env var OVERRIDES, then runs seed_obs.py.
OVERRIDES like "perception.box_kinds_footprint=False,resolver.rounds=10,plugin.uncertain_neighbours=False". usage: seed_obs_var.py <obs_out.json> <pipeline args...>"""
import os, sys, runpy
root = os.environ["OBS_ROOT"]
os.chdir(root); sys.path.insert(0, root)
from src import task_config as tc
from src.safety_filter import config as sfc
T = {"perception": tc.PERCEPTION_CFG, "plugin": tc.SAFETY_FILTER_PLUGIN_CFG, "resolver": sfc.RESOLVER, "braking": sfc.BRAKING}
for item in filter(None, os.environ.get("OVERRIDES", "").split(",")):
    k, v = item.split("=")
    tab, key = k.split(".")
    if tab == "module":                       # a module-level constant of src.safety_filter.config (what-if runs only)
        setattr(sfc, key, eval(v)); print("OVERRIDE module", key, "=", getattr(sfc, key), flush=True); continue
    T[tab][key] = eval(v)
    print("OVERRIDE", tab, key, "=", T[tab][key], flush=True)
runpy.run_path(os.path.expanduser("~/scratch/m7/seed_obs.py"), run_name="__main__")
