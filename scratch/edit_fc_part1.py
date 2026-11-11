import re, sys
P = "src/full_check.py"
s = open(P).read()

def rep(old, new, count=1):
    global s
    n = s.count(old)
    assert n == count, (n, old[:80])
    s = s.replace(old, new)

rep("from src.task_config import BEAKER_CFG, FULLCHECK_CFG, PICK_PLACE_CFG, STAGING_CFG, STANCE_REQUIREMENTS, TASK_CFG\n",
    "from src import stance_failure_log as sfl\nfrom src.task_config import BEAKER_CFG, FULLCHECK_CFG, PICK_PLACE_CFG, STAGING_CFG, STANCE_LOG_CFG, STANCE_REQUIREMENTS, TASK_CFG\n")
rep('HAND_BODIES = ("openarm_left_hand", "openarm_left_right_finger", "openarm_left_left_finger")\n',
    'HAND_BODIES = ("openarm_left_hand", "openarm_left_right_finger", "openarm_left_left_finger")\n'
    '# The check groups, in the order check() runs them, and the group that answers each failed-check name (M281: a failed check also gets every group run on its own)\n'
    'GROUPS = ("clearance", "body", "ik", "place", "view", "occlusion")\n'
    'GROUP_OF = {"home_clearance": "clearance", "placed_beaker": "clearance", "body": "body", "ik": "ik", "place_angle_window": "place", "view": "view", "occlusion": "occlusion"}\n')

rep("    def __init__(self, cfg=FULLCHECK_CFG, maps=None, task_cfg=TASK_CFG, say=print):\n",
    "    def __init__(self, cfg=FULLCHECK_CFG, maps=None, task_cfg=TASK_CFG, say=print, maps_dir=None, failure_log_dir=STANCE_LOG_CFG[\"dir\"]):\n")
rep("            say (callable): Where progress lines go. Defaults to print.\n        \"\"\"\n",
    "            say (callable): Where progress lines go. Defaults to print.\n"
    "            maps_dir (str or None): The folder the maps were read from, saved in each log record so a replay can load the same maps. Defaults to None.\n"
    "            failure_log_dir (str or None): Where the stance check logs go (M281, STANCE_LOG_CFG). None writes nothing (the replay uses this). Defaults to the configured folder, if logging is on.\n        \"\"\"\n")
rep("        self.rng = np.random.default_rng(11)\n",
    "        self.rng = np.random.default_rng(11)\n"
    "        self.maps_dir = maps_dir\n"
    "        self.failure_log_dir = failure_log_dir if STANCE_LOG_CFG[\"on\"] else None      # M281: logs only, see _log_computed\n"
    "        self.run_id = f\"{os.getpid()}-{time.strftime('%Y%m%d%H%M%S')}\"\n"
    "        self.check_n = 0\n"
    "        self._measure = {}                                          # the measured values of the last check's group (read by _log_computed)\n")
rep("        self.load_seconds = time.perf_counter() - t0\n",
    "        self.load_seconds = time.perf_counter() - t0\n"
    "        if self.failure_log_dir is not None:                        # the run header: the generator state at the start of this run (M281)\n"
    "            self.commit, self.dirty = sfl.git_commit()\n"
    "            self.checks_path = os.path.join(self.failure_log_dir, \"checks.jsonl\")\n"
    "            self.failures_path = os.path.join(self.failure_log_dir, \"failures.jsonl\")\n"
    "            sfl.append(self.checks_path, {\"event\": \"run_start\", \"run\": self.run_id, \"time\": time.strftime(\"%Y-%m-%d %H:%M:%S\"), \"commit\": self.commit, \"dirty\": self.dirty,\n"
    "                                          \"generator_state_at_start\": self.rng.bit_generator.state, \"maps_dir\": self.maps_dir, \"config\": self._config_in_force()})\n")
rep("import copy\nimport hashlib\nimport math\nimport time\n", "import copy\nimport hashlib\nimport math\nimport os\nimport time\n")
open(P, "w").write(s)
print("part1 ok")
