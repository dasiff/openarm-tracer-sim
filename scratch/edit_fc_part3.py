P = "src/full_check.py"
s = open(P).read()
def rep(old, new):
    global s
    assert s.count(old) == 1, old[:70]
    s = s.replace(old, new)
rep('''        return {"rng": copy.deepcopy(self.rng.bit_generator.state), "data": d, "q_scene": self.chk.q_scene.copy(), "start_log": len(self.start_log), "pose_ik_log": len(self.pose_ik_log)}''',
'''        return {"rng": copy.deepcopy(self.rng.bit_generator.state), "data": d, "q_scene": self.chk.q_scene.copy(), "start_log": list(self.start_log), "pose_ik_log": list(self.pose_ik_log)}''')
rep('''        """Puts back a `_snapshot` (the generator, the simulation's data, the object poses, the logs of the stops and IK batches)."""
        self.rng.bit_generator.state = copy.deepcopy(snap["rng"])
        mujoco.mj_copyData(self.scene_data, self.model, snap["data"])
        self.chk.q_scene = snap["q_scene"].copy()
        del self.start_log[snap["start_log"]:]
        del self.pose_ik_log[snap["pose_ik_log"]:]''',
'''        """Puts back a `_snapshot` (the generator, the simulation's data, the object poses, the logs of the stops and IK batches). The log lists are restored in place, entries and all."""
        self.rng.bit_generator.state = copy.deepcopy(snap["rng"])
        mujoco.mj_copyData(self.scene_data, self.model, snap["data"])
        self.chk.q_scene = snap["q_scene"].copy()
        self.start_log[:] = snap["start_log"]
        self.pose_ik_log[:] = snap["pose_ik_log"]''')
open(P, "w").write(s)
print("part3 ok")
