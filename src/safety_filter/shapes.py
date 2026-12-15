"""Robot shapes: loads data/safety_filter/robot_shapes.json and places every shape from a joint state.

The forward kinematics is MuJoCo's on the robot-only model (no scene, no world data): the joint state
(base pose, pedestal height, the arm joints and the finger travel) goes into its qpos, mj_kinematics
gives the body frames, and each shape's body-local ends or box are mapped to the world.

Refuses to load when the model's fingerprint differs from the one stamped in the file (SF-5).
"""

import hashlib
import json
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from src.safety_filter.robot_model import robot_fingerprint

SIDES = ("left", "right")
ARM_JOINTS = 7


_NEVER_CLOSE = frozenset()   # pairs of shape ids that can never come close (SF-23); set by the last RobotShapes built


def never_close_pairs():
    """The never-close pairs of the robot shapes last loaded: a frozenset of frozenset({id_a, id_b}) (SF-23)."""
    return _NEVER_CLOSE


def never_close_fingerprint(model_fp, pairs):
    """The stamp of the merged never-close list (block never_close_pairs of robot_shapes.json, DNC-5): SHA-256 over the robot model's
    fingerprint and the merged entries (pair and source). tools/build_never_close.py writes it; the loader recomputes it and refuses a
    block that does not match (edited by hand, or built for another model)."""
    rows = sorted((min(p["a"], p["b"]), max(p["a"], p["b"]), p["source"]) for p in pairs)
    h = hashlib.sha256()
    h.update(json.dumps([model_fp, rows], sort_keys=True).encode())
    return h.hexdigest()


def shapes_fingerprint(model_fp, shapes):
    """The stamp over the shape values (the "shapes" list of robot_shapes.json: every capsule end, radius and box). SHA-256 over the
    robot model's fingerprint and the shapes as JSON. Added 2026-12-09 (David: the model fingerprint alone did not change when the
    capsule values did). tools/build_filter_shapes.py writes it; the loader recomputes it and refuses a file whose shapes do not match."""
    h = hashlib.sha256()
    h.update(json.dumps([model_fp, shapes], sort_keys=True, separators=(",", ":")).encode())
    return h.hexdigest()


class FingerprintMismatch(RuntimeError):
    """The robot model differs from the one the shapes were built from (SF-5)."""


@dataclass(frozen=True)
class RobotState:
    """The robot's joint state as numbers (the only robot input the filter takes).

    base_xyz (m) and base_quat (w, x, y, z): the robot base in the world. pedestal_m (m): the pedestal's
    lift. q_left, q_right (rad): the seven arm joints of each arm. finger_left, finger_right (m): the travel
    of each finger from closed (the same value on both fingers of one hand).
    """
    base_xyz: tuple = (0.0, 0.0, 0.0)
    base_quat: tuple = (1.0, 0.0, 0.0, 0.0)
    pedestal_m: float = 0.0
    q_left: tuple = (0.0,) * ARM_JOINTS
    q_right: tuple = (0.0,) * ARM_JOINTS
    finger_left: float = 0.0
    finger_right: float = 0.0


@dataclass
class PlacedShape:
    """One shape in the world. A capsule has ends a, b and radius r; a box has centre, rot (3x3) and half sizes."""
    id: str
    arm: str           # "left", "right" or "common"
    part: str          # upper_arm, forearm, shoulder_mount, link7, palm, finger, base, pedestal_base, pedestal_top, torso, eagle_cam, battery
    kind: str          # "capsule" or "box"
    body: str          # the body the shape is attached to (its frame)
    a: np.ndarray = None
    b: np.ndarray = None
    r: float = 0.0
    centre: np.ndarray = None
    rot: np.ndarray = None
    half: np.ndarray = None
    geoms: tuple = ()
    allowed_contact: bool = False  # Part 2: set on a world shape made from an allowed-contact object (e.g. the hotplate): a held object may touch it
    never_touch: bool = False  # SF-65: set on a world shape made from a never-touch object
    work_surface: bool = False  # Phase D fix 1: set on a world shape made from a work surface (the bench top): its push-stop is PUSH_STOP_BEYOND_M_WORK
    support: str = ""  # S1 (SF-113): a held unidentified box: the id of the work surface it rests on, exempt from it
    segment: str = ""  # the resolver's segment (SF-20): upper_arm (links 1-3: contacts move the elbow only), forearm (links 4-6), hand (link 7, palm, fingers), shoulder, body
    exempt_arms: frozenset = frozenset()  # task 4d5f item 1 (M384): the arms whose hand (palm, fingers) is exempt from this world object: the object is that hand's own target

    def aabb(self):
        """Axis-aligned box around the shape (lo, hi)."""
        if self.kind == "capsule":
            lo = np.minimum(self.a, self.b) - self.r
            hi = np.maximum(self.a, self.b) + self.r
        elif self.kind == "cylinder":                 # Phase D fix 4: exact box of a solid cylinder (axis e = rot[:, 2])
            e = self.rot[:, 2]
            ext = self.r * np.sqrt(np.maximum(1.0 - e * e, 0.0)) + self.half[2] * np.abs(e)
            lo, hi = self.centre - ext, self.centre + ext
        else:
            ext = np.abs(self.rot) @ self.half
            lo, hi = self.centre - ext, self.centre + ext
        return lo, hi


def _quat_to_mat(q):
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, np.asarray(q, dtype=float))
    return out.reshape(3, 3)


NECK_JOINTS = ("head_pan_joint", "head_tilt_joint")     # the neck's joints (src/head.py PAN_JOINT, TILT_JOINT; named here so the filter does not import the head)


class RobotShapes:
    """The shapes of one robot model. Built from the JSON file and the robot-only MjModel."""

    def __init__(self, model, shapes_path, use_never_close=True):
        """Args: model (mujoco.MjModel): the robot-only model (src/safety_filter/robot_model.load_robot_only_model);
        shapes_path (str or Path): data/safety_filter/robot_shapes.json.
        use_never_close (bool): load the never-close pair list of the file (SF-23); False checks every pair (comparison runs).

        Raises: FingerprintMismatch if the model's fingerprint is not the file's stamp.
        """
        self.model = model
        self.data = mujoco.MjData(model)
        doc = json.loads(Path(shapes_path).read_text(encoding="utf-8"))
        fp = robot_fingerprint(model)
        if doc.get("fingerprint") != fp:
            raise FingerprintMismatch(
                f"robot model fingerprint {fp[:12]} differs from the shapes file's {str(doc.get('fingerprint'))[:12]}; "
                "rebuild with tools/build_filter_shapes.py")
        if doc.get("shapes_fingerprint") != shapes_fingerprint(fp, doc["shapes"]):
            raise FingerprintMismatch(
                "the shapes do not match the file's shapes_fingerprint (values edited, or a rebuild that is not the stamped file); "
                "re-stamp with tools/build_filter_shapes.py --restamp-shapes, or rebuild")
        self.doc = doc
        global _NEVER_CLOSE
        nc = doc.get("never_close", {})
        if use_never_close and nc and nc.get("fingerprint") != fp:
            raise FingerprintMismatch("the never-close list was built for another robot model")
        merged = doc.get("never_close_pairs")
        if use_never_close and merged is not None:
            # the merged list (Stage 1 sweep + Stage 2 divide and conquer, tools/build_never_close.py, DNC-4): the one the filter uses
            if merged.get("model_fingerprint") != fp:
                raise FingerprintMismatch("the merged never-close list was built for another robot model")
            if merged.get("fingerprint") != never_close_fingerprint(fp, merged["pairs"]):
                raise FingerprintMismatch("the merged never-close list does not match its stamp; rebuild with tools/build_never_close.py")
            self.never_close = frozenset(frozenset((p["a"], p["b"])) for p in merged["pairs"])
        elif use_never_close:
            self.never_close = frozenset(frozenset((p["a"], p["b"])) for p in nc.get("pairs", []))
        else:
            self.never_close = frozenset()
        _NEVER_CLOSE = self.never_close
        self.specs = doc["shapes"]
        self._body = {s["id"]: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, s["frame"]) for s in self.specs}
        self._body_ends = {}
        for s in self.specs:
            if s["kind"] == "capsule":
                self._body_ends[s["id"]] = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n)
                                            for n in s["ends_body"]]
        self._joint, self._finger = {}, {}
        for side in SIDES:
            self._joint[side] = [self._jid(f"openarm_{side}_joint{k}") for k in range(1, ARM_JOINTS + 1)]
            self._finger[side] = [self._jid(f"openarm_{side}_finger_joint{k}") for k in (1, 2)]
        self._base = self._jid("base_float")
        self._pedestal = self._jid("pedestal_joint")
        self._prepare_arrays()
        self._adr_base, self._adr_ped = int(model.jnt_qposadr[self._base]), int(model.jnt_qposadr[self._pedestal])
        self._adr_arm = {s: np.array([model.jnt_qposadr[j] for j in self._joint[s]]) for s in SIDES}
        self._adr_fing = {s: np.array([model.jnt_qposadr[j] for j in self._finger[s]]) for s in SIDES}
        self._qbuf, self._kin_q, self._kin_done = np.array(model.qpos0, float), np.array(model.qpos0, float), False
        # NAV-108 (David 2026-12-15, item 3): the neck's two joints. The neck sits at qpos0 (the working pose) until set_neck gives it a fixed pose.
        try:
            self._neck_adr = tuple(int(model.jnt_qposadr[self._jid(n)]) for n in NECK_JOINTS)
        except ValueError:                                  # a model without the neck (no head): no neck pose can be set
            self._neck_adr = None
        self._neck = None
        self.largest_radius = max((s["radius"] for s in self.specs if s["kind"] == "capsule"), default=0.0)

    def _jid(self, name):
        j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if j < 0:
            raise ValueError(f"robot model has no joint {name}")
        return j

    def set_neck(self, pan_rad, tilt_joint_rad):
        """NAV-108: the neck's fixed pose for every later set_state / set_arms: the pan and the tilt JOINT angles (rad, the joint convention of
        src/head.py). Given once when the arms start to move after a neck command; not tracked live. Raises ValueError if the model has no neck."""
        if self._neck_adr is None:
            raise ValueError("the robot model has no neck joints")
        self._neck = (float(pan_rad), float(tilt_joint_rad))

    def _put_neck(self, q):
        """Writes the fixed neck pose (set_neck) into a joint-state buffer; nothing when no pose is set (the neck stays at qpos0)."""
        if self._neck is not None:
            q[self._neck_adr[0]], q[self._neck_adr[1]] = self._neck

    def set_arms(self, q, state: RobotState):
        """set_state(with_arms(state, q)) with the two arms given as a (2, 7) array (Phase K fix 3, SF-98): the same numbers (base, pedestal and
        fingers from the state), without building a state object and its tuples on every call (about 30 calls per tick)."""
        m, d = self.model, self.data
        q_buf = self._qbuf
        q_buf[:] = m.qpos0
        self._put_neck(q_buf)
        q_buf[self._adr_base:self._adr_base + 3] = state.base_xyz
        q_buf[self._adr_base + 3:self._adr_base + 7] = state.base_quat
        q_buf[self._adr_ped] = state.pedestal_m
        arms = np.asarray(q, dtype=float)
        if arms.shape != (2, ARM_JOINTS) or not np.isfinite(arms).all():
            raise ValueError(f"expected two arms of {ARM_JOINTS} finite joint angles")
        q_buf[self._adr_arm["left"]] = arms[0]
        q_buf[self._adr_fing["left"]] = state.finger_left
        q_buf[self._adr_arm["right"]] = arms[1]
        q_buf[self._adr_fing["right"]] = state.finger_right
        if self._kin_done and np.array_equal(q_buf, self._kin_q) and np.array_equal(d.qpos, q_buf):
            return
        d.qpos[:] = q_buf
        mujoco.mj_kinematics(m, d)
        self._kin_q[:] = q_buf
        self._kin_done = True

    def set_state(self, state: RobotState):
        """Puts the joint state into the data and runs the kinematics (no dynamics, no stepping). When the joint state is the
        one the kinematics was last run for, nothing is recomputed (SF-70)."""
        m, d = self.model, self.data
        q = self._qbuf
        q[:] = m.qpos0
        self._put_neck(q)
        q[self._adr_base:self._adr_base + 3] = state.base_xyz
        q[self._adr_base + 3:self._adr_base + 7] = state.base_quat
        q[self._adr_ped] = state.pedestal_m
        for side, qa, f in (("left", state.q_left, state.finger_left), ("right", state.q_right, state.finger_right)):
            qa = np.asarray(qa, dtype=float)
            if qa.shape != (ARM_JOINTS,) or not np.isfinite(qa).all():
                raise ValueError(f"{side}: expected {ARM_JOINTS} finite joint angles")
            q[self._adr_arm[side]] = qa
            q[self._adr_fing[side]] = f
        if self._kin_done and np.array_equal(q, self._kin_q) and np.array_equal(d.qpos, q):
            return
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        self._kin_q[:] = q
        self._kin_done = True

    def _prepare_arrays(self):
        """Index arrays so that place() is one vectorised pass (built once)."""
        cap_idx, box_idx = [], []
        for k, sp in enumerate(self.specs):
            (cap_idx if sp["kind"] == "capsule" else box_idx).append(k)
        self._cap_idx, self._box_idx = np.array(cap_idx, int), np.array(box_idx, int)
        mb = lambda n: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, n)
        if len(cap_idx):
            self._cap_ba = np.array([mb(self.specs[k]["ends_body"][0]) for k in cap_idx])
            self._cap_bb = np.array([mb(self.specs[k]["ends_body"][1]) for k in cap_idx])
            self._cap_la = np.array([self.specs[k]["ends_local"][0] for k in cap_idx], float)
            self._cap_lb = np.array([self.specs[k]["ends_local"][1] for k in cap_idx], float)
            self._cap_r = np.array([self.specs[k]["radius"] for k in cap_idx], float)
            # a capsule may cover only a fraction range [t0, t1] of the segment between its two body-local ends (SF-14)
            self._cap_t0 = np.array([self.specs[k].get("t_range", [0.0, 1.0])[0] for k in cap_idx], float)
            self._cap_t1 = np.array([self.specs[k].get("t_range", [0.0, 1.0])[1] for k in cap_idx], float)
        if len(box_idx):
            self._box_b = np.array([mb(self.specs[k]["frame"]) for k in box_idx])
            self._box_c = np.array([self.specs[k]["center_local"] for k in box_idx], float)
            self._box_rl = np.array([_quat_to_mat(self.specs[k]["quat_local"]) for k in box_idx])
            self._box_h = np.array([self.specs[k]["half"] for k in box_idx], float)

    def place_arrays(self):
        """The shapes of the state last set, as arrays: capsule ends A, B (in the order of the capsule shapes) and box centres C
        and rotations R (in the order of the box shapes). The numbers place() puts into its PlacedShape objects."""
        d = self.data
        xpos = d.xpos
        xmat = d.xmat.reshape(-1, 3, 3)
        A = B = C = Rw = None
        if len(self._cap_idx):
            A0 = xpos[self._cap_ba] + np.einsum("kij,kj->ki", xmat[self._cap_ba], self._cap_la)
            B0 = xpos[self._cap_bb] + np.einsum("kij,kj->ki", xmat[self._cap_bb], self._cap_lb)
            A = A0 + self._cap_t0[:, None] * (B0 - A0)
            B = A0 + self._cap_t1[:, None] * (B0 - A0)
        if len(self._box_idx):
            C = xpos[self._box_b] + np.einsum("kij,kj->ki", xmat[self._box_b], self._box_c)
            Rw = np.einsum("kij,kjl->kil", xmat[self._box_b], self._box_rl)
        return A, B, C, Rw

    def place(self, state: RobotState):
        """All shapes in the world for this joint state (one vectorised pass). Returns a list of PlacedShape in spec order."""
        self.set_state(state)
        A, B, C, Rw = self.place_arrays()
        out = [None] * len(self.specs)
        if len(self._cap_idx):
            for n, k in enumerate(self._cap_idx):
                sp = self.specs[k]
                out[k] = PlacedShape(id=sp["id"], arm=sp["arm"], part=sp["part"], kind="capsule", body=sp["frame"],
                                     a=A[n], b=B[n], r=float(self._cap_r[n]), geoms=tuple(sp["geoms"]),
                                     segment=sp.get("segment", ""))
        if len(self._box_idx):
            for n, k in enumerate(self._box_idx):
                sp = self.specs[k]
                out[k] = PlacedShape(id=sp["id"], arm=sp["arm"], part=sp["part"], kind="box", body=sp["frame"],
                                     centre=C[n], rot=Rw[n], half=self._box_h[n], geoms=tuple(sp["geoms"]),
                                     segment=sp.get("segment", ""))
        return out

    def hand_frame(self, side):
        """Pose (position, rotation) of link 7 of one arm in the world, for the held-object offsets."""
        b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"openarm_{side}_link7")
        return self.data.xpos[b].copy(), self.data.xmat[b].reshape(3, 3).copy()
