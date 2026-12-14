"""Replays a recorded run (written by src/run_record.py): checks that the states match the live run exactly and renders its cameras offline.

Typical use:

    from src.replay import replay_run
    report = replay_run("data/runs/run1", out_dir="data/runs/run1/replay", cameras=["eagle_cam"], hz=15)

The replay rebuilds the model from the recording's recipe (and checks its SHA-256 hash, the Secure Hash Algorithm with a 256-bit
digest), then runs src/control_loop.run_loop with cfg["replay"]: the same spawn and settle, the same physics step, but the
recorded control vector (ctrl), base velocity and gripper force limits instead of live command sources. The state after the settle
and the state hash after every control tick must equal the live run's, bit for bit. The first mismatch is reported with its tick and
the parts of the state that differ; the replay stops at the next 1 s state checkpoint (immediately, when the mismatching tick is
itself a checkpoint). Bit-exact reproduction is only guaranteed on the same machine, MuJoCo version and central processing unit
(CPU) architecture; on another one the replay adds a warning to the report and still reports any mismatch.

Localizer recordings (meta "base_pose_source": "localizer", NAV-30): the base pose the settle reads is the robot's own localizer, so the replay
rebuilds the localizer with the recording's seed ("localizer_seed") and registers it (src/base_pose_source). The states are then compared within
the replay tolerance of config REPLAY_TOL instead of bit for bit: at the settle and at every 1 s checkpoint, the base position, heading, arm joints and
object positions must each be within their limit (a checkpoint is the only place a full state is stored; the per-tick hashes are still counted, and
the first tick where one differs is reported as information). Event timing is not compared: the phase labels come from the recording. A mismatch
names each quantity over its limit, with the tick, the size and the limit. Recordings with any other source keep the exact check.

Cameras: every `hz` (30 by default; it must be a whole divisor of the physics rate) all selected cameras (default: all recorded)
are rendered from the state at that physics step, with the policy cameras' own settings by default (each camera's "shadows" flag
as in robot_specs.CAMERA_SPECS). The argument `video` says what is written:
    "none"      verify only: no rendering, no OpenGL (graphics library) context, no output files (faster)
    "preview"   lossy MP4 (MPEG-4 Part 14 file, OpenCV, MPEG-4 Part 2 video), one video per camera, out_dir/<camera>.mp4, playing at `hz` frames per second of
                sim time
    "training"  lossless Portable Network Graphics (PNG) frames, one folder per camera, out_dir/<camera>/<tick:06d>.png (the control
                tick the frame was rendered in)
    "viewer"    one MP4 of the live viewer's picture (src/viewer_composite.py: the follow camera, the status panel, the three camera
                tiles), 1920x1080 by default, shadows on everywhere unless shadows="off", out_dir/<name>.mp4, plus a PNG of the same picture at the
                handoff frame, out_dir/<name>_handoff.png
In the "preview" and "training" modes the run also writes out_dir/frames.csv (comma-separated values with the columns frame, tick,
sim_time) and out_dir/replay_report.json; in the "viewer" mode these files are named out_dir/<name>_frames.csv and
out_dir/<name>_report.json.
"""

import csv
import ctypes
import importlib
import json
import math
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np

from src import base_pose_source, robot_specs
from src.localizer_setup import make_localizer_runtime
from src.task_config import REPLAY_TOL
from src.base_control import base_yaw
from src.cameras import CameraRig
from src.control_loop import _headless_context, run_loop
from src import face as face_mod
from src.run_record import (describe_state_diff, get_state, jsonable, load_recording, model_hash, new_state_buffer, specs_snapshot,
                            state_hash)
from src.simulator import RobotSimulator

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _load_entry(spec):
    """Imports the function named "module:function".

    Args:
        spec (str or None): The name, or None.

    Returns:
        callable or None: The function; None if `spec` is None.
    """
    if not spec:
        return None
    module, func = spec.split(":")
    return getattr(__import__(module, fromlist=[func]), func)


def build_model(meta):
    """Rebuilds the model and data of a recorded run from the recipe in its metadata.

    The recipe is meta["model"], one of:
      {"entry": "module:function", "cfg": {...}}   a task's own rebuild function, called as function(cfg, meta) -> (model, data, reset)
                                                  (written by src/episode_runner.run_episode from the task's "recipe");
      {"kind": "scene", "scene": path}             a scene file relative to the project root, loaded with RobotSimulator;
      {"kind": "task", "task_cfg": {...}}          the form of older beaker recordings (built with src/task_beaker_hotplate.load_task).
    The cameras come from the recording's own meta["robot_specs"]["CAMERA_SPECS"].

    Args:
        meta (dict): The recording's metadata (the "meta" entry of src/run_record.load_recording).

    Returns:
        tuple: (model, data, reset), where model (mujoco.MjModel) and data (mujoco.MjData) are the rebuilt model and its data, and
        reset (callable) takes (model, data) and repeats what the live run did to data before run_loop: for an "entry" or
        "task" recipe it resets the data and applies the task's object poses, for a "scene" recipe it does nothing.

    Raises:
        ValueError: If the recipe has no known form.
    """
    recipe = meta["model"]
    cams = meta["robot_specs"]["CAMERA_SPECS"]
    if "entry" in recipe:
        module_name, function_name = recipe["entry"].split(":")
        return getattr(importlib.import_module(module_name), function_name)(recipe["cfg"], meta)
    if recipe["kind"] == "task":
        from src.task_beaker_hotplate import apply_task_poses, load_task      # only older recordings need the beaker task here
        task_cfg = recipe["task_cfg"]
        sim = load_task(cfg=task_cfg, cameras=cams)

        def reset(model, data):
            mujoco.mj_resetData(model, data)
            apply_task_poses(model, data, task_cfg)
    elif recipe["kind"] == "scene":
        sim = RobotSimulator(model_path=str(PROJECT_ROOT / recipe["scene"]), cameras=cams, pedestal_lift=robot_specs.PEDESTAL_SPECS)
        reset = lambda model, data: None
    else:
        raise ValueError(f"unknown model recipe {recipe!r}")
    return sim.model, sim.data, reset


def release_build_memory():
    """Gives the memory that the model build (MjSpec.compile) freed but the C allocator kept back to the operating system (glibc malloc_trim).

    Compiling the scene transiently needs about 2 GB; the compiled model is 0.4 GB, but without this the process keeps about 1.9 GB resident (video export speed task,
    2026-11-16, row M323). It changes no value and only does something on Linux with glibc; elsewhere it does nothing.
    """
    try:
        ctypes.CDLL("libc.so.6").malloc_trim(0)
    except (OSError, AttributeError):
        pass


CONTAINER = {"mp4v": ".mp4", "avc1": ".mp4", "VP90": ".webm", "VP80": ".webm", "MJPG": ".avi", "XVID": ".avi"}   # file extension per fourcc


def open_video(path, fps, size, codec="mp4v", quality=None):
    """Opens an OpenCV video writer.

    Args:
        path (str or pathlib.Path): Output video file.
        fps (float): Frames per second of the video, in sim time.
        size (tuple): (width, height) of the frames in pixels.
        codec (str): Four-character code (fourcc) of the video codec. Defaults to "mp4v".
        quality (int or None): Writer quality from 0 to 100, passed to the writer if not None. Defaults to None (the codec's
            default).

    Returns:
        cv2.VideoWriter: The opened writer.

    Raises:
        RuntimeError: If the writer could not be opened for this codec and path.
    """
    w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*codec), fps, size)
    if not w.isOpened():
        raise RuntimeError(f"could not open a '{codec}' video writer for {path}")
    if quality is not None:
        w.set(cv2.VIDEOWRITER_PROP_QUALITY, quality)
    return w


ARM_JOINT_NAMES = [f"openarm_{side}_joint{i}" for side in ("left", "right") for i in range(1, 8)]     # the robot's arm joints (src/robot_helpers.py names)
TOLERANCE_UNITS = {"base_pos_m": "m", "heading_rad": "rad", "arm_joints_rad": "rad", "objects_m": "m"}   # the quantities with a limit in REPLAY_TOL


def tolerance_index(model):
    """The qpos addresses that the replay tolerance compares: the base (the first free joint), the other free joints (the objects) and the arm joints.

    Args:
        model (mujoco.MjModel): The rebuilt model.

    Returns:
        dict: "base" (int, qpos address of the base's x), "objects" (list of int, the qpos address of each other free joint) and "arms" (list of int,
        the qpos address of each arm joint).

    Raises:
        ValueError: If the model has no free joint (no base).
    """
    import mujoco
    free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    if not free:
        raise ValueError("the model has no free joint: no base to compare for the replay tolerance")
    return {"base": int(model.jnt_qposadr[free[0]]), "objects": [int(model.jnt_qposadr[j]) for j in free[1:]],
            "arms": [int(model.jnt_qposadr[model.joint(n).id]) for n in ARM_JOINT_NAMES]}


def tolerance_differences(index, qpos, ref):
    """The largest difference of each quantity with a limit, between two qpos vectors.

    Args:
        index (dict): From tolerance_index().
        qpos (numpy.ndarray): The replayed generalised positions.
        ref (numpy.ndarray): The recorded generalised positions (same length).

    Returns:
        dict: "base_pos_m" (m, the larger of the x and y differences), "heading_rad" (rad, the yaw difference wrapped to -pi..pi), "arm_joints_rad"
        (rad, the largest of the arm joints) and "objects_m" (m, the largest component of any object's position; 0 with no object).
    """
    b = index["base"]

    def yaw(q):
        qw, qx, qy, qz = (float(v) for v in q[b + 3:b + 7])
        return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

    dyaw = yaw(qpos) - yaw(ref)
    return {"base_pos_m": float(np.max(np.abs(qpos[b:b + 2] - ref[b:b + 2]))),
            "heading_rad": abs(math.atan2(math.sin(dyaw), math.cos(dyaw))),
            "arm_joints_rad": float(np.max(np.abs(qpos[index["arms"]] - ref[index["arms"]]))),
            "objects_m": max((float(np.max(np.abs(qpos[a:a + 3] - ref[a:a + 3]))) for a in index["objects"]), default=0.0)}


def tolerance_violations(diffs):
    """The quantities whose difference is over its REPLAY_TOL limit, as text: name, size and limit with units.

    Args:
        diffs (dict): From tolerance_differences().

    Returns:
        list of str: one entry per quantity over its limit; empty if all are within.
    """
    return [f"{name} {diffs[name]:.3g} {unit} (limit {REPLAY_TOL[name]:.3g} {unit})"
            for name, unit in TOLERANCE_UNITS.items() if diffs[name] > REPLAY_TOL[name]]


def _keep_max(tolerance_report, diffs):
    """Records the largest difference seen for each quantity in the report's "max" entry."""
    for name, value in diffs.items():
        tolerance_report["max"][name] = max(tolerance_report["max"].get(name, 0.0), value)


class ReplayMismatch(RuntimeError):
    """Raised when the rebuilt model or the replayed initial state differs from the recorded one."""
    pass


class PngFrames:
    """Writes each frame as out/<camera>/<tick:06d>.png (lossless); same write / release interface as a cv2.VideoWriter.

    Attributes:
        folder (pathlib.Path): Folder that receives the Portable Network Graphics (PNG) files. It is created on construction.
    """

    def __init__(self, folder):
        """Creates the output folder.

        Args:
            folder (str or pathlib.Path): Folder for the frames; missing parent folders are created.
        """
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)

    def write(self, frame_bgr, tick):
        """Writes one frame as <folder>/<tick:06d>.png.

        Args:
            frame_bgr (numpy.ndarray): Frame as an (height, width, 3) uint8 array in blue-green-red (BGR) channel order.
            tick (int): Control tick the frame was rendered in; it names the file.

        Raises:
            RuntimeError: If the file could not be written.
        """
        if not cv2.imwrite(str(self.folder / f"{tick:06d}.png"), frame_bgr):
            raise RuntimeError(f"could not write a PNG to {self.folder}")

    def release(self):
        """Does nothing; present so PngFrames can stand in for a cv2.VideoWriter."""
        pass


def replay_run(run_dir, out_dir=None, cameras=None, video="preview", hz=30.0, size=None, shadows="policy", codec="mp4v", quality=None,
               verify=True, max_ticks=None, render_ticks=None, quiet=False, name="viewer", after_handoff_s=None, legend_extra=None, face=None, intro=None, still_ticks=None, step_hook=None, render_at_ticks=None, clock_offset_s=None, info_hook=None, on_model_built=None, tile_reuse_tol=None, tile_every=1):
    """Replays a recorded run: verifies its states and optionally renders its cameras.

    The recording is rebuilt and re-simulated through src/control_loop.run_loop (see the module docstring for what is checked and
    what each video mode writes). The states are verified over the whole run, or up to `max_ticks`, whatever the render range.
    A mismatch of the state after the settle, or of the rebuilt model, raises ReplayMismatch; a mismatch later in the run does not
    raise but is returned in the report.

    Args:
        run_dir (str or pathlib.Path): Recording directory (the one that holds meta.json).
        out_dir (str, pathlib.Path or None): Directory for the videos, frames, frame table and report. Created if missing. Required
            unless `video` is "none". Defaults to None.
        cameras (list of str or None): Names of the cameras to render; None means all recorded cameras. Defaults to None.
        video (str): "none" (verify only), "preview" (one lossy MP4 per camera), "training" (lossless PNG frames per camera) or
            "viewer" (one MP4 of the live viewer's layout). Defaults to "preview".
        hz (float): Rendering rate in frames per second of sim time; it must be a whole divisor of the physics rate, and in "training"
            mode it must not exceed the control tick rate recorded in the metadata. Defaults to 30.0.
        size (tuple or None): (width, height) in pixels that replaces the camera resolution; in "viewer" mode it is the size of the
            whole picture and defaults to (1920, 1080) when None. Defaults to None (the recorded camera resolution).
        shadows (str): "policy" (each camera as recorded), "on" or "off" for all cameras; in "viewer" mode "policy" means "on"
            (the follow view and the tiles with shadows, as before) and "off" draws none anywhere (row M322). Defaults to "policy".
        codec (str): OpenCV four-character code (fourcc) of the videos; it also selects the file extension of the "preview" videos
            through CONTAINER. Defaults to "mp4v".
        quality (int or None): Writer quality from 0 to 100, if the codec honours it. Defaults to None (the codec's default).
        verify (bool): Whether to check the states against the recording. If False, `ok` in the report is None. Defaults to True.
        max_ticks (int or None): Stop the replay after this many control ticks; None means the whole recording. Defaults to None.
        render_ticks (tuple or None): (first, last) control tick range, inclusive, in which frames are rendered; None means all
            ticks. Defaults to None.
        quiet (bool): If True, print nothing. Defaults to False.
        name (str): "viewer" mode only: the file stem of the MP4, the handoff PNG, the frame table and the report. Defaults to "viewer".
        after_handoff_s (float or None): Stop the replay (and the video) this many seconds of sim time after the handoff, which is the
            first label of the recording that equals its meta "handoff_label" ("DONE" for older recordings); combined with `max_ticks` by taking the smaller. Defaults to None.
        face (bool or None): Whether the rebuilt model has the robot's head and face (src/face.py), which only the "viewer" video shows (it smiles from the tick
            at which the task's success check first passes, if the recording's recipe names one). None follows FACE_CFG / the --no-face switch. The model hash that
            verifies the replay does not depend on it. Defaults to None.
        legend_extra (list or None): "viewer" mode only: extra (key, label) pairs for the key legend of the status panel; None
            means the keys of the episode viewer for the recorded mode. Defaults to None. (The video draws no key legend; kept for the callers.)
        intro (list or None): "viewer" mode only: pictures held at the start, before the first tick, for the phases before the robot moves. Each entry is a
            dict {"note": str (the message of the panel, e.g. "Planning..."), "seconds": float (how long it is held), "plan": bool (whether the plan rows are
            shown), "still": str or None (a label: the last picture of the entry is saved as PNG, see `still_ticks`)}. The picture is the state after the settle, drawn with
            the panel's "sim time" at that state; these frames are not sim time and have tick -1 in the frame table. None means no intro. Defaults to None.
        still_ticks (dict or None): "viewer" mode only: {label: control tick}; the first picture at or after each tick is saved as <out>/<name>_still_<label>.png
            (the whole picture) and <name>_panel_<label>.png (the status panel alone). Defaults to None.
        render_at_ticks (set or None): "viewer" mode only: render a picture only at these control ticks (those that are also rendering ticks of `hz`), for stills without a
            whole video. None renders every rendering tick. Defaults to None.
        info_hook (callable or None): "viewer" mode only: called as info_hook(info, data, tick) for every picture; it may add display keys. Defaults to None.
        clock_offset_s (float or None): "viewer" mode only: draws the stance-search video's big clock, reading this many real seconds plus the simulated time (M321). None draws none. Defaults to None.
        tile_reuse_tol (float or None): "viewer" mode only: see CompositeRenderer; None draws the tiles every picture. Defaults to None.
        tile_every (int): "viewer" mode only: see CompositeRenderer; the picture number given to it is the real-run frame number. Defaults to 1.
        on_model_built (callable or None): Called with no arguments once the model is rebuilt and its build memory released (the parallel video export staggers its workers' starts with it). Defaults to None.
        step_hook (callable or None): Called as step_hook(step_count, data) after every physics step (for measurements; it must only read `data`). Defaults to None.

    Returns:
        dict: The report, also written to out_dir/replay_report.json (out_dir/<name>_report.json in "viewer" mode) unless `video` is
        "none". Keys:
            run (str): `run_dir` as a string.
            ok (bool or None): True if every state matched and all `n_ticks` ticks ran, False otherwise; None if `verify` is False.
            ticks (int): Number of control ticks replayed.
            n_ticks_recorded (int): Number of control ticks in the recording.
            mismatch (dict or None): None if nothing differed; otherwise "tick" (int, first control tick whose state hash differs),
                "sim_time" (float, seconds) and, once a checkpoint was reached, "differs" (list of str describing the parts of the
                state that differ).
            warnings (list of str): Non-fatal notes, such as changed robot specifications or a different machine or MuJoCo version.
            videos (dict): Output path (str) per camera name, or under "viewer" the MP4; empty if nothing is rendered.
            frames_rendered (int): Number of frames written per camera.
            wall_seconds (float): Elapsed real time of the call, in seconds.
            handoff_tick (int or None): Control tick of the first handoff label, or None if the recording has none.
            handoff_still (str): "viewer" mode only, present once saved: path of the PNG of the picture at the handoff frame.
            video_bytes (dict): Present if anything was written: size in bytes of each entry of `videos` (the sum of the PNG files
                for a folder).

    Raises:
        ValueError: If `video` is unknown, `out_dir` is missing when needed, a camera is not in the recording, a camera size exceeds
            the offscreen buffer, `hz` is not a whole divisor of the physics rate or exceeds the tick rate in "training" mode, or
            `after_handoff_s` is given for a recording without a handoff, or the recorded model recipe is unknown.
        ReplayMismatch: If the rebuilt model hash or the state after the settle differs from the recording (the latter only when
            `verify` is True).
    """
    wall0 = time.perf_counter()
    rec = load_recording(run_dir)
    meta = rec["meta"]
    labels = meta.get("labels", [])
    handoff_label = meta.get("handoff_label", "DONE")
    handoff_tick = next((l["tick"] for l in labels if l["label"] == handoff_label), None)
    if after_handoff_s is not None:
        if handoff_tick is None:
            raise ValueError("after_handoff_s needs a recording with a handoff (no handoff label in it)")
        end = handoff_tick + int(round(after_handoff_s * meta["source_hz"]))
        max_ticks = end + 1 if max_ticks is None else min(max_ticks, end + 1)
    n_ticks = len(rec["ctrl"]) if max_ticks is None else min(len(rec["ctrl"]), max_ticks)
    report = {"run": str(run_dir), "ok": None, "ticks": 0, "n_ticks_recorded": len(rec["ctrl"]), "mismatch": None, "warnings": [], "videos": {}}

    if specs_snapshot() != meta["robot_specs"]:
        report["warnings"].append("robot_specs differ from the recording's (the model hash below says whether the model changed)")
    previous_face = face_mod.get_override()
    if face is not None:
        face_mod.set_enabled(face)
    try:
        model, data, reset = build_model(meta)
    finally:
        face_mod.set_enabled(previous_face)
    release_build_memory()
    if on_model_built is not None:
        on_model_built()
    head = face_mod.Face(model)
    smile_check = _load_entry(meta["model"].get("success")) if head.textured and isinstance(meta.get("model"), dict) else None
    if model_hash(model) != meta["model_sha256"]:
        raise ReplayMismatch("the rebuilt model differs from the recorded one (model_sha256): the scene, robot specs or MuJoCo changed")
    if mujoco.__version__ != meta["mujoco"] or meta["machine"] != __import__("platform").machine():
        report["warnings"].append(f"recorded with MuJoCo {meta['mujoco']} on {meta['machine']}; bit-exact replay is not guaranteed here")
    reset(model, data)
    localizer_rec = meta.get("base_pose_source") == base_pose_source.LOCALIZER      # NAV-30: recorded with the localizer as the base pose source
    tol_index = tolerance_index(model) if localizer_rec else None
    if localizer_rec:
        report["tolerance"] = {"mode": "localizer", "limits": {k: REPLAY_TOL[k] for k in TOLERANCE_UNITS}, "max": {}, "settle": None,
                               "first_exact_hash_difference_tick": None}

    spt = meta["steps_per_tick"]
    physics_hz = 1.0 / model.opt.timestep
    every = physics_hz / hz
    if abs(every - round(every)) > 1e-6:
        raise ValueError(f"camera rate {hz} Hz is not a whole divisor of the physics rate {physics_hz:.0f} Hz")
    every = int(round(every))

    # --- cameras and videos ---
    rig, specs, writers, frames_csv, gl_keepalive = None, [], {}, None, None
    out = Path(out_dir) if out_dir else None
    if video not in ("none", "preview", "training", "viewer"):
        raise ValueError(f"video must be none, preview, training or viewer, not {video!r}")
    composite, still = None, {"path": None, "saved": False, "done": set()}
    if video == "viewer":
        size = tuple(size) if size else (1920, 1080)
        shadows = "off" if shadows == "off" else "on"
        model.vis.global_.offwidth = max(model.vis.global_.offwidth, size[0])      # the offscreen buffer must hold the follow view (before the GL context exists)
        model.vis.global_.offheight = max(model.vis.global_.offheight, size[1])
    if video == "training" and hz > meta["source_hz"] + 1e-9:
        raise ValueError(f"training frames are named by tick: --hz must be at most the tick rate ({meta['source_hz']:g} Hz)")
    if video != "none":
        if out is None:
            raise ValueError(f"video={video!r} needs an out_dir")
        out.mkdir(parents=True, exist_ok=True)
        known = {cs["name"]: cs for cs in meta["robot_specs"]["CAMERA_SPECS"]}
        for cam_name in (cameras if cameras else list(known)):
            if cam_name not in known:
                raise ValueError(f"camera '{cam_name}' not in the recording; has {sorted(known)}")
            cs = dict(known[cam_name])
            if size and video != "viewer":
                cs["resolution"] = tuple(size)
            else:
                cs["resolution"] = tuple(cs["resolution"])
            if shadows != "policy":
                cs["shadows"] = shadows == "on"
            if cs["resolution"][0] > model.vis.global_.offwidth or cs["resolution"][1] > model.vis.global_.offheight:
                raise ValueError(f"{cs['resolution']} is larger than the offscreen buffer "
                                 f"{model.vis.global_.offwidth}x{model.vis.global_.offheight} of the recorded cameras")
            specs.append(cs)
        gl_keepalive, context = _headless_context(model)
        rig = CameraRig(model, specs, context, shadows=bool(meta["loop_cfg"].get("camera_shadows", True)))
        if video == "viewer":
            from src.viewer_composite import CompositeRenderer
            if legend_extra is None:
                legend_extra = ([("F9", "take over"), ("Enter", "hand back")] if meta.get("mode") == "auto" else []) + [("Del", "abort")]
            composite = CompositeRenderer(model, context, specs, size=size, legend_extra=legend_extra, panel_static=(meta.get("task") or {}).get("panel"), shadows=shadows == "on", tile_reuse_tol=tile_reuse_tol, tile_every=tile_every)
            path = out / f"{name}.mp4"
            writers["viewer"] = open_video(path, hz, size, codec, quality)
            report["videos"]["viewer"] = str(path)
            still["path"] = out / f"{name}_handoff.png"
        for cs in ([] if video == "viewer" else specs):
            if video == "preview":
                path = out / f"{cs['name']}{CONTAINER.get(codec, '.mp4')}"
                writers[cs["name"]] = open_video(path, hz, tuple(cs["resolution"]), codec, quality)
            else:
                path = out / cs["name"]
                writers[cs["name"]] = PngFrames(path)
            report["videos"][cs["name"]] = str(path)
        frames_csv = open(out / (f"{name}_frames.csv" if video == "viewer" else "frames.csv"), "w", newline="")
        fw = csv.writer(frames_csv)
        fw.writerow(["frame", "tick", "sim_time"])

    # --- verification state ---
    buf = new_state_buffer(model)
    st = {"mismatch": None, "pending": None, "frames": 0, "stop": False}

    def on_start(model_, data_):
        """Compares the state after the settle with the recorded one.

        Passed to run_loop as cfg["replay"]["on_start"]; run_loop calls it once, after the settle and before the first tick.
        It reads the enclosing `verify`, `rec` and `buf`, and overwrites `buf` with the current state.

        Args:
            model_ (mujoco.MjModel): The model being replayed.
            data_ (mujoco.MjData): Its data, after the settle.

        Raises:
            ReplayMismatch: If `verify` is True and the state differs from the recorded initial state.
        """
        get_state(model_, data_, buf)
        if verify and localizer_rec:
            diffs = tolerance_differences(tol_index, buf[1:1 + model.nq], rec["initial_state"][1:1 + model.nq])
            report["tolerance"]["settle"] = diffs
            _keep_max(report["tolerance"], diffs)
            bad = tolerance_violations(diffs)
            if bad:
                raise ReplayMismatch("the state after the settle differs from the live run's by more than the replay tolerance (tick 0, NAV-30): " + "; ".join(bad))
        elif verify and not np.array_equal(buf, rec["initial_state"]):
            raise ReplayMismatch("the state after the settle differs from the live run's: " + "; ".join(describe_state_diff(model_, buf, rec["initial_state"])))
        if composite is not None and intro:
            static = (meta.get("task") or {}).get("panel") or {}
            for entry in intro:
                info = composite_info(0, data_)
                info["panel"] = {"instruction": static.get("instruction"), "note": entry["note"], "steps": static.get("steps") if entry.get("plan") else None, "index": 0, "phase": None}
                bgr = None
                for _ in range(max(1, int(round(entry["seconds"] * hz)))):
                    bgr = cv2.cvtColor(composite.render(data_, info), cv2.COLOR_RGB2BGR)
                    writers["viewer"].write(bgr)
                    fw.writerow([st["frames"], -1, f"{data_.time:.6f}"])
                    st["frames"] += 1
                if entry.get("still"):
                    save_still(entry["still"], bgr)

    def save_still(label, bgr):
        """Saves the whole picture and the status panel alone as PNG files (`intro` and `still_ticks`)."""
        left, top, pw, ph = composite.panel_box
        cv2.imwrite(str(out / f"{name}_still_{label}.png"), bgr)
        cv2.imwrite(str(out / f"{name}_panel_{label}.png"), bgr[top:top + ph, left:left + pw])

    phase_at = np.empty(len(rec["ctrl"]), dtype=object)
    for i, l in enumerate(labels):
        phase_at[l["tick"]:(labels[i + 1]["tick"] if i + 1 < len(labels) else len(phase_at))] = l["label"]
    tick_dt = spt * model.opt.timestep

    def composite_info(tick, data_):
        """Builds what the live viewer's status panel would show at a tick, from the recording.

        It reads the enclosing `rec` (the recorded base velocity), `phase_at` (the phase label per tick), `handoff_tick`,
        `tick_dt`, `meta` and `hz`; it changes nothing.

        Args:
            tick (int): Control tick, counted from 0.
            data_ (mujoco.MjData): Data at the state of that tick; its time and base orientation are used.

        Returns:
            dict: Information for CompositeRenderer.render with the keys "time" (float, sim time in seconds), "base_vel" (tuple of
            the recorded world-frame base velocity vx, vy in metres per second and wz in radians per second), "twist" (tuple of
            forward speed in metres per second and yaw rate in radians per second, from the base velocity rotated into the
            base frame), "status" (str, the phase label, followed by the whole seconds since the handoff once it has happened),
            "mode" ("teleop" for the recorded phase "OPERATOR", "auto" for other phases, or None unless the recording's mode is
            "auto") and "fps" (float, the rendering rate `hz`).
        """
        vx, vy, wz = (float(v) for v in rec["basevel"][tick])
        yaw = base_yaw(data_)
        phase = phase_at[tick] or "DRIVE"
        status = phase + (f"  (+{(tick - handoff_tick) * tick_dt:.0f} s)" if handoff_tick is not None and tick >= handoff_tick else "")
        info = {"time": data_.time, "base_vel": (vx, vy, wz), "twist": (vx * math.cos(yaw) + vy * math.sin(yaw), wz), "status": status,
                "mode": ("teleop" if phase == "OPERATOR" else "auto") if meta.get("mode") == "auto" else None, "fps": hz}
        if clock_offset_s is not None:                                  # the stance-search video's clock (M321): the search's end in real seconds plus the run's simulated time
            info["clock_s"] = clock_offset_s + data_.time
        if info_hook is not None:                                       # a display hook (cat demo): may add "ghost", "ghost2", "decor", "caption" to the info
            info_hook(info, data_, tick)
        return info

    def on_step(step_count, data_):
        """Renders and writes the frames of one physics step, when this step is a rendering step.

        Passed to run_loop as cfg["replay"]["on_step"]; run_loop calls it after every physics step. A frame is rendered when
        `step_count` is a multiple of `every` and its control tick, (step_count - 1) // spt, lies in `render_ticks`. In "viewer"
        mode (`composite` is set) the composite picture goes to writers["viewer"], and the first picture at or after the handoff
        tick is also saved as a PNG (the enclosing `still` and report["handoff_still"] are set). Otherwise, when a camera rig
        exists, every selected camera image goes to its writer (with the tick as well in "training" mode). In both cases a row
        is added to the frame table (`fw`) and st["frames"] is incremented. Nothing is done in "none" mode.

        Args:
            step_count (int): Number of physics steps taken so far in the run, including this one.
            data_ (mujoco.MjData): Data after this step.
        """
        if step_hook is not None:
            step_hook(step_count, data_)
        if composite is not None and step_count % every == 0 and (render_ticks is None or render_ticks[0] <= (step_count - 1) // spt <= render_ticks[1]) and (render_at_ticks is None or (step_count - 1) // spt in render_at_ticks):
            tick = (step_count - 1) // spt
            info_ = composite_info(tick, data_)
            info_["frame_no"] = step_count // every - 1                      # the picture's number in the whole real run (not in this render range)
            bgr = cv2.cvtColor(composite.render(data_, info_), cv2.COLOR_RGB2BGR)
            writers["viewer"].write(bgr)
            for label in [l for l, t in (still_ticks or {}).items() if tick >= t and l not in still["done"]]:
                save_still(label, bgr)
                still["done"].add(label)
            if not still["saved"] and handoff_tick is not None and tick >= handoff_tick:        # the picture at the handoff frame
                cv2.imwrite(str(still["path"]), bgr)
                still["saved"] = True
                report["handoff_still"] = str(still["path"])
            fw.writerow([st["frames"], tick, f"{data_.time:.6f}"])
            st["frames"] += 1
        elif rig is not None and composite is None and step_count % every == 0 and (render_ticks is None or render_ticks[0] <= (step_count - 1) // spt <= render_ticks[1]):
            rig.render(data_)
            tick = (step_count - 1) // spt
            for cs in specs:
                bgr = cv2.cvtColor(rig.images[cs["name"]], cv2.COLOR_RGB2BGR)
                writers[cs["name"]].write(bgr, tick) if video == "training" else writers[cs["name"]].write(bgr)
            fw.writerow([st["frames"], tick, f"{data_.time:.6f}"])
            st["frames"] += 1

    def on_tick_end(frame, data_):
        """Checks the state hash after a control tick against the recording.

        Passed to run_loop as cfg["replay"]["on_tick_end"]. Does nothing if `verify` is False. On the first hash mismatch it records
        st["mismatch"] with the tick and sim time. If that tick is a recorded checkpoint it also records which parts of the state
        differ and sets st["stop"] so the replay ends; otherwise it sets st["pending"] and does the same at the next checkpoint
        tick, prefixing each description with that tick.

        Args:
            frame (int): The control tick that just finished, counted from 0.
            data_ (mujoco.MjData): Data after that tick's physics steps.
        """
        if smile_check is not None and not head.smiling and (handoff_tick is None or frame >= handoff_tick) and smile_check(model, data_)[0]:
            head.set_smile(True)                                     # as the live episode did, on the tick the success check first passed
        if not verify:
            return
        get_state(model, data_, buf)
        if localizer_rec:
            tol = report["tolerance"]
            if tol["first_exact_hash_difference_tick"] is None and state_hash(buf) != int(rec["hashes"][frame]):
                tol["first_exact_hash_difference_tick"] = frame                       # information only: the limit is the tolerance
            if st["mismatch"] is None and frame in rec["checkpoints"]:
                diffs = tolerance_differences(tol_index, buf[1:1 + model.nq], rec["checkpoints"][frame][1:1 + model.nq])
                _keep_max(tol, diffs)
                bad = tolerance_violations(diffs)
                if bad:
                    st["mismatch"] = {"tick": frame, "sim_time": data_.time, "differs": [f"at checkpoint tick {frame}: " + b for b in bad]}
                    st["stop"] = True
            return
        if st["mismatch"] is None and state_hash(buf) != int(rec["hashes"][frame]):
            st["mismatch"] = {"tick": frame, "sim_time": data_.time}
            if frame in rec["checkpoints"]:
                st["mismatch"]["differs"] = describe_state_diff(model, buf, rec["checkpoints"][frame])
                st["stop"] = True
            else:
                st["pending"] = True
        elif st["pending"] and frame in rec["checkpoints"]:
            st["mismatch"]["differs"] = [f"at checkpoint tick {frame}: " + s for s in describe_state_diff(model, buf, rec["checkpoints"][frame])]
            st["stop"] = True

    cfg = {**meta["loop_cfg"], "cameras": False, "inset_cameras": False, "record_run": None, "mode": "teleop", "auto_source": None, "on_tick": None, "held": None, "tick_ref": None,
           "bench_frames": 0, "bench_log": None, "hotkeys": {}, "routes": {},
           "replay": {"ctrl": rec["ctrl"], "basevel": rec["basevel"], "gripforce": rec["gripforce"], "heldmass": rec["heldmass"], "n_ticks": n_ticks, "on_start": on_start, "on_step": on_step,
                      "on_tick_end": on_tick_end, "stop": lambda: st["stop"]}}
    cfg["claimed_ids"] = list(cfg.get("claimed_ids") or ())
    restore_localizer = None
    if localizer_rec:                                    # the rebuilt localizer, registered for this replay only (the settle reads it, as the live run did)
        restore_localizer = (base_pose_source.setting(), base_pose_source.swap(make_localizer_runtime(model, data, seed=meta.get("localizer_seed"))))
        base_pose_source.set_setting(base_pose_source.LOCALIZER)
    try:
        result = run_loop(model, data, {}, cfg, viewer=None)
    finally:
        if restore_localizer is not None:
            base_pose_source.swap(restore_localizer[1])
            base_pose_source.set_setting(restore_localizer[0])
        for w in writers.values():
            w.release()
        if frames_csv is not None:
            frames_csv.close()
        if gl_keepalive is not None:
            try:
                gl_keepalive.free()
            except Exception:
                pass

    report["ticks"] = result["frames"]
    report["mismatch"] = st["mismatch"]
    report["frames_rendered"] = st["frames"]
    report["ok"] = (st["mismatch"] is None and result["frames"] == n_ticks) if verify else None
    report["wall_seconds"] = time.perf_counter() - wall0
    report["handoff_tick"] = handoff_tick
    if writers:
        report["video_bytes"] = {k: (sum(f.stat().st_size for f in Path(v).glob("*.png")) if Path(v).is_dir() else Path(v).stat().st_size)
                                 for k, v in report["videos"].items() if Path(v).exists()}
    if video != "none":
        (out / (f"{name}_report.json" if video == "viewer" else "replay_report.json")).write_text(json.dumps(jsonable(report), indent=1))
    if not quiet:
        if verify:
            print(("VERIFIED: " + f"{report['ticks']} ticks ({report['ticks'] / meta['source_hz']:.1f} s sim), " + ("every checked state within the localizer replay tolerance (NAV-30)" if localizer_rec else "every state bit-identical to the live run"))
                  if report["ok"] else f"MISMATCH: {report['mismatch']}")
        for w in report["warnings"]:
            print("warning:", w)
        if writers:
            print(f"{video}: rendered {st['frames']} frames per camera at {hz:g} Hz: " + ", ".join(f"{k} {v / 1e6:.1f} MB" for k, v in report["video_bytes"].items())
                  + f"  ({report['wall_seconds']:.0f} s wall)")
    return report
