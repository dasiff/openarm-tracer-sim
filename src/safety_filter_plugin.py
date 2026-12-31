"""The safety filter plug-in for the control loop (design plan section 16, Stage 4 build; decision rows SF-59 to SF-64).

This glue lives OUTSIDE src/safety_filter/ because it reads the simulator (joint state), which the package must never do.
The filter itself never reads world data from the simulator: object poses and labels come from the world model stand-in
(src/mpvi_modules.make_sim_world_model, wrapped by safety_filter.world.WorldModelAdapter), fixtures from the lab map file.

Modes (cfg SAFETY_FILTER_PLUGIN_CFG["mode"], runner flag --safety-filter):
    off    nothing: no import of the filter, no call, no recording (the loop does not even build the plug-in).
    shadow the filter is called and recorded; the robot gets the RAW command; the "last safe command" the filter compares
           against is the command actually sent (the raw one).
    on     the robot gets the filtered command; the last safe command is the command actually sent.
When the filter returns HOLD (no safe pose found) the swappable hold policy hold_policy(last_sent, status, history) -> (2, 7)
command is asked (in shadow too, for the record) and its answer is the filtered command. Default: repeat_last_safe.

The plug-in works on (2, 7) arrays (left arm, right arm, rad). A command that names only one arm gets the last sent command
for the other arm, and only the named arm goes back into the command.
"""

import json
from src.safety_filter.geometry import FALLBACKS                  # Part 1 (task aa62)
import os
import time
import zipfile
from collections import deque
from pathlib import Path

import numpy as np

MODES = ("off", "shadow", "on")
SIDES = ("left", "right")


def repeat_last_safe(last_sent, status, history):
    """The default hold policy: send the last command that was actually sent again."""
    return np.array(last_sent, dtype=float)


HOLD_POLICIES = {"repeat_last_safe": repeat_last_safe}


class SafetyFilterPlugin:
    def __init__(self, mode, filter_step, inputs_fn, hold_policy=repeat_last_safe, run_name="run", out_dir=None,
                 history_len=300, flush_every=3000, max_minutes=None, max_ticks=None, hold_stop_s=None, clock=time.perf_counter,
                 braking=None, obstacle_fn=None, step_limit_rad=None, tick_s=None, from_measured=False):
        """mode: "off" | "shadow" | "on" (anything else raises ValueError).
        step_limit_rad (M940): the most a joint may move in one tick, rad (the command bridge's speed limit per tick; see presend_step_limit_rad). With it, in
        mode "on", the command the filter checks is last sent + the source's command clipped to +-step_limit_rad per joint, so the step the filter checks is
        the step the arm can take. The limit is per tick: a call that comes after k ticks (a source that commands below the tick rate) gets k times it.
        None: the source's command goes to the filter as it is (the old behaviour). tick_s (s): the loop's tick length, to count the ticks between calls.
        from_measured (M1091): True (mode "on" only) = every call starts from the arm's measured joint angles in the state instead of the last command sent (last_sent is set to them at the start of the call), so the candidate, the filter, the braking layer and a hold all start from where the arm is. step_limit_rad is then the whole lead over the measured angles that the command may have, in rad (make_sim_plugin passes filter_from_measured_lead_rad), and it is NOT multiplied by the ticks since the previous call. False: last_sent is the last command sent (the old behaviour).
        filter_step(raw, last, state, world_objects, held) -> (filtered, status): the filter's entry function (Resolver.step).
        inputs_fn(holding) -> (state, world_objects, held): builds the filter inputs for this call; holding is {side: bool}.
        hold_policy(last_sent, status, history) -> (2, 7) command. history: list of the recent ticks' dicts (raw, sent, status, reason).
        out_dir: folder of the recording <run_name>.npz (None: no file, the records stay in memory).
        braking: a BrakingLayer (src/safety_filter/braking.py) or None. With it, every command goes through the layer (hand speed cap, S-curve,
        look-ahead with obstacle_fn) and a HOLD (or an error inside the filter) is a smooth stop along the S-curve; hold_policy is then not used."""
        if mode not in MODES:
            raise ValueError(f"safety filter mode must be one of {MODES}, not {mode!r}")
        self.mode, self.filter_step, self.inputs_fn, self.hold_policy = mode, filter_step, inputs_fn, hold_policy
        self.braking, self.obstacle_fn = braking, obstacle_fn
        self._override = False        # braking asked the loop to override the command bridge (the look-ahead failed)
        self.override_log = []        # (sim time s, text) of every override
        self.run_name, self.out_dir, self.flush_every, self.clock = run_name, out_dir, int(flush_every), clock
        self.max_minutes, self.max_ticks, self.hold_stop_s = max_minutes, max_ticks, hold_stop_s
        self._hold_t0, self.stop_reason = None, None     # start (sim s) of the current run of held ticks; why limit_reached() said yes
        self.last_sent = None
        self.step_limit_rad = None if step_limit_rad is None else float(step_limit_rad)
        self.from_measured = bool(from_measured)
        self.tick_s, self._t_filter_prev = (None if tick_s is None else float(tick_s)), None
        self._ctrl_prev, self._exec_max = None, float("nan")      # M940: the arm's last per-tick target, and the largest per-tick change since the last call
        self.history = deque(maxlen=int(history_len))
        self.rec = {k: [] for k in ("t", "raw", "filtered", "sent", "status", "reason", "filter_time", "braking_time", "rounds", "worst_gap",
                                    "worst_shortfall", "fraction", "worst_pair", "methods", "pairs_pushed", "pairs_skipped",
                                    "pairs_shortened", "solver_calls", "sweep_log", "q_meas", "base", "pedestal", "fingers", "held_ends",
                                    "brake_stop", "brake_limit", "brake_gap", "brake_room", "brake_sd", "brake_speed", "brake_pair", "brake_override",
                                    "brake_sgap", "held_name", "held_identity",
                                    "checked_gap", "checked_pair", "branch_side", "branch_joint", "branch_jump",
                                    "checked_step", "exec_step",
                                    "worst_link", "worst_object", "worst_margin", "worst_sd")}     # Part 1 (task aa62 follow-up): recording only; M940: checked_step and exec_step (rad, see process and note_ctrl); M941: the event fields of the worst pair (link = robot shape, object = world object, margin and sd in m; one row per filter call, the events are the rows whose status is not PASS)
        self.n_calls, self._t0 = 0, clock()
        self.ctx = {"t": 0.0, "manip_started": False}   # read by the extra-objects test hook
        if self.out_dir is not None and self.mode != "off" and self._parts_path().exists():   # M394: a parts file left by an earlier run with this name is not part of this one
            self._parts_path().unlink()

    # ------------------------------------------------------------------
    def process(self, arm_targets, holding, current_targets, t=0.0, manip=False, held_names=None, target_objects=None, exempt_context=None):
        """One command. arm_targets: {side: 7 joint targets} (the raw command). holding: {side: bool}. current_targets:
        {side: 7 targets} the robot holds now (used only at the first call). t: sim time (s).
        Returns the arm targets to give the robot, same form as arm_targets ({side: list of 7}); in off mode the same object."""
        if self.mode == "off":
            return arm_targets
        self.ctx["t"] = float(t)
        FALLBACKS.now = float(t)                        # Part 1 (task aa62): the time stamped on any cylinder fallback logged in this call
        self.ctx["held_names"] = held_names or {}       # {side: object name}: what the policy command says each hand holds (Part 2)
        self.ctx["target_objects"] = target_objects or {}   # task 4d5f item 1 (M384): {side: object name} the hand's target object while its skill has it (the hand is exempt from it)
        self.ctx["exempt_context"] = exempt_context or {}   # M1068: {side: {object, primitive, destination}} the pick or place the hand is in (from the plan step); the surface exemption reads it
        if manip:
            self.ctx["manip_started"] = True        # sticky: the manipulation source has commanded the arms (test hook: made-up objects can join the world then)
        state, world_objects, held = self.inputs_fn(holding)
        if self.from_measured and self.mode == "on":    # M1091: start from where the arm is, not from the last command sent
            self.last_sent = np.array([state.q_left, state.q_right], dtype=float)
        if self.last_sent is None:
            self.last_sent = np.array([current_targets[s] for s in SIDES], dtype=float)
        raw = self.last_sent.copy()
        for i, s in enumerate(SIDES):
            if s in arm_targets:
                raw[i] = np.asarray(arm_targets[s], dtype=float)
        source_raw = raw                                # what the source commanded (recorded as raw)
        final = None                                    # M940 fix (2026-12-20): the source's command, when the candidate is clipped (the braking stop cap counts the distance to it)
        if self.step_limit_rad is not None and self.mode == "on":      # M940: the step the filter checks is the step the arm can take (the bridge's per-tick limit)
            ticks = self._ticks_since_last_call(t)                      # always called, so the tick bookkeeping is the same with or without the switch
            lim = self.step_limit_rad * (1 if self.from_measured else ticks)    # M1091/M1093: with from_measured the limit is a whole lead over the measured pose, not a step per tick
            raw = self.last_sent + np.clip(raw - self.last_sent, -lim, lim)
            final = source_raw
        checked_step = float(np.max(np.abs(raw - self.last_sent)))     # M940 recording: the largest joint change of the candidate against the last sent command (rad)
        exec_step = self._exec_max                       # M940 recording: the largest per-tick arm change since the last call (rad; nan if no tick was noted)
        self._exec_max = float("nan")
        t0 = self.clock()
        try:
            filtered, status = self.filter_step(raw, self.last_sent, state, world_objects, held)
        except Exception as exc:                        # an error inside the filter is a HOLD trigger too: with braking it stops smoothly
            if self.braking is None:
                raise
            from src.safety_filter.resolver import FilterStatus
            self._n_errors = getattr(self, "_n_errors", 0) + 1
            if self._n_errors == 1 or self._n_errors % 150 == 0:     # the first one, then about once a second at 150 Hz
                print(f"[safety filter] ERROR in the filter (error {self._n_errors}), braking: {type(exc).__name__}: {exc}")
            filtered, status = self.last_sent.copy(), FilterStatus(status="HOLD", hold_reason="FILTER_ERROR")
        dt_filter = self.clock() - t0
        dt_braking = 0.0                                # Phase L fix 1 (SF-99): the braking layer's time this tick (0 without it)
        filtered = np.asarray(filtered, dtype=float)
        if self.braking is not None:
            if hasattr(self.obstacle_fn, "bind"):
                self.obstacle_fn.bind(world_objects, held)               # this tick's world and held object for the look-ahead
            prev_t = getattr(self, "_t_braking", None)
            call_dt = None if prev_t is None else float(t) - prev_t      # the time since the last filter call (a gap restarts the arm's speed history)
            self._t_braking = float(t)
            tb0 = self.clock()
            zl = self.ctx.get("zone_speed_limit") if self.mode == "on" else None     # M1068: the speed limit of an exempt surface's danger zone (set by inputs_fn)
            zdf = self.ctx.get("zone_displacement_fn") if self.mode == "on" else None     # M1101: how far the fastest zone part moves for a joint change (set by make_sim_plugin)
            filtered, binfo = self.braking.process(self.last_sent, filtered, state, self.obstacle_fn, hold=(status.status == "HOLD"), call_dt=call_dt,
                                                   final=final, zone_speed_limit=zl, zone_displacement_fn=zdf)
            dt_braking = self.clock() - tb0
            self.ctx["braking"] = binfo
            la = binfo["lookahead"]
            nan2 = lambda key: [float(x[key]) if x is not None else float("nan") for x in la]   # noqa: E731
            r = self.rec
            r["brake_stop"].append(np.asarray(binfo["stop"], float)); r["brake_override"].append(np.asarray(binfo["override"], float))
            r["brake_limit"].append(np.array([float(v) for v in (binfo["limit"] if binfo["limit"] is not None else [np.inf, np.inf])]))
            r["brake_gap"].append(np.array(nan2("gap"))); r["brake_room"].append(np.array(nan2("room"))); r["brake_sd"].append(np.array(nan2("stop_dist")))
            r["brake_speed"].append(np.asarray(binfo["speed"], float))
            hn = self.ctx.get("held_names") or {}
            r["held_name"].append(",".join(str(hn.get(s_, "")) for s_ in SIDES))     # Phase C step 7: the object name the command gave, per side ("" = none)
            hi = self.ctx.get("held_identity") or {}
            r["held_identity"].append(",".join(str(hi.get(s_) or "") for s_ in SIDES))   # Phase S (SF-113): the identity of what each hand holds: command, pads, detector, unidentified ("" = none)
            r["brake_sgap"].append(np.array([float(x["surface_gap"]) if x is not None else float("nan") for x in la]))   # gap of the nearest held-vs-allowed-contact pair
            r["brake_pair"].append(",".join((x["pair"] if x is not None else "-") for x in la))
            if binfo.get("override") is not None and np.any(binfo["override"]):
                self._override = True
                self.override_log.append((float(t), "; ".join(self.braking.errors[-2:])))
        elif status.status == "HOLD":
            filtered = np.asarray(self.hold_policy(self.last_sent.copy(), status, list(self.history)), dtype=float)
        sent = raw if self.mode == "shadow" else filtered
        self._record(t, source_raw, filtered, sent, status, dt_filter, state, dt_braking, checked_step=checked_step, exec_step=exec_step,
                     world_ids=frozenset(getattr(o, "id", "") for o in world_objects))
        self.history.append({"raw": raw, "sent": sent.copy(), "status": status.status, "reason": status.hold_reason})
        if status.status != "PASS" and np.allclose(sent, self.last_sent, atol=1e-9):      # held: not PASS and the command sent did not change
            self._hold_t0 = float(t) if self._hold_t0 is None else self._hold_t0
        else:
            self._hold_t0 = None
        self.last_sent = sent.copy()
        self.n_calls += 1
        if self.out_dir is not None and self.flush_every > 0 and self.n_calls % self.flush_every == 0:
            self.flush()                                  # M394: append the rows since the last flush to the run's parts file, then clear them from memory
        out = {s: [float(v) for v in sent[i]] for i, s in enumerate(SIDES) if s in arm_targets}
        return out

    def _ticks_since_last_call(self, t):
        """M940: the ticks since the previous filter call (1 for the first call, or when the tick length is not given). Between two calls the arm
        moves at most the step limit per tick, so the candidate of a call may move that much for each tick since the previous call."""
        prev, self._t_filter_prev = self._t_filter_prev, float(t)
        if prev is None or self.tick_s is None:
            return 1
        return max(1, int(round((float(t) - prev) / self.tick_s)))

    def note_ctrl(self, arm_ctrl):
        """M940 recording, called by the loop every tick after the bridge: the arm's 14 position targets as applied this tick (the last physics step's
        ctrl of the arm actuators, after the sag trim, the bridge and the elbow guard). Keeps the largest per-tick change since the last process() call,
        which process() records as exec_step. Changes nothing the arm receives."""
        v = np.asarray(arm_ctrl, dtype=float)
        if self._ctrl_prev is not None:
            step = float(np.max(np.abs(v - self._ctrl_prev)))
            self._exec_max = step if np.isnan(self._exec_max) else max(self._exec_max, step)
        self._ctrl_prev = v.copy()

    def take_override(self):
        """True once after braking asked to override the command bridge (the loop then jumps the bridge's command to the stop target)."""
        r, self._override = self._override, False
        return r

    def limit_reached(self):
        """True when max_ticks filter calls or max_minutes of wall-clock time are used up (the loop then stops cleanly)."""
        if self.mode == "off":
            return False
        if self.max_ticks is not None and self.n_calls >= self.max_ticks:
            self.stop_reason = "max_ticks"
            return True
        if self.hold_stop_s is not None and self._hold_t0 is not None and self.ctx["t"] - self._hold_t0 >= self.hold_stop_s:
            self.stop_reason = f"held for {self.hold_stop_s} s"
            return True
        if self.max_minutes is not None and (self.clock() - self._t0) / 60.0 >= self.max_minutes:
            self.stop_reason = "max_minutes"
            return True
        return False

    # ------------------------------------------------------------------
    def _record(self, t, raw, filtered, sent, st, dt_filter, state=None, dt_braking=0.0, checked_step=float("nan"), exec_step=float("nan"), world_ids=frozenset()):
        r = self.rec
        r["checked_step"].append(float(checked_step)); r["exec_step"].append(float(exec_step))   # M940: rad; the step checked (candidate - last sent) and the step executed since the last call
        ids = tuple(st.worst_pair) if st.worst_pair else ()     # M941: the worst pair split into its world object and its robot link (text; "" if none)
        r["worst_object"].append("|".join(i for i in ids if i in world_ids)); r["worst_link"].append("|".join(i for i in ids if i not in world_ids))
        r["worst_margin"].append(float(getattr(st, "worst_margin", float("nan")))); r["worst_sd"].append(float(getattr(st, "worst_sd", float("nan"))))
        if state is not None and hasattr(state, "q_left"):      # the measured robot state at this call (for gaps of the REAL arm afterwards)
            r["q_meas"].append(np.array([state.q_left, state.q_right], dtype=float))
            r["base"].append(np.array(list(state.base_xyz) + list(state.base_quat), dtype=float))
            r["pedestal"].append(float(state.pedestal_m))
            r["fingers"].append(np.array([state.finger_left, state.finger_right], dtype=float))
            r["held_ends"].append(np.array(self.ctx.get("held_ends", np.full((2, 3, 3), np.nan)), dtype=float))   # per side: a, b, then (r, 0, 0)
        r["t"].append(float(t)); r["raw"].append(raw.copy()); r["filtered"].append(filtered.copy()); r["sent"].append(sent.copy())
        r["status"].append(st.status); r["reason"].append(st.hold_reason or ""); r["filter_time"].append(dt_filter); r["braking_time"].append(dt_braking)
        r["rounds"].append(st.rounds); r["worst_gap"].append(st.worst_gap); r["worst_shortfall"].append(st.worst_shortfall)
        r["fraction"].append(st.fraction); r["worst_pair"].append("|".join(st.worst_pair) if st.worst_pair else "")
        r["checked_gap"].append(st.checked_gap); r["checked_pair"].append("|".join(st.checked_pair) if st.checked_pair else "")
        r["branch_side"].append(st.branch_side); r["branch_joint"].append(st.branch_joint); r["branch_jump"].append(st.branch_jump)
        r["methods"].append(",".join(st.methods)); r["pairs_pushed"].append(st.pairs_pushed)
        r["pairs_skipped"].append(st.pairs_skipped); r["pairs_shortened"].append(st.pairs_shortened); r["solver_calls"].append(st.solver_calls)
        r["sweep_log"].append(";".join(f"{n}:{name}:{s * 1000:.3f}" for n, name, s in getattr(st, "sweep_log", [])))   # recording only: sweeps done, worst pair, shortfall in mm, before each sweep and after the last

    def arrays(self):
        """The whole recording as arrays (raw, filtered, sent: [tick, arm, joint]; filter_time in s; text fields as strings): the rows on disk in the
        run's parts file (M394) followed by the rows still in memory. Reading it assembles every row in memory; the run itself never does."""
        out = {}
        if getattr(self, "_saved", None) is not None and self._saved.exists():     # after save(): the finished file has the whole record
            with np.load(self._saved) as z:
                return {k: z[k] for k in z.files if k != "meta"}
        entries = self._parts_index()
        for k, v in self.rec.items():
            chunks = [self._part_array(e) for e in entries if e[0] == k] + ([np.array(v)] if v else [])
            if not chunks:
                out[k] = np.zeros((0, 2, 7) if k in ("raw", "filtered", "sent", "q_meas") else (0,))
            else:
                dt = np.result_type(*[c.dtype for c in chunks])
                out[k] = np.concatenate([c.astype(dt, copy=False) for c in chunks])
        return out

    # ------------------------------------------------------------------
    # The recording on disk (M394, 2026-12-03): rows go to <run>.parts in chunks at each flush, and the memory is cleared after each chunk; save()
    # writes <run>.npz with the same keys, dtypes and shapes as before, one key and one chunk at a time.
    def _parts_path(self):
        return Path(self.out_dir) / f"{self.run_name}.parts"

    def flush(self):
        """Appends the rows recorded since the last flush to the parts file, one record per key (a JSON header with the key, dtype and shape, then the raw
        bytes), and clears those rows from memory. Does nothing without an out_dir (the rows then stay in memory, as before)."""
        if self.out_dir is None or self.mode == "off":
            return None
        Path(self.out_dir).mkdir(parents=True, exist_ok=True)
        with open(self._parts_path(), "ab") as f:
            for k, v in self.rec.items():
                if not v:
                    continue
                arr = np.array(v)
                head = json.dumps({"key": k, "dtype": arr.dtype.str, "shape": list(arr.shape)}).encode()
                f.write(len(head).to_bytes(8, "little"))
                f.write(head)
                f.write(arr.tobytes())
                v.clear()
        return None

    def _parts_index(self):
        """[(key, dtype, shape, byte offset of the data, byte count)] for every record in the parts file (empty if there is none)."""
        path = self._parts_path() if self.out_dir is not None else None
        if path is None or not path.exists():
            return []
        out = []
        with open(path, "rb") as f:
            while True:
                hl = f.read(8)
                if not hl:
                    break
                head = json.loads(f.read(int.from_bytes(hl, "little")).decode())
                dt, shape = np.dtype(head["dtype"]), tuple(head["shape"])
                nbytes = int(np.prod(shape)) * dt.itemsize
                out.append((head["key"], dt, shape, f.tell(), nbytes))
                f.seek(nbytes, 1)
        return out

    def _part_array(self, entry):
        """One record of the parts file as an array."""
        _, dt, shape, off, nbytes = entry
        with open(self._parts_path(), "rb") as f:
            f.seek(off)
            return np.frombuffer(f.read(nbytes), dtype=dt).reshape(shape)

    def save(self):
        """Finishes the recording: flushes the rows still in memory, writes data/safety_filter/plugin_runs/<run name>.npz (same keys, dtypes and shapes
        as before M394; streamed one key and one chunk at a time; a temporary file, then rename) and removes the parts file."""
        if self.out_dir is None or self.mode == "off":
            return None
        if getattr(self, "_saved", None) is not None and not self.rec["t"] and not self._parts_path().exists():
            return self._saved                           # already finished and nothing recorded since: a second close returns the file
        self.flush()
        d = Path(self.out_dir)
        d.mkdir(parents=True, exist_ok=True)
        final, tmp = d / f"{self.run_name}.npz", d / f"{self.run_name}.tmp.npz"
        meta = json.dumps({"mode": self.mode, "run_name": self.run_name, "n_calls": self.n_calls,
                           "saved": time.strftime("%Y-%m-%d %H:%M:%S"), "joint_order": "[tick, arm (left, right), joint 1-7]",
                           "held_events": self.ctx.get("held_events", [])})
        entries = self._parts_index()
        with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_STORED, allowZip64=True) as zf:
            with zf.open("meta.npy", "w", force_zip64=True) as f:
                np.lib.format.write_array(f, np.array(meta))
            for k in self.rec:
                mine = [e for e in entries if e[0] == k]
                with zf.open(k + ".npy", "w", force_zip64=True) as f:
                    if not mine:
                        np.lib.format.write_array(f, np.zeros((0, 2, 7) if k in ("raw", "filtered", "sent", "q_meas") else (0,)))
                        continue
                    dt = np.result_type(*[e[1] for e in mine])
                    trailing = mine[0][2][1:]
                    total = sum(e[2][0] for e in mine)
                    np.lib.format.write_array_header_1_0(f, {"descr": np.lib.format.dtype_to_descr(dt), "fortran_order": False, "shape": (total,) + trailing})
                    for e in mine:
                        f.write(self._part_array(e).astype(dt, copy=False).tobytes())
        tmp.replace(final)
        self._saved = final
        if self._parts_path().exists():
            os.remove(self._parts_path())
        # Phase F diagnostics: per pair, the ticks in which the scheduler looked at it (awake and checked); written next to the recording
        sleep = getattr(getattr(getattr(self.filter_step, "__self__", None), "statics", None), "sleep", None)
        if sleep is not None and getattr(sleep, "looked_ticks", 0):
            looks = {"|".join(k): v for k, v in sorted(sleep.looked.items())}
            (d / f"{self.run_name}.looks.json").write_text(json.dumps({"calls": sleep.looked_ticks, "looked": looks}, indent=1), encoding="utf-8")
        ex = self.ctx.get("surface_exemption")
        if ex is not None:                                  # M1068: the exemption's events, stack tables, smallest gaps and zone speeds, next to the recording
            (d / f"{self.run_name}.exempt.json").write_text(json.dumps(ex.report(), indent=1, default=float), encoding="utf-8")
        return final

    def close(self):
        return self.save()


def presend_step_limit_rad(bcfg, pcfg, source_hz, replay=None):
    """M940: the per-tick joint step limit (rad) that the filter's candidate is clipped to before the filter sees it, or None (switch off, or no bridge).
    The limit is the command bridge's own speed limit (max_joint_velocity_rad_s, rad/s, the same number the bridge applies) divided by the loop's tick rate
    (source_hz, 1/s), so 0.5 / 150 = 3.33 mrad per tick (process() multiplies it by the ticks since the previous call). The bridge updates every 3rd tick and moves at most max_joint_velocity_rad_s / rate_hz (0.01 rad)
    per update, so three ticks of this step stay inside the bridge's limit. Off without the bridge or in a replay, as the resolver's speed bound is (SF-72)."""
    if not pcfg.get("presend_step_limit", False) or not bcfg["enabled"] or replay is not None:
        return None
    return float(bcfg["max_joint_velocity_rad_s"]) / float(source_hz)


def make_sim_plugin(model, data, cfg, loop_handles):
    """Builds the plug-in for a simulator run (the loop calls this only when the mode is not off).
    loop_handles: {"fing_qadr": {side: qpos address of the finger joint}}. Reads from the simulator: joint state only."""
    from src import task_config as tc
    from src.world_model import make_sim_world_model
    from src import robot_sensors as rs                             # the no-peeking rule, door 1: the sensed joints
    from src.safety_filter import config as sfcfg
    from src.safety_filter.arm_conversion import make_solver
    from src.safety_filter.resolver import Resolver
    from src.safety_filter.robot_model import shared_robot_only_model
    from src.safety_filter.shapes import RobotShapes, RobotState
    from src.safety_filter.touch import HeldTracker
    from src.safety_filter.world import LabMapSource, WorldModelAdapter, WorldView

    root = Path(__file__).resolve().parent.parent
    pcfg = {**tc.SAFETY_FILTER_PLUGIN_CFG, **{k: v for k, v in (cfg.get("safety_filter_cfg") or {}).items()}}
    robot_model = shared_robot_only_model()                      # M393: one compiled model per process, shared with the braking feed's shapes below
    shapes = RobotShapes(robot_model, root / sfcfg.SHAPES_FILE)
    bcfg = {**tc.COMMAND_BRIDGE_CFG, **(cfg.get("command_bridge") or {})}       # the loop's own merge (src/control_loop.py): the command bridge limit the arms obey
    speed = float(bcfg["max_joint_velocity_rad_s"]) if bcfg["enabled"] and cfg.get("replay") is None else None   # no bridge, no speed bound: the pair sleep stays off (SF-72)
    resolver = Resolver(shapes, 1.0 / float(cfg["source_hz"]), make_solver(), joint_speed_rad_s=speed)
    try:
        world_model = make_sim_world_model(model, data)             # the stand-in the pick and place uses (ground truth objects)
    except KeyError as e:                                           # a scene without the task beaker (e.g. the manual bench scene): no objects, said out loud
        from src.world_model import BaseTruthSource, WorldModel
        print(f"[safety filter] world model stand-in needs the task beaker, not in this scene ({str(e)[:60]}): the filter sees fixtures only")
        world_model = WorldModel([BaseTruthSource(model, data)])     # the base pose the same way the full world gets it (every refresh; STAND-IN until the localizer)
    adapter = WorldModelAdapter(world_model)
    lab = LabMapSource(root / sfcfg.LAB_MAP_FILE)

    class _Source:
        state = None

        def objects(self):
            extra = cfg.get("safety_filter_extra_objects")         # test hook (SF-59): made-up objects for the world list, or fn(state) -> list
            return lab.objects() + adapter.objects() + (list(extra(self.state, plugin_ctx()) if callable(extra) else extra) if extra else [])

    source = _Source()
    view = WorldView(source)
    plugin_ref = []                                                 # filled below: the plug-in, so the test hook can read its ctx
    plugin_ctx = lambda: plugin_ref[0].ctx if plugin_ref else {"t": 0.0, "manip_started": False}  # noqa: E731
    tracker = HeldTracker(view)
    exemption = None
    if pcfg.get("surface_exemption", False):                         # M1068 (David Dec 28): the surface exemption of a pick or place
        from src.safety_filter.surface_exemption import SurfaceExemption
        fixed_ids = set(sfcfg.SURFACE_FILTER_IDS) | {f_.id for f_ in lab.objects()}

        def entry_fn(eid):
            """The world model's record of one id for the stack walk: what it rests on, its thickness and its sd. Never the simulator."""
            try:
                e = world_model.get(eid)
            except KeyError:
                return None
            pr = getattr(e, "properties", None) or {}
            return {"fixed": eid in fixed_ids or e.kind == "furniture", "supported_by": pr.get("supported_by"), "height": pr.get("height"),
                    "sd": float(getattr(e, "position_sd_m", 0.0))}
        # the zone speed: the slowest speed of the landing routine (the place DOWN's creep below the target) and of the slow moves (descent, move in, set-down): see the report
        speed = min(float(tc.PICK_PLACE_CFG["slow_speed_m_s"]), float(tc.PICK_PLACE_CFG["place_creep_m_s"]))
        exemption = SurfaceExemption(entry_fn, speed_m_s=speed, neighbours=bool(pcfg.get("uncertain_neighbours", False)))   # M1074 (David Dec 28): the uncertain-neighbour rule, on/off in SAFETY_FILTER_PLUGIN_CFG
    arm_q = {s: [int(model.jnt_qposadr[model.joint(f"openarm_{s}_joint{i}").id]) for i in range(1, 8)] for s in SIDES}
    fq = loop_handles["fing_qadr"]
    ped_q = loop_handles["ped_qadr"]

    def inputs_fn(holding):
        world_model.refresh(rs.clock(data))
        bp = world_model.base_pose()                        # the base pose from the world model (STAND-IN: sim truth until the localizer exists)
        state = RobotState(base_xyz=(bp.x, bp.y, bp.z), base_quat=tuple(bp.quat), pedestal_m=rs.joint_angle(data, ped_q),          # the sensed pedestal height
                           q_left=tuple(rs.joint_angles(data, arm_q["left"])), q_right=tuple(rs.joint_angles(data, arm_q["right"])),   # sensed arm joints
                           finger_left=rs.joint_angle(data, fq["left"]), finger_right=rs.joint_angle(data, fq["right"]))          # sensed finger travel
        source.state = state
        placed = shapes.place(state)
        for s in SIDES:
            pos, rot = shapes.hand_frame(s)
            tracker.update(s, bool(holding.get(s, False)), placed, pos, rot, name=(plugin_ctx().get("held_names") or {}).get(s))
        if plugin_ref:                                          # Phase S (SF-113): the episode annotation of the held objects (identity per side, events so far)
            plugin_ref[0].ctx["held_identity"] = {s_: tracker.identity_of(s_) for s_ in SIDES}
            plugin_ref[0].ctx["held_events"] = tracker.events
        he = np.full((2, 3, 3), np.nan)
        for i, s in enumerate(SIDES):
            hp = tracker.placed(s, *shapes.hand_frame(s))
            if hp is not None and hp.kind == "capsule":
                he[i, 0], he[i, 1], he[i, 2, 0] = hp.a, hp.b, hp.r
            elif hp is not None and hp.kind == "cylinder":     # Phase D fix 4: a held cylinder is recorded as its axis segment and radius (diagnostics only)
                ax = hp.rot[:, 2] * hp.half[2]
                he[i, 0], he[i, 1], he[i, 2, 0] = hp.centre - ax, hp.centre + ax, hp.r
        if plugin_ref:
            plugin_ref[0].ctx["held_ends"] = he
        held_placed = {s_: tracker.placed(s_, *shapes.hand_frame(s_)) for s_ in SIDES}
        import dataclasses
        tg = plugin_ctx().get("target_objects") or {}
        objs = []
        for o in view.objects():                                # task 4d5f item 1 (M384): the arm whose target this object is is exempt from it (palm, fingers, and the wrist link 7 by M864)
            ex = frozenset(s_ for s_, n_ in tg.items() if n_ == o.id)
            objs.append(dataclasses.replace(o, exempt_arms=ex) if ex != o.exempt_arms else o)
        if exemption is not None:                               # M1068: the surfaces of the stack of the object each hand picks or places are exempt for its wrist, hand and held object
            objs = exemption.update(float(plugin_ctx().get("t", 0.0)), plugin_ctx().get("exempt_context") or {}, objs, placed, held_placed)
            if plugin_ref:
                plugin_ref[0].ctx["zone_speed_limit"] = exemption.limit.copy()
                plugin_ref[0].ctx["surface_exemption"] = exemption
        return state, objs, tracker

    policy = pcfg["hold_policy"]
    braking, feed = None, None
    if policy == "braking":                                         # Part 2: HOLD is a smooth stop (the braking S-curve), repeat_last_safe is not used
        from src.safety_filter.braking import BrakingLayer, make_tool_fn
        from src.safety_filter.braking import ObstacleFeed
        feed_shapes = RobotShapes(robot_model, root / sfcfg.SHAPES_FILE)   # its own kinematics (its own MjData), the same read-only model
        braking = BrakingLayer(make_tool_fn(feed_shapes))
        feed = ObstacleFeed(feed_shapes)
        policy = repeat_last_safe                                   # only the constructor's default; the layer replaces it
    if isinstance(policy, str):
        if policy not in HOLD_POLICIES:
            raise ValueError(f"unknown hold policy {policy!r}; known: {sorted(HOLD_POLICIES)}")
        policy = HOLD_POLICIES[policy]
    run_name = cfg.get("safety_filter_run_name") or time.strftime("run_%Y%m%d_%H%M%S")
    from_measured = bool(pcfg.get("filter_from_measured", False)) and cfg["safety_filter_mode"] == "on"      # M1091
    step_limit = float(pcfg["filter_from_measured_lead_rad"]) if from_measured else presend_step_limit_rad(bcfg, pcfg, cfg["source_hz"], cfg.get("replay"))   # M1091/M1093: with the switch the clip is the lead setting (whole lead over the measured pose); otherwise the old step limit (M940), unchanged
    plugin = SafetyFilterPlugin(cfg["safety_filter_mode"], resolver.step, inputs_fn, policy, run_name=run_name,
                              out_dir=root / pcfg["out_dir"], history_len=pcfg["history_len"], flush_every=pcfg["flush_every"],
                              max_minutes=cfg.get("safety_filter_max_minutes", pcfg["max_minutes"]),
                              max_ticks=cfg.get("safety_filter_max_ticks", pcfg["max_ticks"]),
                              hold_stop_s=cfg.get("safety_filter_hold_stop_s", pcfg["hold_stop_s"]), braking=braking,
                              obstacle_fn=feed if braking is not None else None,
                              step_limit_rad=step_limit, from_measured=from_measured, tick_s=1.0 / float(cfg["source_hz"]))
    plugin_ref.append(plugin)
    if exemption is not None and braking is not None:
        import dataclasses as _dataclasses
        from src.safety_filter.surface_exemption import shape_points

        def zone_displacement(i, q_from, q_to, state):
            """Metres the fastest exempt zone part of arm i moves for a joint change.

            Row M1101. Fingers stay as sensed (finger closing is not counted). 0 when no exempt part is inside a danger zone.
            """
            side = SIDES[i]
            part_ids = exemption.limit_parts[side]
            if not part_ids:
                return 0.0

            def part_points(q):
                arms = {"q_left": tuple(q) if i == 0 else state.q_left, "q_right": tuple(q) if i == 1 else state.q_right}
                placed = feed_shapes.place(_dataclasses.replace(state, **arms))      # the fingers stay as sensed: finger closing is not counted
                points = {s.id: shape_points(s) for s in placed if s.arm == side and s.id in part_ids}
                if "held" in part_ids:
                    held = tracker.placed(side, *feed_shapes.hand_frame(side))
                    if held is not None:
                        points["held"] = shape_points(held)
                return points

            before, after = part_points(q_from), part_points(q_to)
            return max((float(np.linalg.norm(b - a)) for part_id in before if part_id in after for a, b in zip(before[part_id], after[part_id])), default=0.0)

        plugin.ctx["zone_displacement_fn"] = zone_displacement
    return plugin
