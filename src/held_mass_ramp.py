"""The held-object mass ramp (decisions-log M217): the mass the gravity feedforward compensates, moved in and out smoothly.

Skills only set a target (set_target). A target ramp moves the mass from its value when the ramp started to the target over
PICK_PLACE_CFG["held_mass_ramp_s"] seconds, along the minimum-jerk curve (src/rate_limit.min_jerk, the same helper as the move timing), advanced from simulation time
(data.time). A new target while a ramp runs restarts from the current mass and ramps over the full duration; one line is printed (M219).

The mass is only ever changed here. (The rate mode that M236 added for the old lift-off weighing was removed on 2026-12-02, item 2 of the Dec 2 cleanup.)

State: one flat dict per arm side, keyed by side (and by the model, as src/gravity_ff.py does), with no class:
    start   mass (kg) when this ramp began
    target  mass (kg) the ramp goes to
    t0      simulation time (s) when this ramp began
    dur     duration (s) of a target ramp
    now     mass (kg) at the last read (the recorder reads it)
    changing  True while the held load is changing (the sag correction's freeze, decisions-log M226): set by a ramp to 0 from a held mass;
            cleared by end_load_change. The freeze check reads it once no ramp is running.
"""

from src.rate_limit import min_jerk
from src.task_config import PICK_PLACE_CFG

RAMP = {}                                                   # {id(model): {side: flat dict}}
REPLAY = {}                                                 # {id(model): {side: kg}}: the mass recorded for the tick a replay is running (src/replay.py); empty in live runs


def _record(model, side):
    """The flat dict of one side, or None when no ramp has been set."""
    return RAMP.get(id(model), {}).get(side)


def clear_records():
    """2026-12-02 (Part 3, DECIDED): forgets every held-mass ramp record. The records are keyed by id(model), and an id can be reused by a later model
    in the same process, so each episode clears them at its start (src/episode_runner.run_episode) and no episode reads a record from an earlier one."""
    RAMP.clear()


def set_replay_mass(model, side, mass_kg):
    """Replay only: the mass (kg) recorded for the tick being replayed, which mass_at returns for this side until it is set again (None removes it).
    The recorded value goes through the same read (mass_at) a live run uses, so the gravity term is the same in both."""
    d = REPLAY.setdefault(id(model), {})
    if mass_kg is None:
        d.pop(side, None)
    else:
        d[side] = float(mass_kg)


def mass_at(model, side, t):
    """Reads the mass (kg) of one side at simulation time t (s); 0.0 when no ramp has been set. Also stores it as the record's `now`.
    In a replay the mass recorded for the tick is returned (set_replay_mass)."""
    fed = REPLAY.get(id(model), {}).get(side)
    rec = _record(model, side)
    if fed is not None:
        if rec is not None:
            rec["now"] = float(fed)
        return float(fed)
    if rec is None:
        return 0.0
    u = (t - rec["t0"]) / rec["dur"]
    m = rec["start"] + (rec["target"] - rec["start"]) * min_jerk(u)
    rec["now"] = float(m)
    return float(m)


def finished(model, side, t):
    """True when the target ramp of one side has reached its target at simulation time t (or there is none, or it starts and ends at the same mass).

    """
    rec = _record(model, side)
    if rec is None:
        return True
    return t - rec["t0"] >= rec["dur"] or rec["start"] == rec["target"]


def ramp_running(model, side, t):
    """True while a target ramp runs on one side at time t (s)."""
    rec = _record(model, side)
    if rec is None:
        return False
    return not finished(model, side, t)


def set_target(model, side, target_kg, t, tick, dur=None):
    """Sets the target mass (kg) of one side at simulation time t (s) on tick `tick`.

    A target equal to the current one changes nothing. A new target while a ramp runs restarts it from the current mass, over the full duration, and prints one line (M219).
    """
    rec = _record(model, side)
    if rec is not None and target_kg == rec["target"]:
        return
    cur = mass_at(model, side, t)
    if rec is not None and not finished(model, side, t):
        print(f"[held mass ramp] retarget at tick {tick}: old target {rec['target']:.3f} kg, new target {float(target_kg):.3f} kg "
              f"(restart from {cur:.3f} kg over {PICK_PLACE_CFG['held_mass_ramp_s']:g} s)")
    changing = (rec is not None and rec["changing"]) or (float(target_kg) == 0.0 and cur > 0.0)     # M226 c: a ramp out of a held mass starts the freeze
    RAMP.setdefault(id(model), {})[side] = {"start": cur, "target": float(target_kg), "t0": float(t), "dur": float(PICK_PLACE_CFG["held_mass_ramp_s"] if dur is None else dur), "now": cur,
                                             "changing": changing}


def is_load_changing(model, side, t):
    """True while the held load of one side is changing at simulation time t (s) (M226).

    True during any ramp. After a ramp to a weighed mass has reached it, the load is settled: False. Otherwise the flag set by a ramp out of a held mass.
    """
    rec = _record(model, side)
    if rec is None:
        return False
    if not finished(model, side, t):
        return True
    if rec["target"] > 0.0:
        return False
    return rec["changing"]


def end_load_change(model, side):
    """Clears the changing flag of one side: the gripper-open event, and every reset of the sag correction (M226). A ramp still running stays a change."""
    rec = _record(model, side)
    if rec is not None:
        rec["changing"] = False


def reset(model):
    """Ends every ramp of the model and clears every freeze (the run-start reset, M217, M226)."""
    RAMP.pop(id(model), None)
    REPLAY.pop(id(model), None)
