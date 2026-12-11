"""Read-only diagnosis of the neck in the safety filter's candidate pairs (David, 2026-12-11). Nothing in src/ or the test changes.

    source .venv/bin/activate && MUJOCO_GL=egl python experiments/neck_pair_diag.py experiments/<test>.py [args]

The test runs unchanged as __main__ with its own arguments. Two hooks wrap the resolver's class methods in this process only:
Resolver.begin keeps the tick it returns; Resolver.step, after the real step, reads that tick and reports every candidate pair
that has a neck shape (NECK_SHAPES) in it: the gap at the last command, at the raw command and at the output, the rule's margin,
and the arms that are closing. Each report line is prefixed "[neck_pair]" and gives a running filter-tick counter (every
Resolver.step call, counted from 1). At the end a summary per pair gives the ticks in which it was a candidate and the minimum
of each gap. The test's exit code is returned. Gaps are printed in millimetres.
"""
import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

NECK_SHAPES = {"head_bracket_plate", "head_pan_servo", "head_pan_part", "head_tilt_bracket", "eagle_cam_body_box"}

_TICK = None          # the tick Resolver.begin returned in the current step (cleared before each step)
_N = 0                # filter ticks seen (Resolver.step calls)
_STATS = {}           # pair key -> {"ticks": n, "last": min gap (m), "raw": min, "out": min}


def _is_neck(key):
    return any(s in NECK_SHAPES for s in key)


def _val(fn):
    """(float value, None) or (None, error text): a diagnostic read must never crash the test."""
    try:
        return float(fn()), None
    except Exception as e:
        return None, f"{type(e).__name__}: {e}"


def _mm(v, err):
    if err is not None:
        return f"ERR({err})"
    return f"{v * 1000.0:.2f}mm"


def _label(key):
    """The neck id first, then the other id (both neck: keep the key's order)."""
    a, b = key
    if a not in NECK_SHAPES and b in NECK_SHAPES:
        a, b = b, a
    return a, b


def _report(t, out, st):
    import numpy as np
    neck_keys = sorted((k for k in t.keys if _is_neck(k)), key=lambda k: tuple(map(str, k)))
    if not neck_keys:
        return
    lines = []
    for key in neck_keys:
        neck_id, other = _label(key)
        g_last, e_last = _val(lambda: t.gap(t.last, key))
        g_raw, e_raw = _val(lambda: t.gap(t.raw, key))
        g_out, e_out = _val(lambda: t.gap(np.asarray(out, float), key))
        rule = t.rules.get(key) if key in t.rules else None
        margin, e_m = (None, None) if rule is None or not hasattr(rule, "margin") else _val(lambda: rule.margin)
        try:
            closing = list(t.closing(key))
        except Exception as e:
            closing = f"ERR({type(e).__name__}: {e})"
        m_txt = "None" if rule is None or not hasattr(rule, "margin") else _mm(margin, e_m)
        lines.append(f"  {neck_id}~{other} last={_mm(g_last, e_last)} raw={_mm(g_raw, e_raw)} out={_mm(g_out, e_out)} "
                     f"margin={m_txt} closing={closing}")
        s = _STATS.setdefault(key, {"ticks": 0, "last": float("inf"), "raw": float("inf"), "out": float("inf")})
        s["ticks"] += 1
        for name, v in (("last", g_last), ("raw", g_raw), ("out", g_out)):
            if v is not None:
                s[name] = min(s[name], v)
    print(f"[neck_pair] tick={_N} status={st.status} hold={st.hold_reason or '-'}", flush=True)
    for line in lines:
        print(line, flush=True)


def install():
    from src.safety_filter import resolver as R
    orig_begin, orig_step = R.Resolver.begin, R.Resolver.step

    def begin(self, *args, **kwargs):
        global _TICK
        res = orig_begin(self, *args, **kwargs)
        _TICK = res[0]
        return res

    def step(self, *args, **kwargs):
        global _TICK, _N
        _TICK = None                                  # a stale tick is never reused
        out, st = orig_step(self, *args, **kwargs)
        _N += 1
        t, _TICK = _TICK, None
        if t is not None:
            try:
                _report(t, out, st)
            except Exception as e:                    # the diagnostic reports its own failure and goes on
                print(f"[neck_pair] report failed at tick {_N}: {type(e).__name__}: {e}", flush=True)
        return out, st

    R.Resolver.begin = begin
    R.Resolver.step = step


def summary():
    print("[neck_pair] SUMMARY", flush=True)
    if not _STATS:
        print("[neck_pair] none", flush=True)
        return

    def mm(v):
        return "n/a" if v == float("inf") else f"{v * 1000.0:.2f}mm"

    for key, s in sorted(_STATS.items(), key=lambda kv: kv[1]["raw"]):
        neck_id, other = _label(key)
        print(f"[neck_pair]   {neck_id}~{other} ticks={s['ticks']} min_last={mm(s['last'])} "
              f"min_raw={mm(s['raw'])} min_out={mm(s['out'])}", flush=True)


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    script = sys.argv[1]
    sys.argv = [script] + sys.argv[2:]
    install()
    print(f"[neck_pair] diagnosing {script}", flush=True)
    code = 0
    try:
        runpy.run_path(str(ROOT / script), run_name="__main__")
    except SystemExit as e:
        code = e.code if e.code is not None else 0
    finally:
        summary()
    return code


if __name__ == "__main__":
    sys.exit(main())
