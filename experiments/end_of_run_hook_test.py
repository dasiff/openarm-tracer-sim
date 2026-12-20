"""END-OF-RUN hook (NAV-12): the end-of-run report reads the base pose while the episode's localizer is still registered. Pure: no scene is loaded.

The crash this guards against: the pick-and-place runner read the world model after run_episode had returned, and run_episode had already
unregistered its localizer, so base_pose_source raised "no localizer is registered in this run" and summary.json was never written.

Checks:
  1. run_episode with the localizer setting, an automatic episode and a policy builds and registers the localizer, passes on_end through,
     and unregisters the localizer when it returns;
  2. inside on_end the base-pose read returns the localizer's estimate;
  3. after run_episode returns, the same read raises RuntimeError (why the report must be built inside on_end);
  4. with the stand-in setting, on_end runs and the base-pose read gives None (no localizer needed);
  5. without on_end, run_episode behaves as before (no call, the localizer still unregistered at the end).

The episode itself (_run_episode) is replaced by a stub that calls on_end with a summary; the localizer is a stub runtime.

Run: python experiments/end_of_run_hook_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import base_pose_source, episode_runner  # noqa: E402

FAILS = []
POSE = object()                       # the stub localizer's estimate (any object: the read only passes it on)


def check(name, cond, detail=""):
    """Prints one check; a failed check is recorded for the exit code."""
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f"   ({detail})" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


class StubRuntime:
    """A localizer stand-in: base_pose() gives POSE."""

    def base_pose(self):
        return POSE


def read_raises():
    """True when the base-pose read raises (no localizer registered while the setting is 'localizer')."""
    try:
        base_pose_source.estimated_base_pose()
        return False
    except RuntimeError:
        return True


def main():
    built = []
    seen = {}

    def stub_make_localizer(model, data, seed=None):
        built.append(seed)
        return StubRuntime()

    def stub_run_episode(task, model, data, mode, viewer, out_dir, handoff_frame, held, loop_cfg, record_dir, extra_sources, face,
                         stop_after_handoff_s, on_end=None):
        seen["registered_during"] = base_pose_source.registered()
        if on_end is not None:
            seen["read_in_episode"] = base_pose_source.estimated_base_pose()
            seen["on_end_called"] = True
            on_end({"outcome": "SUCCESS", "result": "success"})
        return {"outcome": "SUCCESS"}

    real_run, real_make = episode_runner._run_episode, episode_runner.make_localizer_runtime
    episode_runner._run_episode = stub_run_episode
    episode_runner.make_localizer_runtime = stub_make_localizer
    try:
        base_pose_source.clear()
        base_pose_source.set_setting(base_pose_source.LOCALIZER)
        task = {"make_policy": lambda: None, "localizer_seed": 7}

        print("1. the localizer is built for the episode and released after it")
        seen.clear()
        episode_runner.run_episode(task, None, None, mode="auto", on_end=lambda s: seen.__setitem__("summary", s))
        check("built with the task's seed", built == [7], f"{built}")
        check("registered during the episode", isinstance(seen.get("registered_during"), StubRuntime))
        check("unregistered when run_episode returns", base_pose_source.registered() is None)

        print("2. the base-pose read inside on_end gets the localizer's estimate")
        check("on_end called with the summary", seen.get("summary") == {"outcome": "SUCCESS", "result": "success"})
        check("read inside the episode returns the estimate", seen.get("read_in_episode") is POSE)

        print("3. the same read after run_episode raises (the old crash)")
        check("read after run_episode raises RuntimeError", read_raises())

        print("4. stand-in setting: on_end runs, the read gives None, nothing is built")
        built.clear()
        seen.clear()
        base_pose_source.set_setting(base_pose_source.SIM_TRUTH)
        episode_runner.run_episode(task, None, None, mode="auto", on_end=lambda s: seen.__setitem__("read", base_pose_source.estimated_base_pose()))
        check("no localizer built", built == [])
        check("read inside on_end is None (stand-in)", seen.get("read", "unset") is None, f"{seen.get('read')}")

        print("5. without on_end nothing extra happens")
        base_pose_source.set_setting(base_pose_source.LOCALIZER)
        built.clear()
        seen.clear()
        episode_runner.run_episode(task, None, None, mode="auto")
        check("on_end not called", "read_in_episode" not in seen and seen.get("on_end_called") is None)
        check("localizer built and released", built == [7] and base_pose_source.registered() is None)
    finally:
        episode_runner._run_episode, episode_runner.make_localizer_runtime = real_run, real_make
        base_pose_source.clear()

    print("PASS" if not FAILS else f"FAILED: {len(FAILS)} check(s): {FAILS}")
    sys.exit(0 if not FAILS else 1)


if __name__ == "__main__":
    main()
