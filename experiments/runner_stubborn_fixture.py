# One deliberately misbehaving process for the runner's self-test only (experiments/runner_limits_selftest.py, checks C and D).
# It traps SIGTERM, ignores it, and keeps sleeping, so a runner that stops it has to escalate to SIGKILL.
# It is NOT a test: it is not in run_tests.sh or run_tests_lanes.sh, and it never exits by itself (it runs until it is killed).
# usage: python experiments/runner_stubborn_fixture.py
import signal
import time


def ignore_term(signum, frame):
    pass   # SIGTERM is trapped and does nothing


signal.signal(signal.SIGTERM, ignore_term)
while True:
    time.sleep(1.0)
