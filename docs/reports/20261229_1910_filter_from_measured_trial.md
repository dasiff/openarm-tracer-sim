# Trial: the safety filter starts from the arm's measured joints (row M1091, results M1092)

Written 2026-12-29, 7:10 pm EST, on branch hotplate-camera. No push, no merge. Seed 2 once, tag m13 (data/m7/m13_seed2, recording data/safety_filter/plugin_runs/run_20261229_235832.npz). Compared with m12 (same seed, switch off, recording run_20261229_162338.npz).

## Plain summary

I built the switch (SAFETY_FILTER_PLUGIN_CFG `filter_from_measured`, off by default, row M1091). With it on, every time the safety filter is called it first reads where the arm's joints really are and starts from there. The filter, the braking layer and a hold all start from that pose. The command it checks is one step from there: the source's command cut to the command bridge's step per tick (3.33 mrad, the same number the existing step limit switch uses, read from config). No margin, speed, time limit or other number was added or changed, and nothing about how commands reach the bridge changed.

**The trial failed before the place began.** With the switch on, the run stopped at 31.4 s of simulated time: the very first arm move of the run (the "ARMS" step, which brings both arms to their travel pose) timed out after its 30 s limit. With the switch off the same move took 10.2 s (m12: 1.5 to 11.7 s). So the DOWN never started, the place was not attempted, and the beaker was never lifted. Link 6 never came near the hotplate, so there is no link 6 gap to compare with m12.

**Why the arm is so slow.** The filter passed every one of the 4500 filter calls (no pushes, no shortened steps, no holds), so the filter did not hold the arm. The arm is slow because the command it receives is never more than 3.33 mrad ahead of where the arm is, and the arm's joint motors follow a command that close only slowly. In steady state (12 to 31 s) the arm moved at 0.056 rad/s, against 0.23 rad/s (median) with the switch off and 0.5 rad/s, the bridge's own limit. The ratio of lead to speed is 60 ms: the arm covers its lead in about 60 ms. To reach the bridge's 0.5 rad/s the command would have to lead the arm by about 30 mrad, about nine ticks of the step. The source's command was 0.67 rad from the arm at the time-out, and as far as 1.79 rad earlier in the move.

The old problem (the command running ahead of the arm) is gone: the sent command is within 3.3 mrad of the arm on every tick. In m12 over the DOWN the sent command was within 16 mrad of the arm, and the source's command 0.30 rad. But the price is that the arm is no longer driven fast enough to finish the plan in its time limits. I stopped here, as you asked: making it work needs a number only you can choose (see "Needs a decision").

## How this differs from the existing step limit switch (presend_step_limit, M940)

The existing switch cuts the source's command to one step (3.33 mrad per tick), but measures that step from the last command the filter SENT, so a held or lagging arm still lets the sent command drift ahead of the arm. The new switch measures the step from where the arm MEASURABLY is, so the sent command can never be more than one step from the arm, whatever the filter did on earlier ticks. The cost is that the step is also the arm's drive: a command always one small step ahead makes the arm slow.

## Results (m13 against m12)

| | m12 (switch off) | m13 (switch on) |
|---|---|---|
| outcome | FAILURE (place offset 119.74 mm) | PLAN_FAILED at 31.4 s: ARMS timed out after 30 s |
| ARMS move | 1.5 to 11.7 s (10.2 s) | not finished at 31.4 s |
| DOWN | 85.1 to 89.1 s (stalled) | never started |
| filter status, whole run | PASS 4063, STEP_SHORTENED 1026, KONG_PUSH 3646 | PASS 4500 of 4500 |
| measured joint speed, ARMS (median, max joint) | 0.231 rad/s | 0.056 rad/s (steady 12 to 31 s) |
| sent command minus measured arm (max joint) | median 0.021 rad, max 0.137 | 0.0033 rad on every tick |
| source command minus measured arm (max joint) | ends at 0.0 | 1.18 median; 0.668 at the end |
| link 6 gap (filter) / true link 6 distance to hotplate | 17.4 mm / 89.3 mm (DOWN) | never near: filter worst pair never link 6; true distance 300 mm (the observer's cap) throughout |
| contact with hotplate | beaker 45.4 N peak (HOME, from 98.85 s) | none |
| contact with bench | beaker resting on the bench, 3.81 N peak | beaker resting on the bench, 0.6 N (its own weight; never lifted) |
| hotplate moved | 0.11 mm | 0.0 mm |

Over the whole m13 run the filter's worst pair was the head bracket plate against left link 1 on 1618 of 4500 ticks (about 10.8 s; the same pair as during m12's ARMS move), and the worst gap over the run was 16.7 mm at the smallest and 18.7 mm in the median; the filter's own status stayed PASS because these pairs are not inside their margins. Nothing else came close.

Anything elsewhere that behaved differently: the whole run is different from the first move on (the arm moves at about a quarter of its normal speed from the first second); everything after the ARMS step (pedestal, driving, pick, place) was never reached. Seed 2's chosen stance is identical in m12 and m13 (xy 0.890, 1.127, yaw -1.848 rad), checked in both summary.json files.

## Tests

safety_filter_step_limit_test (the quickest existing test that covers the changed code: process() of the plug-in and the step limit), switch off: exit 0, 24 checks, peak 2.72 GB, log data/logs/m1091_step_limit_test_2354.log. Not run: any test with the switch on (none exists; I wrote none).

## Needs a decision (David)

1. **How far ahead of the arm the command may be.** The step the arm "can take" from the measured pose is not the step it takes: its motors need about 60 ms to cover a lead. With the lead fixed at 3.33 mrad (one tick of the bridge's speed), the arm moves at 0.056 rad/s. Options (each is a number or rule choice, not made): (a) a bigger lead, for example one bridge update (0.01 rad, 3 ticks) or the lead that gives the bridge's 0.5 rad/s (about 30 mrad, estimated from this run); the bridge itself stops forwarding commands when its command is more than 0.25 rad from the arm; (b) check from the measured pose but send as now (last command plus step), so the filter's check starts from the real pose while the arm is still driven at the bridge's speed; this changes what is checked against what is sent; (c) leave the switch off.
2. **Bridge off or a replay with the switch on.** The clip number is then None and the switch would start from the measured pose with no clip (not built; every run here has the bridge on).
3. Which of the above to try next, on which seeds; I ran only seed 2 once, as ordered.

## Taste and design decisions I made (options considered)

1. Start pose: the measured joints of BOTH arms (read from the filter's own state each call). Alternative: only the arm being commanded; the other arm's output is never sent, so this does not matter.
2. Step size: the existing per-tick number (3.33 mrad times the ticks since the last call), to add no number. Alternatives: one bridge update (0.01 rad), or the bridge's tracking limit (0.25 rad).
3. The clip is forced on when the new switch is on, even with presend_step_limit False. Alternative: require both switches.
4. Applies in mode "on" only (shadow sends the raw command, so a measured start has no meaning there).
5. The key lives in SAFETY_FILTER_PLUGIN_CFG next to presend_step_limit, named filter_from_measured.
6. The inputs_fn call in process() was moved before the first-call setup (needed to read the measured pose; no effect with the switch off, test exit 0).
7. I turned the switch on in the run through a throwaway line in my observer script (an environment variable read only there), not through a repo flag or runner option.
8. After the failure I did not try other step sizes (that is the number you must choose).

## Files

Code: src/safety_filter_plugin.py (+9 lines, one line moved), src/task_config.py (+1 key). Commit 27090032 (code, row M1091). Data and script: docs/reports/20261228_build_task2_data/cmp_m12_m13.py.
