# gripper_force_test: what holds the source between lift-off and resume (relax on and off)

> **Correction (2026-12-01, report 20261201_2050):** the rise values quoted for the lift search below are wrong. The 0.328 mm at lift start is the stale rise from the earlier weigh; the real rise during the lift is −0.03 mm at 59.5 s and −0.05 mm at 59.8 s, rising to +0.32 mm at 62.0 s. There is no 0.15 mm dip. See report 20261201_2050 for the pad decomposition. The lift-off delay, the mass-ramp arithmetic and the sampling-window conclusions stand.


Date 2026-12-01. Diagnosis only: no change to src/ or to any test. The per-tick logger is a scratch wrapper outside the repo (`scratch/4d5f/gf_pause/gf_pause.py`) that patches the classes at run time. Two runs of experiments/gripper_force_test.py unchanged: `GF_RELAX=on` (log `data/logs/gf_pause_on_20261201_2000.log`) and `GF_RELAX=off` (log `data/logs/gf_pause_off_20261201_2000.log`). Logs written to `scratch/4d5f/gf_pause/on` and `.../off` (ticks.csv, events.csv). Nothing pushed.

## Results of the two runs

- Relax on: 23 of 24 checks. Fails "three closings measured (free beaker)": 1 measured, 3 expected. This is the known failure of report 20261201_0450.
- Relax off: 34 of 34 checks pass.

Each run has two loops of 10 521 ticks. Loop B is the free-beaker episode (three closings, 1 measured in the relax-on run, 3 in the relax-off run). Loop A is an earlier episode with one closing in both runs. Loop B is the one analysed below.

## Timeline, loop B, 57.5 to 63.0 s (left arm; the policy source owns the hand)

Holds are the source's pause reasons (the `open` and `weigh` holds of SourceGate). "src" is the source's state on each tick: held (paused, not asked), out (its output passed), none (it returned nothing). Rise is the weigh helper's pad height above its lift-off baseline. Fingers are in mm.

| Time (s) | Relax ON | Relax OFF |
|---|---|---|
| 57.50–57.53 | open hold (caught, `open` by OpenCatch), relax off, catch ramp | same, relax off |
| 57.54 | open released; **relax starts** (trigger at the open) | open released |
| 57.55–57.92 | open hold continues, fingers open 38.1 to 43.9 | same |
| 57.93 | open hold ends (catch pass), fingers 43.9 | same |
| 58.54 | **relax ends: "gripper close"** (close command, item 4 of the release fixes); stage starts close #2 (2 N) | stage starts close #2 (2 N); no relax |
| 58.55–58.64 | fingers close 42.6 to 38.2; grip ctrl 0.0 | grip ctrl 0.044 to 0.0, fingers 43.9 to 38.2 |
| 58.647 | **weigh hold set** (WeighHelper, pause "weigh" on policy; set by run_loop) | same, 58.647 |
| 58.65–59.07 | weigh still; holding=1 | same |
| 59.07–59.27 | weigh settle | same |
| 59.28 | lift search starts (the 0.5 N/s mass ramp, base taken) | same, 59.28 |
| 59.28–61.53 | lift search; **rise falls 0.328 to 0.177 mm** (not above 0.3 mm) | lift search; rise 0.317 to 0.322 mm |
| 60.54–61.54 | the 2 N closing's sampling window: **policy held for all 151 ticks** | the window; policy held for the first 23 ticks (60.54–60.69), then asked |
| 60.693 | (not yet) | **weigh hold released: lift-off (rise ≥ 0.3 mm)**, weighed est 0.068 kg; source out |
| 61.54 | close #2 ends; stage open starts, still held; results count stays 1 | open of close #2 starts; the 2 N closing is summarised (count 2); **open caught** (hold `open`, by filter/OpenCatch), value 0.044 |
| 61.54–62.00 | rise climbs 0.177 to 0.316 mm | open ramp 1.0 s |
| 62.007 | **weigh hold released: lift-off (rise ≥ 0.3 mm), weighed est 0.135 kg; the same tick the open is caught** (hold `open`, by filter) | open released at 62.54 |
| 62.007–63.00 | policy held by `open` (catch ramp), source not asked | fingers open at 62.93, source resumes; the stage count is 3 at the end of the loop |

Summary: the brief's "lift-off" for relax on (59.3 s) is the start of the lift search (`weigh:lift_start` at 59.28), not a lift-off. The lift-off that ended the weigh hold is at 62.007 in the relax-on run. For relax off, the lift-off is 60.693, which matches the brief's 60.6.

## What held the stage, which component set it, why it ended

- **Relax on, 58.647 to 62.007:** the weigh hold on the policy source. Set by run_loop through `WeighHelper.step` (pause), released by run_loop on lift-off. It ended at 62.007 because the pad rise reached 0.3 mm for the required hold ticks; the rise had dipped to 0.177 mm during the search and only climbed back over 0.3 mm at 62.0. Right after the release, the stage's open command was caught by the open catch (hold `open`, set by SourceGate.filter from OpenCatch.on_open). That hold runs past 63.0 s, outside the window.
- **Relax off, 58.647 to 60.693:** the same weigh hold, released by run_loop at lift-off (the rise stayed at 0.317 to 0.322 mm, above 0.3 mm, so the lift-off test passed). The policy was then asked and output "out"; the stage was still closing until 61.54, when the open catch took the open (`open` hold, 61.540 to 62.927).

Brief's "resume" times match the weigh releases: 62.0 (on) and 60.7 (off). In the relax-on run the lift-off and the resume are the same tick.

## Why the relax changes it

1. The relax is not active during the lift: it ends at 58.54 (gripper close), before the weigh starts at 58.647. The effect is indirect.
2. In the relax-on run the pad height changes during the lift search: it falls 0.15 mm (0.328 to 0.177 mm) before it recovers. In the relax-off run it stays flat (0.317 to 0.322 mm). The lift-off test needs the rise to stay above 0.3 mm, so the dip postpones the lift-off by 1.3 s (60.69 to 62.01).
3. The mass ramp is a clock. The weigh estimate is the ramp value at lift-off: 0.5 N/s / 9.81 = 0.051 kg/s. Relax on: 2.73 s gives 0.139 kg (logged 0.139, m_det). Relax off: 1.41 s gives 0.072 kg (logged 0.072). The est values are 0.135 and 0.068 kg. The doubling is the extra 1.3 s of ramp, not a change in the beaker.
4. The sampling window of the 2 N closing is 60.54 to 61.54. The weigh hold covers all of it in the relax-on run (151 of 151 ticks), so the stage is not stepped and no samples are taken. The closing is not counted (results 1, not 2) and the 3-closing check fails. In the relax-off run the hold covers only the first 23 ticks of the window; the rest is sampled, so the count reaches 3.

So the relax changes the result by moving the lift-off, not by holding anything itself. The window of the 2 N closing is then inside the weigh pause.

## What is not established

- **Why the pad falls 0.15 mm during the lift search with relax on.** The CSV has no per-tick pad height, arm target, measured joints or sag trim, so the cause is not known. Candidates to test: the arm's target after the relax ends at 58.54 (the source's target, about 9 mm below the measured hand in report 20261201_0450, re-engages the sag trim, and the hand settles during the lift search); the sag trim's state after the release reset (M263). Neither is confirmed here.
- Whether the weigh estimate of the free beaker is correct at all: with relax off it is 0.068 kg, with relax on 0.135 kg. Both are ramp values. The true beaker mass is not logged in this run.
- Loop A (one closing in both runs) is not analysed.

## Next step (not done; diagnosis only)

If David wants the cause of the 0.15 mm fall, add per-tick arm targets (source, relax, after sag trim), measured joints and pad height to the same scratch wrapper, and run once more with relax on. No change to src/ is proposed in this report.

## Commits

- 3aaab2f: progress entry (before the runs).
- This report (committed with the progress update).
