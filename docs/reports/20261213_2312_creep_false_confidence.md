# F3: the one false confidence in the 28-of-30 variant (start 25, 15.5 cm off)

Date: 2026-12-13 23:12 UTC. Branch f3-creep-false-conf (worktree ot-f3, from nav-forward-creep efe7efe). Read-only: no src/ or config change.
One new script: experiments/creep_false_confidence_trace.py (per-scan trace of start 25 under variant (c)). One sim run (CAP_GB=4, run_capped, tmux f3_trace, exit 0, 108 s).
Data (git-ignored): data/logs/f3/creep_false_conf/creep_false_confidence_trace.json; log data/logs/f3/creep_false_conf_20261213_230238.log.

## 1. Short answers

- **The second switch** is `allow_forward_before_confident` (src/robot_specs.py:373, False in the build). It is read in src/self_orientation.py:761 (the retry gate in `_end_try`, line 744). It allows the **retry drive**: after a failed full 360-degree turn, the robot turns to the most open direction and drives 0.5 m before trying again, all before confidence. The creep has its own switch, `allow_creep_while_lost` (src/robot_specs.py:370, read at src/self_orientation.py:620). "Both switches together" (28/30, variant c) means the creep switch True (the build) and this retry switch True. `experiments/self_orientation_check.py:390` sets the retry switch for `--allow-forward`.
- **The false confidence** (start 25, harsh odometry): the robot declared a pose 15.5 cm from the truth (8.0 cm along its heading, 13.3 cm to its right), with heading 0.09 deg off. Its own filter spread at that moment was 1.7 cm (position) and 0.7 deg (heading). The confidence test passed on 10 scans in a row during the 0.5 m retry drive. The retry switch allowed the drive. The creep switch was not involved (creep 0.0 m; the start was clear).

## 2. Why the record had to be re-run

The study records (docs/reports/20261213_0746_forward_creep_build.md) hold only the end values of each start. The per-scan pose and test values were not stored, so the belief at confidence could not be read from them. The trace script re-runs start 25 alone, with the same start pose (0.871 m, -4.968 m, 170.95 deg), the same seeds (7025, 8025, 9025), the same harsh odometry level, and the same kinematic rig as the study. It only adds per-scan recording. The re-run reproduces the record exactly: 15.52 cm, 0.093 deg, 2 tries, confidence at 69.0 s, turn at confidence 517.6 deg, creep 0.0 m. So the trace is the same run as the study's start 25.

## 3. What the robot believed versus the truth

| Quantity | Value at confidence (t = 69.02 s) |
|---|---|
| Declared pose (reported) | x 1.3788 m, y -5.2435 m, heading 58.24 deg |
| True pose (ORACLE) | x 1.2236 m, y -5.2413 m, heading 58.15 deg |
| Position error | 15.5 cm: 8.0 cm along the heading, 13.3 cm to the robot's right |
| Heading error | 0.09 deg |
| Filter's own position spread | 1.7 cm (larger axis, 1 sd) |
| Filter's own heading spread | 0.7 deg |
| Phase | located (since 20.4 s; see below) |
| Tries and state | try 2 finished without confidence; the retry drive (state "drive") was 0.18 m into its 0.5 m |

Timeline of the filter's estimate (error against truth; from the trace):

| Time (s) | State, try | Phase | Estimate error | Estimate spread (pos / heading) |
|---|---|---|---|---|
| 5 | turn 1 | lost | 43 cm | 85 cm / 89 deg (whole-map start) |
| 20.4 | turn 1 | located (first time) | 11.6 cm | 11.6 cm / 2.4 deg |
| 36.0 | turn 2 starts | lost | 10.7 cm | 10.2 cm / 1.0 deg |
| 45.0 | turn 2 | located | 15.5 cm | 2.0 cm / 1.0 deg |
| 57.8 | face, try 2 | located | 15.3 cm | 1.2 cm / 1.5 deg |
| 69.0 | drive (retry) | located, confident | 14.5 cm | 1.7 cm / 0.7 deg |

So the filter became "located" on the wrong mode in the first turn, and by 45 s its spread had shrunk to about 2 cm around a pose 15 cm off. It did not move back to the truth afterwards.

Odometry note: over the run the reported turn was 1051 deg against a true turn of 967 deg (the harsh error level over-reports turning, about 9 %). This is why the declared heading and the reported turns differ from the true headings during the run. It is not the cause of the 15.5 cm position error (the heading error at confidence is 0.09 deg).

## 4. Why the confidence test passed

The test (src/self_orientation.py:668-681): both tests must hold on `confirm_scans` = 10 scans in a row, and the filter must be "located" (the confidence test counts only once located, NAV-8 fix).
- Cluster test: at least 95 % of the guess weight within 5 cm and 2 deg of the estimate (`cluster_share` 0.95, `cluster_position_m` 0.05, `cluster_heading_deg` 2.0; src/robot_specs.py:334-336).
- Good-fit test: at least 80 % of usable beams match the scan predicted from the estimate, within 10 cm (`good_fit_share` 0.80, `good_fit_range_m` 0.10; src/robot_specs.py:337-338).
- Located: at least 95 % of weight within 25 cm and 10 deg of the best guess (`located_share` 0.95, src/robot_specs.py:351).

Values in the 10 scans that passed (68.12 s to 69.02 s, all in the retry drive):
- cluster share 0.964 to 0.980 (threshold 0.95);
- good-fit share 0.801 to 0.814 (threshold 0.80; the lowest scan was 0.8013);
- phase located on every scan.

Before the drive, during the second face turn (57.8 s to 67.8 s, 100 scans), the cluster share never reached 0.95 (highest 0.946), so the run kept resetting. Once the robot started to drive, the cluster share rose above 0.95, and the 10-scan run completed at 69.02 s.

Why a 15.5 cm error passes these tests: both tests measure how well the guesses agree with each other and with the scan. Neither compares the estimate with the truth. A tight cloud around a wrong mode passes them. The filter's own spread (1.7 cm) was about one-ninth of the real error, so the spread is overconfident. Reading, not measured: this scene's walls can leave a lateral slide of about 13 cm within the 10 cm good-fit range for most beams. The trace shows the fit but does not show the cause.

## 5. Which switch allowed the situation

- **Retry switch (`allow_forward_before_confident`, True in this run): yes.** The retry gate (src/self_orientation.py:761) passed after the first failed full turn (21.9 s), so the robot turned to 173 deg and drove 0.5 m (21.9 s to 36.0 s). It then turned a full second try (36.0 s to 57.8 s), failed again, turned 157 deg to the second open direction (the "face", 57.8 s to 67.8 s), and drove. Confidence came 0.18 m into that drive. The state was "drive", not "turn", so the code hands over at once (src/self_orientation.py:681). In the build (switch False) this start stops at 21.9 s with "full turn failed: N7 forbids the retry drive". That matches the build study record for start 25.
- **Creep switch (`allow_creep_while_lost`): not involved.** The start was clear (creep 0.0 m).

## 6. Caveats

- One run of start 25 (same seeds as the study). Not a new sample. No other seeds or starts were run.
- No fix was built or tested. The options are David's (below).
- The shares and spreads are the trace's own values at each scan. The ORACLE truth is from the kinematic rig and is used only to score.
- The lateral-slide explanation is a reading, not measured.

## Needs a decision (David)

1. Keep the build (retry switch False): 23 of 30, no false confidence (start 25 stops at 21.9 s). Options from the forward-creep report still apply.
2. Keep the retry switch True but change the handover after a retry drive: for example, hand over only after a full 360-degree turn that passes the tests, or require the tests to hold for a set time after the drive ends, not during it. Not measured. Values would be PROVISIONAL.
3. Keep the retry switch True as built (28 of 30, one false confidence at 15.5 cm). Accept the cost or stop it another way.

Nothing chosen here.

## Not done

- No second run (one run was enough to reproduce the record exactly; the second allowed run was not needed).
- No change to src/ or config; no fix tested.
- No push (the forward-creep decisions are still open for David).
