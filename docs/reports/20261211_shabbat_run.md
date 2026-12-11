# Shabbat run 2026-12-11 to Sunday (run manager log)

Brief (verbatim): docs/reports/20261211_shabbat_brief.md. Resume from "Next" below.

## Step 0 (done 15:35 UTC)
- Read: 20261211_overnight.md, 20261211_1025_overnight_final.md, 20261211_1522_david_answers.md (covers M540, safety-filter test changes, nav follow, full_check run-to-run, fixed seeds, speedup settings).
- Nothing running: no tmux server, no MuJoCo/python test processes. MemAvailable ~6.9 GB.
- Main HEAD at start: d3da898.
- The pasted answers A-D came before the run brief.

## Answers A-D (on main, before Job 1)
- C: stray "3.3" deleted.
- A: measured (data/logs/shabbat_A_sp_frozen_diag.log; scratch script, read-only, the test's own helpers). NOT re-frozen: behavior checks fail.
  - hand_vs_box_link7: saved HOLD SHAPE_RECHECK, methods hand+forearm -> now KONG_PUSH, methods hand+STEP_SHORTENED (pair log: bx|left_link7_2 pushed, eagle_cam_body_box|left_link1_2 shortened, bx|left_link6 shortened), worst shortfall at out 0.50 mm (saved 0.0). Status and resolver path changed.
  - hand_link7_vs_box_converges: status KONG_PUSH both, but methods hand -> hand+STEP_SHORTENED (neck pairs eagle_cam_body_box|left_link1_2, |left_link2, head_tilt_bracket|left_link1_2 shortened, fraction 0.166); worst at out 0.50 mm (saved 0.45). Resolver path changed.
  - -> Needs a decision.
- B: in progress (Haiku edit).
- D: becomes Job 2d (after 2b on nav-nopeeking).

## Jobs
| job | branch / worktree | state | commits | report |
|---|---|---|---|---|
| 1 suite on speedup | suite-speedup, ../openarm-tracer-sim-speedup | not started | | |
| 2 nav no-peeking 2a-2d | nav-nopeeking | not started | | |
| 3 commit rule | commit-rule-measure | not started | | |
| 4 30 layouts | | not started | | |
| 5 stance optimizer round | | not started | | |
| 6 lens 100 vs 110 | | not started | | |
| 7 nav follow-up A, C | | not started | | |
| 8 status sweep | | not started | | |
| 9 stance no-peeking plan | | not started | | |
| 10 score vs exact | | not started | | |
| 11 nav no-peeking 3-5 | nav-nopeeking | not started | | |
| 12 diagnoses | | not started | | |
| 13 perception stand-in | perception-standin | not started | | |
| 14 docs sweep | docs-update | not started | | |

## Needs a decision
1. sequential_push frozen cases hand_vs_box_link7 / hand_link7_vs_box_converges with the neck: behavior changed (see A), not re-frozen.

## Next
- B: review Haiku diff, decisions row M548, run edge_sampling_test + gaussian_sampling_test, commit A/B/C on main. Then Job 1.
