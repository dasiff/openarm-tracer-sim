# Why seed 3 with the exemption on and off had identical joint angles from 78 to 81 s (read-only)

Checked on the recordings of seed 3: exemption ON `run_20261228_043509.npz`, OFF `run_20261228_051653.npz`, plus the per-call push logs (call 2747, t = 79.0 s, as the example).

## What the data show
- `raw`, `filtered` and `sent` joint angles differ by exactly 0.0 between the two runs at 78, 79, 80 and 80.9 s.
- Call 2747: both runs have the same worst pair (`bench_top|left_link5_2`, shortfall 0.0586 m), the same step fraction (0.01538), the same two sweeps in the sweep log.
- The OFF run lists extra hand pairs as pushed (`bench_top|left_link7_2`, `left_link7_1`, `left_palm_2`; `left_palm_1` skipped). The ON run does not list them (the hand parts are exempt from the bench-surface margin there).

## Why the joints are the same
1. In both runs the same sweep also meets pairs of the left arm's shoulder link (`head_tilt_bracket|left_link1_2`, `eagle_cam_body_box|left_link1_2`, `head_bracket_plate|left_link1_2`). The shoulder cannot be pushed, so these pairs go to step shortening (`shorten` set contains the left arm).
2. At the end of the sweep the code runs `res._shorten(...)`. It sets the left arm's joints to `last + f * (raw - last)` for the fraction f it finds (0.0154). That line **replaces** whatever the push solver had written into the left arm's joints in this sweep, forearm pushes and hand pushes alike (`resolver.py`, `_shorten`, `q[:] = trial(f)`).
3. f is found from the starting pose (last) and the commanded pose (raw), and the gap rule over the whole path. Both are identical in the two runs, so f is identical, so the joints are identical.
4. The hand pushes in the OFF run were therefore computed (they show as "pushed" and cost solver calls) but thrown away. The only trace of them is in the counters (`pairs_pushed`, `solver_calls`, method list "hand") and in the filter time.

So the exemption does not change the joints in a tick where step shortening of the same arm happens anyway. The difference between the two runs only starts when a tick has no shoulder pair and the hand pushes survive.
