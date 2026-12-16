# Seed 3 with the true base (M863): the IN move stalls 12.6 mm short, at the elbow

Written for: David. Runs: `experiments/pick_contact_debug.py --seed 3 --perception` (read-only debug, code at 9455aaec plus the trace columns). Outputs: `data/pick_end_20261215/s3_truthbase/` (earlier run, contacts 84 to 89 s) and `data/pick_end_20261215/s3_trace/pick_contacts.csv` (the routine's trace, 81 to 89 s). Logs: `data/logs/pick_end_20261215/seed3_truthbase_20261215_2301.log`, `data/logs/pick_end_20261215/seed3_trace_20261216_0301.log`.

## Result

With the true base (M863), the pick's IN move stops 12.6 mm from its waypoint and the routine gives up after one re-attempt (outcome TIMEOUT). Before M863 (the estimate base), the same move reached its waypoint and the pick went on to the slip at UP.

## What the trace shows (left arm, IN move)

- The routine's reference pad position reaches the waypoint (1.000, 0.660, 1.012) at 85.5 s and stays there.
- The measured pad stays at about (1.011, 0.665, 1.008): a steady offset of 12.6 mm (x +10.8, y +4.8, z -4.7 mm).
- The sag correction (src/sag_layer.py) is about 1.6 mm, so it covers only a small part of the gap.
- The solver works from commanded joints, so it sees zero error and stops moving.

## The cause is at the elbow

Commanded minus measured joint (rad) at 85.5 s, the same moment:

| joint | before M863 | with M863 |
|---|---|---|
| joint 4 (elbow) | -0.000 | +0.043 |
| joint 7 (wrist roll) | +0.005 | +0.060 |
| others | at most 0.016 | at most 0.016 |

Before M863 every joint tracked its command within 0.005 rad. With M863 the elbow sits 0.043 rad (about 2.5 degrees, about 12 mm at the hand) short of its command. That is the whole stall. The commanded pose is almost the same in both runs, so the difference is in how the elbow is held under load, not in the target.

## Not yet known

- Why the elbow holds short only with the true base. The base frame alone should not change gravity torques. Candidates: the gravity feedforward in the control loop (it builds its kinematics from the world model's base), or the held-mass term.
- Whether the stall also depends on the approach heading, which M863 also changes.

## Next

1. Read the elbow's hold: its gravity feedforward and actuator force at this pose, with the true base and with the estimate.
2. Only then decide a fix. M863 is still committed and in effect.
