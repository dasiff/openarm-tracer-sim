# Seed 3 (perception on, truth grasp): why the beaker left the gripper, and what a VLA with VLM and proprioception checks would do

Written for: David (the code state is commit 6e972f83, M860 and M861 in place).
Runs: `experiments/pipeline_pick_place_run.py --seed {1,2,3} --perception`. Seed 1 is the rerun before M861 (estimate-based grasp). Seeds 2 and 3 are after M861 (truth grasp). Logs: `data/pick_end_20261215/s{1c,2,3}/episode_log.csv`, `s3/episode_summary.json`, `data/logs/pick_end_20261215/seeds23b/s3_perc.log`.

## Short answer

1. **What happened.** The fingers closed on the beaker at 8 N (the commanded cap) and stopped at 32.9 mm of travel. In the two seeds that held, they stopped at 37.6 mm. In seed 3 the pads were still closing at the start of CLOSE (35.5 mm, then 34.6, 33.1, 32.9) and the beaker moved about 4 mm in x while they did. So the pads met the beaker off its axis, not squarely. About 0.5 s into the lift (UP started at 86.55 s) the grip let go. The beaker rose about 2.7 cm, slid about 25 cm toward −y and ended on its side (tilt 90°, from the place check). The fingers then closed fully to 2.7 mm, which is "closed on nothing."
2. **Why it slipped.** Not the grip force and not the lift's inertia alone. A centred 8 N pinch has a friction margin of about 3.3 times the beaker's weight (2 × 8 N × 0.4 = 6.4 N against 0.2 kg × 9.81 = 1.96 N, `src/task_config.py` lines 142–146). The lift was also gentle at the start of a 2.9 s move. The likely trigger is the off-axis pinch, which gave a lopsided contact. I did **not** confirm why the pinch was off-axis (see "What I could not confirm").
3. **Would a VLA have hit this?** Yes, in the same way. The grasp loss is detectable from sensed signals within about 0.5 s, and our drop monitor already did that (it fired at 87.12 s, 0.57 s after UP started). The problem is what comes after: our harness does not re-pick after a drop, so the place ran with an empty hand and timed out. A VLA under the same orchestrator would do the same. And a re-pick from the old pose would not work anyway, because the beaker is on its side and 16 cm away by the time it is detected.

## Timeline (seed 3, from `episode_log.csv`)

| sim time (s) | event | fingers (travel per side) | force per finger (N) | beaker truth (x, y, z) |
|---|---|---|---|---|
| 85.54 | IN ends, CLOSE starts | 43.9 open → 35.5 | 8.00 | (0.999, 0.660, base z 0.961) |
| 85.55 | left and right pads first touch the beaker walls | | | |
| 85.60–86.55 | fingers keep closing to a stall | 35.5 → 32.9 | 8.00 | x drifts 0.999 → 0.995 |
| 86.55 | UP starts (2.9 s move, min-jerk) | 32.9 | 8.00 | (0.995, 0.661, 0.962) |
| 86.9 | last stable reading | 32.9 / 33.3 | 8.00 | (0.995, 0.661, 0.963) |
| 87.10 | slip | 13.6 | 1.37 | (0.994, 0.657, 0.972) |
| 87.12 | drop monitor fires: "finger opening 4.0 mm, held width 32.9 mm" | | | |
| 87.20 | fully closed, nothing between the pads | 2.7 | 0.81 | (0.986, 0.645, 0.988) |
| 88.9 | beaker sliding and falling | 2.7 | 0.81 | (0.405 → y, z ~0.99) |
| 92.25 | place end check: off the hotplate, tilt 90° | | | offset (0.168, −0.280) m |

Notes on the columns: `left_finger1/2` is the opening per side (44 mm open, 2.7 mm fully closed). A grip on the beaker stops at about 33–38 mm. A falling travel number therefore means the fingers closed further (nothing left between them), not that they opened.

## Comparison with the seeds that held

| seed | approach (base yaw at pick) | stall travel at CLOSE | does the beaker move while closing? | result |
|---|---|---|---|---|
| 1 (rerun, estimate grasp, pre-M861) | −133.5° | 37.6 mm | no (within 1 mm) | SUCCESS, place 6.8 mm |
| 2 (truth grasp) | −105.9° | 37.6 mm | no (within 1 mm) | SUCCESS, place 7.7 mm |
| 3 (truth grasp) | −159.6° | 32.9 mm (still closing at 35.5 at CLOSE start) | yes, about 4 mm in x | slip at UP, TIMEOUT |

The base was where the stance search put it in seed 3 (truth at 85 s: (1.133, 1.003), yaw −159.6°; the chosen stance was (1.130, 1.002), yaw −159.3°). So the base position is not the obvious cause. The three seeds approach from very different headings, and seed 3's heading is the one that differs most from the others.

Contacts (`episode_summary.json`, `contacts_by_phase`): the right finger touched beaker walls 41 and 42 for 142 and 105 ticks from 85.56 s to 86.55 s. The left finger touched walls 10 to 13 from 85.55 s. On the 48-segment ring these two wall groups are not opposite each other (about 225° apart), so the pinch was not a clean pair of opposed contacts.

## The VLA question

Assume a VLA does the pick and the place, and a VLM plus proprioception checks each step.

| step | what happens in our harness (seed 3) | what a VLA with the same checks would do |
|---|---|---|
| The grip is lost | Finger travel drops from 33 mm to 2.7 mm (closed on nothing) within 0.3 s; force drops from 8 N to 0.8 N. | The same signal, from the same sensing. Detection needs no truth. |
| Detection | Drop monitor fires at 87.12 s (finger rule, M416). The oracle's held check said True on the same tick, so the two disagreed. | Same. Proprioception catches it in about 0.5 s. A VLM check on a camera frame would confirm it a few seconds later (Gemini latency). |
| Retry | The scripted retry (`reattempt_max` 1) only covers an empty grasp at CLOSE and an IN stall. A drop after the lift has no retry. The pick is marked failed "(drop)". | A VLA would need a rule for this. Without one it fails the same way. |
| Next step | The place runs anyway with an empty hand (OVER stall, then recover, then end check FAIL, TIMEOUT). | The same, unless the plan stops or re-picks after a failed pick. |
| Re-pick from the new pose | Not possible with this skill. The beaker is on its side (tilt 90°), 16 cm from where it was (y 0.66 → ~0.50). The pick skill assumes an upright beaker at a known position. | A VLA would have to find the beaker from a new look (wrist or eagle camera, sensed, not truth), stand it up, and then pick. Standing it up is not in our skill set at all. |

So the answer for David is: the detection would work in a VLA setup, because it is sensed. What would fail is the recovery: after a drop the harness has no re-pick, and once the beaker has tipped it cannot be picked the same way. A real VLA would be in the same position, which is why the retry question matters.

## What I could not confirm

- **Why the pinch was off-axis in seed 3.** Candidates: (a) the IK uses the base estimate (M861 keeps arm kinematics on the estimate), so a small estimate error shifts the pad centre; the true base was within 4 mm at 85 s, so this would have to come from the estimate at that moment, which is not in the logs; (b) the approach heading (−159.6° is different from the other two seeds), which changes how the pads meet the ring; (c) the pad centre height (52.5% of the beaker, which is above the centre of mass of the 100 g liquid case). None is confirmed.
- **Whether the contact at the pads was on the wall or at the rim.** The logs do not record pad positions or contact normals.
- **How often it happens.** Three seeds: one slip. Not enough to give a rate.

To settle the first two, rerun seed 3 with a debug hook that records, from 84.5 s to 88 s, the pad-centre position relative to the beaker axis, the beaker's tilt and the contact normals. The run took about 15 minutes to reach 102 s (perception run 20:25 to 20:40), so this is cheap. It needs your OK because it adds a logging hook to the pick path. It is not a code change to behaviour.

## Decisions for David

1. **Accept the slip as a real failure case?** My recommendation: yes. It is physical, the detection works, and a VLA must handle it. But the harness must not run the place with an empty hand: stop the plan after a failed pick, or re-pick from a fresh look. Which one? (This touches the orchestrator and the forced-failed-pick test, which currently expects the place to run after a failed pick.)
2. **Drop detection.** The finger rule (sensed) decided at 87.12 s, while the oracle's held check said True at that tick. The no-peeking rule says the robot's decision uses the sensed rule. Keep that, and the oracle check stays a log only for picks that did not fail?
3. **Rerun seeds 1–3 on the current code** (M861) for a consistent set. Seed 1 still has the estimate-based grasp from before M861.
4. **Debug rerun of seed 3** as described above: OK?

## State

- No code changed in this step. Only this report was written.
- No simulation of mine is running. The Dec 14 daemon's `command_bridge_test` is not mine and I did not touch it.
- Not pushed. `git push origin main` waits for the M860/M861 work to be reviewed.
