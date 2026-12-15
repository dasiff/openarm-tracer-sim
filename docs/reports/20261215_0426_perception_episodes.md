# Perception episodes, seeds 1-3 (item 2d, Dec 14 run)

Date: 2026-12-15, 04:26 UTC. Branch p2d-perception-episodes (from main 147c6b7). Not pushed; not merged.

## Headline

- Perception ON (the beaker from the stand-in chain): 3 of 3 seeds lift the beaker about 10 cm, carry it and place it. The runner's own success check passes in all 3 (SUCCESS). Place offsets 6.8, 12.2 and 16.6 mm.
- Sim truth (reference), same seeds: seeds 1 and 2 succeed (place offsets 5.1 and 7.7 mm). Seed 3 FAILS: the beaker is not held at the grasp (the arm closes and reopens about 1 s later), the run times out, and the beaker ends 413 mm from the hotplate. The stand-in run of seed 3 used the same stance and succeeded.
- Step 3 (world model as the default for the stance search) is NOT done. The stance search runs before the robot has looked at anything, and the stand-in has no beaker until it has a confirmed sighting, so the switch would have nothing to read. See "Needs a decision".

## Table

Pick = beaker lifted at least 2 cm above its resting height during PICK: UP and held until PLACE: OPEN (ORACLE, sim truth; PROVISIONAL threshold).
Place = the runner's outcome SUCCESS. Grasp estimate error = perception_log.csv error_m (ORACLE) at the first row at or after PICK: CLOSE.
Gripper verdict = the gripper_closed check (src/oracle.py), which is non-deciding in this pipeline.

| seed | object source | outcome | pick (lift cm) | place | place offset mm | grasp estimate error mm | gripper verdict | wall s | sim end s | failure reason |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | perception | SUCCESS | yes (9.7) | yes | 6.83 | 55.1 | not held (50 mm) | 678 | 101.4 | none (gripper verdict only) |
| 2 | perception | SUCCESS | yes (10.2) | yes | 12.22 | 54.2 | not held (50 mm) | 540 | 99.0 | none (gripper verdict only) |
| 3 | perception | SUCCESS | yes (10.6) | yes | 16.61 | 3.9 | not held (50 mm) | 700 | 110.8 | none (gripper verdict only) |
| 1 | sim truth | SUCCESS | yes (9.3) | yes | 5.08 | - | pass (7 mm) | 549 | 100.6 | none |
| 2 | sim truth | SUCCESS | yes (9.5) | yes | 7.73 | - | pass | 705 | 100.2 | none |
| 3 | sim truth | TIMEOUT | no (0.0) | no | 412.73 | - | not held at release (148 mm) | 682 | 250.9 | beaker not held at the grasp (CLOSE at 85.7 s, OPEN at 86.8 s); TIMEOUT; beaker not on the hotplate |

Other facts from the runs:
- Seed 1 and seed 2 stances are the same with perception on and off. Seed 3 has the same stance in both runs too (xy 1.130, 1.002; yaw -2.78 rad). So the stance is not what separates the seed 3 outcomes; the grasp is.
- Localizer reads answered every base-pose read in all six runs; no stand-in or error reads (fallback_warning false).
- The sim-truth seed 3 grasp failure is not explained yet. The pipeline has no stochastic step we control between the two modes except the perception stand-in's random draws, which change the arm targets slightly, so the two runs diverge in the grasp. Not investigated further (out of scope).

## Findings

1. The gripper verdict is wrong in the perception runs. src/oracle.py checks "the beaker is held" with the world model's beaker position (the stand-in's estimate), not the simulator's. The estimate was 50 mm from the pad centre in all three runs (grasp estimate error 54 to 55 mm in seeds 1 and 2, 4 mm in seed 3), and the 2 cm held test fails. The beaker was in fact lifted 10 cm and placed. The verdict is non-deciding, so the run continued.
2. The grasp estimate error at the grasp is 4 to 55 mm. The beaker was grasped 5 cm off the pad centre (estimate view) and still lifted. This is a grasp-accuracy question for the arm target, not a stance question.
3. Three seeds are too few to compare the modes. Sim truth failed one of three; the stand-in passed three of three. Neither result says the stand-in is better than truth.

## Step 3 (not done)

The brief said to make the world model (perception) the default for the stance search with an ORACLE switch if the pick succeeds with perception in all 3 seeds. The pick did succeed (lift, carry and place, 3 of 3), but the switch cannot work yet:

- The stance search runs in make_pipeline_task before any episode, so it has no sightings. The stand-in keeps a beaker only after a confirmed sighting (src/perception/source.py; row M483: a tentative or never-seen beaker is absent). A stance search on perception would find no beaker.
- The look-first design that would give the stance search a view (row M580, DECIDED 2026-12-13, NOT BUILT; design plan 18.6 and 1139) is the piece that is missing.
- M562 keeps the stance search on sim truth until perception can complete a pick. Perception completes picks here, but the search has no input before the look, so the switch is blocked by design, not by the pick.

Nothing was changed in src/, config, or the tests. No new row M730 was written.

## Needs a decision

1. Stance search default. Options: (a) build look-first (M580) first, then switch the default to the world model; (b) add a short look from the remembered start pose through the stand-in before the search (the pose, neck angles and whether the beaker is in view from there are not decided); (c) keep sim truth as the stance search default until (a) is built, with the stand-in as the pick path. Recommendation: (c) now, (a) next. David decides.
2. Grasp check source. The pick check in src/oracle.py reads the world model. Options: (a) keep it on the estimate (current; it reports 3 false "not held" here); (b) read the beaker's true position for the check (it is an ORACLE stand-in, so truth is arguably right; the check then says pass in these runs); (c) tie the check to the estimate's own uncertainty. PROVISIONAL: nothing changed.
3. Sim-truth seed 3 grasp failure. Is the sim-truth reference failure a known issue, or should the reference be re-run on more seeds before any perception comparison? Not decided.
4. Pick definition. This report uses a 2 cm lift (PROVISIONAL). If David wants the gripper verdict to count as the pick, all three perception runs fail it, and the pick does not succeed.

## Not run

- Step 3 tests (stance-select and perception tests in run_tests.sh; pipeline ones alone at CAP_GB=6): not run, because step 3 was not built.
- Byte checks: not run (no code change).
- Layout variants: pipeline_pick_place_run.py takes no layout argument; default layout only.
- More seeds: three seeds only, as briefed.

## Files and commits

- Runs: data/perception_episodes/20261215_0128_{on,off}_s{1,2,3}/ (git-ignored; summary.json, episode_log.csv, perception_log.csv, episode_summary.json). Logs: data/logs/p2d_{on,off}_s{1,2,3}_20261215_0128.log. Queue: data/perception_episodes/queue_20261215_0128.sh and .status.
- Table script: experiments/perception_episodes_table.py (pure file reading; no simulator).
- Progress entries: docs/progress.md (commits 5fe7d09, 44f54f1).
