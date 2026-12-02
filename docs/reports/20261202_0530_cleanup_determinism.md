# Dec 2 cleanup: dead code, rate-ramp removal, test fixes, sampler bookkeeping, determinism investigation

Date 2026-12-02. Commit locally only; nothing pushed. One commit per item where practical (hashes below). Decisions by David, Dec 2.

## Items and commits

1. Dead handoff weighing (M196). The scripted routine's `held` step branch, its still-window buffers, the `held_gravity_comp` config key and the `deque` import are removed from `src/mpvi_modules.py` and `src/task_config.py`. Nothing produced that step kind. M196 dated note. Commit `1da9f05`.
   - Not done: `experiments/comp_episode.py` and `experiments/comp_measure.py` still set or read `held_gravity_comp` (now an unused key).
2. Rate-ramp mode (M236). `start_rate`, `stop_rate`, the `rate` field and its branches are removed from `src/held_mass_ramp.py` and `src/signal_trace.py`. `experiments/sag_layer_test.py` case b rewritten with a normal target ramp (`set_target` to 0.2 kg over `held_mass_ramp_s`, freeze checked during the ramp, resume checked after it). `experiments/held_mass_ramp_test.py` sections 14 (rate mode) removed and 18 rewritten with interrupted target ramps; that file was not run (not in the test list). M236 dated note. Commit `09e1bb6`.
3. Weight bias (M369). Dated note only: the lift weighing reads 13 to 18 % high in simulation; about half from the empty-hand zero, about half a steady read-window offset; the arm is still while reading. Parked. Commit `e0f54f1`.
4. `mpvi_text_test`: `StanceSelectionError` is caught and reported as a named failure "NO STANCE FOUND: <sampler's reason>", and the test returns instead of crashing. Commit `a01cc8d`.
5. `transit_clearance_test`: the choice check is replaced by a full-run behaviour check (M375). Post in both the sampler's scene and the episode's scene (`experiments/sampler_scene.py`, `post_hook`). Passes if the outcome is SUCCESS, or the run stops with a labelled outcome, a reported stall, an attempted recovery, and the closest approach of the arm and beaker geoms to the post at or above the margin (`MARGINS["arm_world_m"]`, 1 cm). Crash, hang, unlabelled outcome or margin breach fails. Commit `a01cc8d` (with item 4).
6. `experiments/stance_select_test.py` deleted (M373). Its `PLAN4` moved to `experiments/plans.py`; 14 importers updated; `sampler_scene.py` is kept because the transit test uses it. Commit `d0fef0f`.
7. Sampler bookkeeping (M374). Record files are named `sampler_<caller>_<seed>_<timestamp>.json`, the caller being the file that called `apply_stance_selection` (`src/edge_sampling._record_file`, `src/stance_select.py`). The per-candidate reasons (`draws`, `gate_rows`) were already written with quiet runs; the overwrite was the file name. Commit `ca896a6`.
8. Determinism, investigation only (below).

## Test results

| Test | Result |
|---|---|
| `sag_layer_test` | 13 of 13 PASS, exit 0 (log `data/logs/cleanup_sag_layer_20261202_0313.log`) |
| `path_in_test` | 5 of 5 PASS, exit 0 (log `data/logs/d2_path_in_20261202_0452.log`) |
| `transit_clearance_test` | 15 of 16 PASS, exit 1. The behaviour check FAILS (see below). Log `data/logs/d2_transit_20261202_0452.log` |
| `mpvi_text_test` (seed pinned 811929025, replay) | 0 of 1: "NO STANCE FOUND", exit 1 (log `data/logs/d2_mpvi_replay_20261202_0452.log`). Not a replay of the earlier refresh (see item 8) |

Transit run: outcome ABORTED at t = 21.3 s, with the closest approach of the arm and beaker to the post 51.5 mm (margin 10 mm), no stall reported, no recovery attempted. ABORTED is the runner's label for a loop that ends without a stop reason. It is labelled, but it is neither a success nor a labelled stall with the carry blocked, so the check fails by its own definition. The cause of the early end was not investigated.

## Item 8: determinism

Runs (same sampler seed 811929025, plan PLAN4, the normal full check, one at a time; driver `scratch/4d5f/det/det_run.py`):
- A (03:14), B (immediately after A), unrelated (`sag_layer_test`, 04:22), C (after the unrelated run, 04:30 to 04:51).
- Each run went through all 50 candidates and found no stance.

Per candidate, A, B and C agree on every full-check result and every dry-run result and reason (4 candidates reached the dry run in each: 1, 9, 28 and 48; all FAIL in all three runs). The only difference is the reported distance of candidate 48's dry run: 8.3 mm in A, 8.2 mm in B and C. The unrelated run changed nothing.

Cross-session difference (not explained): the refresh run of 01:31 (LLM plan, same seed) passed candidate 9's dry run (19.8 s). Runs A to C, and the replay of 05:22 with the same seed, fail candidate 9's dry run ("pick OVER: 8.8 mm from the waypoint"). The plan differs between those runs (LLM plan against PLAN4), and some code changed in between (items 1 and 2, the record file names), though not in the dry-run path itself.

Cause, with file and function:
- Most likely (supported by the 8.3 / 8.2 mm difference): the full check's random starts are seeded from the clock. `src/full_check.py`, `FullCheck.check` (around lines 680 to 682): `seed = cfg["seed_pin"] if cfg["seed_pin"] is not None else time.time_ns()`, and `FULLCHECK_CFG["seed_pin"]` is `None` (`src/task_config.py`). The full check's solves for that candidate differ slightly between runs.
- Carried state: the dry run starts on the full check's data object. `src/full_check.py` line 259 builds `self.chk = StanceChecks(..., self.scene_data, ...)`, and `src/trajectory_dryrun.py`, `dry_run_stance` (around line 170), calls `chk.place(stance)`, which in `src/stance_checks.py`, `StanceChecks.place` (lines 211 to 224), sets positions only: the velocities (`d.qvel`) are not reset, and `_track` (`src/trajectory_dryrun.py` line 51) sets only the arm's positions. So the dry run starts with velocities left by whatever ran last on that data object, which includes the candidate's own full check.
- Ruled out: a wall-clock limit (the dry run's timeouts are simulated time, `src/trajectory_dryrun.py` line 83; `time.perf_counter` only reports `seconds`); solver warm starts across candidates (`MinkArm` is built fresh per dry run); a disk cache (the full check's cache is in memory, `self.cache = {}`).
- Not verified: `src/held_mass_ramp.py` keeps its ramp records in `RAMP`, keyed by `id(model)`. If a model is freed and another gets the same id, a stale record could apply. Not checked.
- Decisive test not run (it would be a change of configuration, not an investigation): set `FULLCHECK_CFG["seed_pin"]` in a scratch run and compare the 8.3 / 8.2 mm pair across runs.

## Not done

- `held_mass_ramp_test` was edited but not run (outside the list).
- `experiments/comp_episode.py` and `experiments/comp_measure.py` still refer to the removed key.
- Cause of the transit run's ABORTED at 21 s (not investigated). Whether the carry is actually blocked by the post in that run (the closest approach was 51.5 mm, so no contact).
- The pinned-seed experiment to prove the determinism cause.
- The unexplained difference between the 01:31 refresh (candidate 9 PASS) and later runs (FAIL).
- The full suite and the baselines.
- Nothing pushed.

## Decisions needed from David

1. Pin the full-check seed (`seed_pin`) or make the dry run start from a reset state (`StanceChecks.place` should zero velocities). This is a fix; not done.
2. Whether the transit behaviour check should count ABORTED as a failure (as now) or be made to stall-report.
3. Whether to retire `comp_episode.py` and `comp_measure.py`, which refer to the removed `held_gravity_comp` key.
