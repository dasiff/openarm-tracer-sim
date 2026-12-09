# Bench scenario baselines

This folder holds the reference outputs of the control-loop bench scenarios (`manual`, `teleop`, `policy`). A reference is the CSV that a scenario run must match byte for byte when the code has not intentionally changed.

## Held pick-and-place baseline (200 g), not a bench scenario

`held_200g_20261104_m258/` holds the two output files (`liftoff_ticks.csv`, `episode_log.csv`) of one held pick-and-place run with a 200 g beaker, registered on Nov 4, 2026 (commit e50815d, the weighing in the control loop, M258). It is listed in `INDEX.csv` as scenario `held_pick_place_200g`. The previous references, `held_200g_20261104/` and `held_200g_20261103/`, are retired to `retired/`. The bench tools (`cc_bench_compare.py`, `cc_bench_regen.sh`) do not use it: they accept only `manual`, `teleop` and `policy`. What it can and cannot see, and how it was made, is in `held_200g_20261103/README.txt`.

## INDEX.csv

`INDEX.csv` says which file is the reference for each scenario. One line per file, with these columns:

- `scenario`: manual, teleop or policy.
- `file`: the file name, relative to this folder. Retired files are under `retired/`.
- `date`: the date the file was made.
- `commit`: the commit the run was made from.
- `status`: see below.
- `reason`: why the status is what it is.
- `sha256`: the SHA-256 hash of the file's contents, to check it has not changed.
- `clean_code`: `yes` if the run was made from a clean copy of the commit (no uncommitted edits), `unknown` if this is not recorded.

## Statuses

- **CURRENT**: the reference the comparison tool uses. Exactly one per scenario.
- **RETIRED**: an old reference, kept for history. Nothing reads it. It is in `retired/`.
- **NO_CURRENT**: the scenario has no reference right now. The comparison tool stops with a message and an error code. It never falls back to a retired file.

## Which tools use it

- `experiments/cc_bench_compare.py <scenario> <new.csv>` reads the CURRENT row for the scenario and compares the new run with that file.
- `experiments/cc_bench_regen.sh <scenario>` makes a new reference from a clean copy of a commit (default HEAD), then updates this index. It never overwrites a file and never commits.

## Rules

- Every regeneration is deliberate, and logged in `docs/progress.md` and in the decision log (`docs/mpvi_decisions.md`).
- A regenerated file gets a new name with its date and short commit hash. Its README note is written automatically.
- Old references are moved to `retired/`. They are not deleted.

## Environment records (decision M534)

A baseline CSV is valid only in the environment it was made in: the numbers depend on the math-library thread count, the CPU, and the installed libraries. Each bench baseline therefore has an environment record beside it, `<name>.environment.txt`, written by `experiments/env_record.py` (Python packages from `pip freeze`, MuJoCo and numpy versions, numpy's BLAS build, CPU count, model and lscpu fields, glibc and its package version, OS and kernel, the thread pins and `MUJOCO_GL`).

- Each run writes its own record beside its output (`experiments/cc_bench_scenarios.sh` writes `<run>.environment.txt`), in the run's own shell, so the record shows the thread pins and libraries the run really used.
- `experiments/cc_bench_compare.py` compares the run's record with the baseline's record first (not the environment of the comparing process). If either record is missing, or any item differs, the output says `environment changed, results not comparable` (or `no environment record`) and lists what changed; the byte comparison that follows is for information only, and the exit code is 4. Exit 0 means same environment and byte-identical; exit 1 means same environment and the numbers differ.
- `python experiments/env_record.py diff <record>` runs the same check on its own. `python experiments/env_record.py write <path>` writes a record of the current environment.
- The bench and test launchers pin `OPENBLAS_NUM_THREADS`, `OMP_NUM_THREADS` and `MKL_NUM_THREADS` to 1 (an explicit value in the caller's environment wins; the record shows it). Results must not depend on the CPU count.
