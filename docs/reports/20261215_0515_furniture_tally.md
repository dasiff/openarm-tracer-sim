# Furniture tally: what blocks the "other furniture" cells of the look study

Date: 2026-12-15 05:15 UTC. Dec 14 run, item 4c (follow-up of 20261213_1205_look_coverage.md, "Blind areas" and "Decisions for David" item 4). Approved by David on 2026-12-15 (20261215_0300_david_decisions.md, item 11: "furniture-tally short sim run APPROVED"). Branch p4c2-furniture-tally, worktree ot-p4c2, from main 883ac43e. Read-only for src/, config and models; one script under experiments/; this report. Not pushed, not merged.

## Headline

- The 599 approach cells that the look study marks "blocked by other furniture" are all blocked by named scene props: **599 of 599 have at least one named blocker**. The look study did not record geom identities; this run does.
- The blockers are lab props standing on the bench top, in the scene file `models/scenes/chemistry_lab_beaker_hotplate.xml`, plus two bench fixtures. Not the robot, not the beaker, not the hotplate (those are other classes and were not counted).
- The **balance (scale_*)** is the main blocker: it is on at least one ray path into 365 of the 599 cells, and it is the only named blocker of 277 cells.
- Counts are a **lower bound** for this run: it used 40 of each layout's candidates (1,200 of 5,141 base poses, see Method). The names are complete; the per-prop counts can rise with the full list.

## Table: blockers by family (subset run, 1,200 base poses)

"Cells touched" = number of the 599 never-seen cells (layout and cell pairs, counted per layout) that at least one ray from the subset lands in behind this item. "Only this family" = cells whose named blockers are all from this family.

| Family (geoms in the scene) | Scene position (body, z top) | Cells touched | Cells blocked only by it |
|---|---|---|---|
| Balance (scale_body, scale_base, scale_pan) | balance_scale at (-0.40, 0.25), body on bench top, top about 1.16 m | 365 | 277 |
| Test tube rack (rack_top, rack_base, tube_1 to tube_5) | test_tube_rack at (-0.20, -0.20), on bench top | 140 | 48 |
| Gas manifold and knobs (gas_manifold, gas_knob_1 to 3) | bench fixture (root body `bench`), about 1.0 m | 107 | 44 |
| Microscope (micro_base, micro_arm, micro_body, micro_stage, micro_knob) | microscope at (0.60, 0.20), on bench top | 94 | 33 |
| Graduated cylinder (grad_cyl_body) | on bench top | 35 | 0 |
| Erlenmeyer flask (flask_neck, flask_mid, flask_base) | on bench top | 29 | 0 |
| Bunsen burner (burner_tube) | on bench top | 17 | 0 |
| Floor (world plane) | world, z = 0 | 15 | 2 |
| Rolling cart (cart_*) | rolling_cart at (2.5, 2.0), beside the bench (world x 1.9 to 2.4, y 1.6 to 2.4) | 11 | 0 |
| Back counter (back_counter_base) | back counter | 2 | 0 |

195 of the 599 cells have blockers from more than one family. The 599 cells lie in world x -1.25 to 2.15 m, y -0.75 to 0.75 m (cell centres, `data/furniture_tally/cells.csv`).

Largest single geoms by cells touched: scale_body 365; scale_base 125; gas_manifold 107; rack_top 95; rack_base 79; scale_pan 70; micro_arm 68; tube_2 49; micro_base 47.

## Method

- Cells: the 599 cells with reason code "O" in the saved 2026-12-13 full run (`reason_map` of `layouts.json`, read from `~/projects/ot-look-coverage/data/look_coverage/full_20261213_1550/`; that folder is git-ignored and lives in the look-coverage worktree). Parsing gives 30 layouts and 599 cells, the same total as the study.
- Poses and rays: the same as `experiments/look_coverage.py`, which the new script imports without change: `Scene.place` for each approach candidate (its base pose, pedestal, zombie arms, fingers open, objects on the bench); `set_neck` and `cast` for each brief-range neck pose (tilt -10 to 65 deg below level, pan -90 to 90 deg in 15 deg steps, 117 poses); 33 x 19 rays per pose.
- Attribution: a ray whose first hit is an "other" geom (class C_OTHER, not robot, beaker, hotplate or bench) and whose line meets the bench-top plane inside a cell marked "O" in that layout is counted against that geom. Same rule the study used to tally blockers.
- Run: `experiments/furniture_tally.py --spread 40`. Per layout, 40 candidates spread evenly over the layout's candidate list (the lists have 51 to 541 candidates). 1,200 candidates in all. Kinematic only (no stepping), so no physics is involved.
- Outputs (git-ignored, `data/furniture_tally/`): `tally.csv` (per layout and geom), `cells.csv` (per "O" cell: the geoms that blocked it), `summary.json` (pooled per geom, with the subset labelled: `"spread": 40`, `"candidates_used": 1200`).
- Run record: tmux `furn_tally`, log `data/logs/furniture_tally_20261215_0437.log`, command `SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/furniture_tally_20261215_0437.log python experiments/furniture_tally.py --spread 40 --out data/furniture_tally`. Admitted at 4 GB after a short memory wait, 2,096 s, exit 0, peak memory in the log.

## Not run, and why

- **All 5,141 candidates.** Not run. The short run was approved and it already names every cell. The full list would take about 2.5 h at this run's rate (1,200 poses took 35 min under load). It would only refine the counts in the table above.
- **Quick check before the real run.** A 2-layout, 5-candidate check was queued behind 17 other jobs, and I cancelled it before it ran. The real run prints one line per layout, and layouts 0 and 1 already showed 27 of 27 and 27 of 27 cells named, so the check was covered by the run.
- **Spawn pose.** Not used: the 599 cells come from the approach union only.
- **Physical checks.** Nothing was stepped. The names are where the rays hit in the static scene; they do not say whether the robot's arms or the neck could move to see round the prop.
- **Scene or config changes.** None. Moving a prop is a change to the scene file (see Needs a decision).

## Needs a decision (options, nothing chosen)

1. **What to do about the bench props in the blind band.** The balance alone hides 277 of the 599 cells. Options:
   a. Accept it: keep the props, and plan the look with another pose or from another base spot (the study already shows the approach set covers 96 % of the bench in union, so the loss is small).
   b. Move the balance (and the microscope and test tube rack) in `models/scenes/chemistry_lab_beaker_hotplate.xml`. That changes the physical layout, so it is David's call.
   c. Teach the look planner to treat the props as known obstacles and drop their shadowed cells from the look target. A planner change, to be specified first.
2. **Run all 5,141 candidates (about 2.5 h, one 4 GB job) or keep the 1,200-pose result.** Naming is complete either way; this only changes the counts.

## Open items (not decisions)

- **Floor hits.** 15 cells in 3 layouts are blocked by the world floor. A ray that meets the bench plane inside the bench footprint should hit the bench top first. The likely cause is an opening in the bench top (the lab map has a `bench_open` check), but I did not check. Not explained here.
- The look study's "band in front of the bench" is the shadow of these props for each candidate; the band moves with the layout because the candidates move. This run did not redo the band boxes.

## Commits

- 7f50b06: furniture tally script (first version).
- 05a302f0: spread option (`--spread`) used for the short run.
- e1fa7bce: progress entry for the run start.
- Report and final progress entry: the commit that adds this file.
