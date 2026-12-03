# How stance selection chooses the pedestal height (queued question, part 5 of the 4d5f timing task; read-only)

Date 2026-12-03. Records and code only: no simulation was run (the height scan was written in scratch and stopped before it ran, at David's instruction). Nothing changed in src/, experiments/ or config. Nothing pushed.

## 1. How the height is produced

- Drawn, uniform, in the sampler's draw: src/edge_sampling.py draw_stances, line `q = rng.uniform(pmin, pmax, m)`, with (pmin, pmax) = cfg["pedestal_range"] = (0.05, 0.25) m (src/task_config.py, line ~644).
- Independent of base position and heading: x and y are drawn in a feasible piece's rectangle, the heading is the midpoint direction plus a Gaussian offset (sampler_heading_sigma_deg 15), and the height is drawn in the same batch but not conditioned on them.
- Then filtered by reach: region() (shoulder position depends on q through shoulder_height) and heading_reachable() (the bearing width depends on the shoulder's z). A stance is kept only if it is in the overlap of the objects' edges and within sampler_r_max_m.
- Scored by the reach model: a9_score (src/edge_sampling.py) uses the height through the shoulder height (src/reach_model.py shoulder_height: base_z + torso_z0 + lift_factor * q + shoulder z) and so through dz in predict_count_a9. Score = the minimum over the task points of the A9 count (peak C = 3.51, cut to 0 below z_cut = -0.395 m; config sampler_a9).
- Draw weight: weight = score ** sampler_weight_power, sampler_weight_power = 2 (iter_verified_stances, line 436). A poor height therefore lowers the weight quadratically: a score of 1.7 against 3.1 gives a weight about 0.30 of the better one; a score of 0 gives weight 0 (never drawn).
- Searched: no. The height is not searched or computed; it is one random draw per stance.

## 2. Adjusted after the draw?

No. The drawn q is the stance's pedestal used as-is through:
- the full check: it tests q, q+0.02 and q-0.02 (FULLCHECK_CFG height_offsets (0, 0.02, -0.02), clipped to [0, 0.418]); IK error stances use q +/- 0.02 (error_budget pedestal 0.02). These are tests at neighbouring heights, not adjustments of the stance;
- the trial run (the stance's q);
- the real run: stance_select.py sets task_cfg pedestal_q = float(q) (line ~613, "the pedestal the check passed is the one the staging parks at"), unchanged.

## 3. Records: pedestal heights and where the rejections fall

Sampler records (seed 811929025, 01:23 run; default-layout seed 3007079506, 14:22 run), 50 draws each. Heights in m.

| Outcome (first failing group) | PLAN4 n | PLAN4 median q | Default n | Default median q |
|---|---|---|---|---|
| PASS (full check) | 12 | 0.122 | 13 | 0.096 |
| home clearance | 13 | 0.074 | 7 | 0.078 |
| placed-beaker | 2 | 0.144 | 2 | 0.112 |
| body | 2 | 0.172 | 2 | 0.197 |
| IK (pick) | 11 | 0.159 | 11 | 0.174 |
| place window | 7 | 0.136 | 10 | 0.120 |
| view | 1 | 0.237 | 3 | 0.198 |
| occlusion | 2 | 0.163 | 2 | 0.176 |

What the reason strings say (the first failing height, in the order q, q+0.02, q-0.02; so a reason at q-0.02 means q and q+0.02 passed that item):
- Home clearance: PLAN4 7 at q, 6 at q-0.02; default 5 at q, 2 at q-0.02. Shortfalls to the 20 mm limit: PLAN4 3, 3, 4, 5, 6, 8, 13, 13, 14, 17, 21, 27, 30 mm; default 1, 4, 8, 12, 20, 26, 37 mm.
- Placed-beaker (20 mm): shortfalls 15 and 27 mm (PLAN4); 18 and 35 mm (default). All at q.
- View (10 % margin): PLAN4 one at q, 6.8 points short; default three, 0.4, 2.7 and 6.1 points short (two at q, one at q-0.02; which of the three is the q-0.02 one was not separated in this pass).
- Occlusion: all at q (hidden-fraction values not parsed here).
- IK and place window: the reason names a stance and point, not a height, so the failing height is not in the records.

Would they pass at a different height? The records cannot say. The reason gives one height and one margin; the other heights of the group were not evaluated for most rejections, and changing the height moves the shoulder and so every group. An answer needs re-evaluating the failing group at other heights (a simulation), which was not run. A judgement, not a measured result: the home-clearance rejections with a shortfall of 5 mm or less (PLAN4 3 of 13; default 2 of 7) are the only ones that look close enough to plausibly pass at a nearby height. Placed-beaker and most view and home-clearance shortfalls are large.

Height is not a major cause on these records, with one exception: the home-clearance rejections. The IK and place-window rejections (the two largest groups) cannot be tied to height from the records.

## 4. PROPOSAL (report only, not implemented)

A direct best height for a given base position and heading is feasible for the reach part only:
- The A9 score is a one-dimensional function of q for fixed (x, y, heading): it depends on q only through the shoulder height. The best q over pedestal_range can be found by evaluating the nine heights that edge_sampling already uses (PEDESTAL_STEPS) and taking the maximum. Cheap.
- It needs: the geometry values in geom (base_z, torso_z0, lift_factor, shoulder offsets, already read by reach_model.shoulder_height), the object task points' heights (provider_xyz), the A9 parameters (cfg sampler_a9), and the same pedestal_range.
- It would not replace the checks. Home clearance, placed-beaker, IK, place window, view and occlusion depend on q in ways the reach model does not capture, so each candidate still needs its full check (about 25 s each).
- Decisions needed from David: the objective (maximise the A9 score, or maximise a clearance margin the reach model cannot see), and whether every draw should use one height (which removes the spread across heights that the draw currently gives).

## 5. Not done

- No height scan. The question's records answer parts 1 and 2 fully and part 3 only partly; the per-height answer needs one re-evaluation of each failing group at other heights, which David ruled out for this question.
- Scratch note: /home/vboxuser/scratch/4d5f/height/scan.py was written but not run.
