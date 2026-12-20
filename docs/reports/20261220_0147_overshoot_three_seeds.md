# Push overshoot (1 mm, M865): all three seeds

Written for: David (you asked whether all three seeds have been run with the overshoot).

| Seed | With 1 mm overshoot (M865) | Before (M864, wrist exemption) |
|---|---|---|
| 1 | SUCCESS, place offset 2.04 mm | SUCCESS, 1.65 mm |
| 2 | SUCCESS, 5.24 mm | SUCCESS, 5.75 mm |
| 3 | SUCCESS, 7.27 mm | TIMEOUT |

- Seeds 1 and 2: `data/logs/sweep_stall_diag_20261217/s1_overshoot1mm_20261220_012105.log` and `s2_overshoot1mm_*` (exit 0). Outputs under `data/pick_end_20261215/`.
- Seed 3: report `docs/reports/20261218_1213_push_overshoot_seed3.md`; video `data/videos/seed3_overshoot.mp4`.
- Still not checked: the baselines (`experiments/baselines/`, `data/cc_baseline/`), and the six golden-fixture comparisons in `safety_filter_sequential_push_test` (need David's decision).
