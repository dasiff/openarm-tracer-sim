# Jump-through guard landing push (M955, PROVISIONAL) and the M942 to M954 renumber: report, 2026-12-20

Branch overnight-2 (ot-night-2). Commits: 353125fa (renumber M942 to M954), 8737013e (WIP: fix, switch, row M955, pure test, run_tests entry). Nothing pushed. No MuJoCo simulation run.

## 1. Renumber
M942 became M954 in docs/mpvi_decisions.md, src/safety_filter/config.py, src/safety_filter/braking.py (comments), experiments/safety_filter_braking_rest_latch_test.py, docs/reports/20261220_1814_braking_rest_latch.md and docs/progress.md. M954 and M955 were not used on this branch; overnight-2-step2 has M942 to M953 and no M954.

## 2. Deadlock fix (switch RESOLVER["guard_landing_push"], default True, row M955, PROVISIONAL)
- kong_style.step: when the jump-through guard shortened the step, the first sweep of that tick uses stop threshold 0 (list_pairs and _sweep take a stop argument; the skip line is shortfall <= 0). Later sweeps keep stop_m. Switch False gives the old code path.
- Pure test experiments/safety_filter_guard_landing_test.py (registered in run_tests.sh). Scene: the real left arm, joint 3 moves alone at 3.33 mrad per tick, synthetic held capsule under the palm, synthetic zero-margin allowed-contact plate 6 cm square. This is a stand-in for the seed 3 scene, not that scene.
  - A switch False: SHORTEN_ZERO hold on 361 of 400 ticks, first at tick 39.
  - B switch True: no hold; min gap 0.2 mm (margin 0, tolerance stop_m 0.5 mm).
  - C second geometry (capsule 9 cm below palm): no hold.
  - D first 20 ticks identical with switch on and off.
  - Result: ALL PASS, exit 0.
- Switch False is byte-identical to HEAD: same hashes of status, joints and gaps on 6 scenes (plate 3 cm and 30 cm, three capsule offsets), old tree from git archive HEAD.

## 3. Suite (all 34 experiments/safety_filter_*_test.py, switch True)
Log: data/logs/guard_landing_sf_20261220_183714.txt (per-test logs in data/logs/guard_landing_sf_20261220_183714/).
Exit 1: safety_filter_braking_c_test, safety_filter_braking_test (known). The same FAIL lines occur on the pre-change tree. Every other test exits 0, including the new guard test. No newly failing test; no golden was edited.

## Needs a decision
1. Confirm M955 (PROVISIONAL).
2. Remaining hold with the switch on: when the palm also presses a wider plate (half width 5 cm), the landing slide drives the wrist to its joint limit and the arm holds with JOINT_LIMITS for about 400 ticks (switch False also holds, with SHORTEN_ZERO). Not changed. Options: hold-still policy for this case, or let the source command decide.
