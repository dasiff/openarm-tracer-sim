# Seeds 1 and 3 once each, with the forearm in the support-stack exemption (row M1095), filter_from_measured OFF

Written 2026-12-29, 11:30 pm EST, on branch hotplate-camera (code 500bdef8 and later, no code change since). Tag m18: data/m7/m18_seed1 (recording run_20261230_034737.npz) and data/m7/m18_seed3 (run_20261230_040241.npz). No push, no merge. Seed 2 (m16, forearm rule on) is in docs/reports/20261229_2150_forearm_stack_exemption_seed2.md.

| | seed 1 | seed 3 | seed 2 (m16) |
|---|---|---|---|
| outcome | SUCCESS | SUCCESS | SUCCESS |
| place offset | 9.42 mm (beaker end 0.8094, 0.6592; plate 0.8000, 0.6600) | 4.08 mm (0.8028, 0.6570) | 8.4 mm |
| beaker fully on the plate | yes: room to the edge for the whole base disc 30.6 and 39.2 mm | yes: 37.2 and 37.0 mm | yes: 34.5 and 33.6 mm |
| second hotplate track | none (max 338 looks; 0 young tracks; 0 looks over 3 sd) | none (327 looks; 0; 0) | none |
| forearm closest true distance to the hotplate | link 5 87.9 mm (83.90 s), link 6 82.0 mm (83.95 s) | link 5 94.7 mm (99.21 s), link 6 74.6 mm (99.90 s) | link 5 64.0, link 6 64.6 mm |
| elbow (link 4) closest true distance | 199.4 mm (86.70 s) | 214.0 mm (99.23 s) | not measured then |
| contact of forearm or elbow with hotplate or bench | none | none | none |
| contacts at all | beaker only: on the plate peak 5.37 N (82.5 s on), on the bench 5.05 N while held | beaker only: on the plate 1.95 N, on the bench 6.34 N | beaker on the plate 0.87 N |
| release: height above the plate / speed at first contact | 0.9 mm / 0.057 m/s | 0.0 mm / 0.023 m/s | 0.1 mm / 0.07 m/s |
| place DOWN | 81.7 to 83.0 s (1.3 s) | 97.1 to 99.1 s (2.0 s) | 82.1 to 83.5 s |
| end of run | 101.4 s | 113.2 s | 102.9 s |
| filter status, whole run | PASS 3797, STEP_SHORTENED 2047, KONG_PUSH 2096, HOLD 34 | PASS 3654, STEP_SHORTENED 2613, KONG_PUSH 1355, HOLD 0 | PASS 4295, STEP_SHORTENED 1174, KONG_PUSH 2294 |
| hotplate moved | 0.033 mm | 0.028 mm | 0.022 mm |
| fused hotplate sd after 80 s | 16.5 to 17.6 mm | 14.1 mm | 21.5 to 22.2 mm |

**Against the runs without the forearm change (m11 on the branch):** seed 1 9.75 mm then, 9.42 now; seed 3 4.19 mm then, 4.08 now. Both still succeed with nearly the same offsets; the seed 1 filter hold is the same one as before (34 ticks; m11: 32 ticks).

The forearm never came nearer than 74.6 mm (seed 3, link 6) to the hotplate in these two seeds, so the exemption was not tested to contact; the zone widths of the filter were 59.6 mm (seed 1) and 52.4 mm (seed 3) (10 mm + 3 sd). The distances are true distances from the simulator's own geometry (my observer, not the filter). The elbow stayed more than 199 mm away.

Scripts: docs/reports/20261228_build_task2_data/forearm_check.py (now takes a seed argument), release_check.py, rest_on_plate.py, track_check.py (in ~/scratch/m7).
