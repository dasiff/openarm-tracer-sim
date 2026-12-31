# Study (read-only): why the forced failed lowering finds no route home, and what the filter does on the way home (seed 2, branch backout-lift)

Written for: David (decides the margin reading and the home move). Times are EST. Nothing was changed in code or tests; only throwaway scripts (docs/reports/20261230_study_data/) and this report were added. Proposals are not built.

## Plain summary

**1. Why no route home with the full margin (m20).** The only failing place is the last point of the route, the home pose itself. The hand's pad centre at home is at (0.956, 0.797, 1.091) m in the world. The object is the hotplate, as the robot believes it to be: centre (0.827, 0.675), top 1.028 m, a 180 mm square, with a position uncertainty of 21.5 mm (it is really 30 mm away from there). Horizontally the home point is 50.6 mm from the believed plate's corner (39 mm beyond its x edge, 32 mm beyond its y edge). The route rule counts an object as "in the way" when that distance is below the beaker's swept radius (41 mm) plus the margin, so 41 + 74.5 = 115.5 mm; 50.6 mm is inside it. Then the beaker's bottom must be at least the margin above the plate top: 1.028 + 0.0745 = 1.1025 m. Because the pad sits 52.5 mm above the beaker's bottom (0.525 of its 100 mm height), the pad must be at 1.155 m. Home is at 1.091 m, **64 mm short**. That is almost exactly the "3 standard deviations" part (64.5 mm) of the 74.5 mm margin. Lifting cannot help, because home's height is fixed by the zombie pose joints at the current torso height (pedestal 0.101 m). In real terms the beaker bottom at home is 10 mm above the plate top and the beaker is 40 mm clear of the true plate edge, so the refusal comes from the estimate's uncertainty, not from a real near-miss. With only the 10 mm and no uncertainty term the home pose would pass by 0.2 mm (1.0905 needed, 1.0907 available): a very thin pass.

**2. The "push away from the torso" at home.** The wrist is **not** pushed away from the torso at home in either run, and the torso is not the real limit. At the home pose the wrist's gap to the torso is 99.9 mm against a 30 mm margin. The label shows because the filter names the worst pair at the command the controller asks for, and during the home move the command is far ahead of the arm (0.4 to 0.6 rad). At that far-ahead command the wrist would close on the torso by more than the gap rule allows per tick (shortfall 45 to 105 mm), so it is named. What really limits the arm is a different pair: the shoulder link (left link 1) against the head bracket plate, which is already inside its 30 mm margin (17 to 27 mm) during the whole home move. The filter cuts each step to about 1 to 7 % of the asked step, so the arm creeps home at 0.06 to 0.12 rad per second (asked: 0.3), taking about 10 s instead of 3. **It also happens in the successful pick and place**: m22 shows the same pairs and the same creep from 92 to 99 s (home move 89.8 to 101.1 s), and the pick, carry and place stages show the same pattern (steps of 0.0004 to 0.0013 rad per tick).

The more important consequence is in the forced failure (m21): the hand does not follow the straight line the clearance check assumed. Because the sent pose lags the asked pose by up to 107 mm and moves in joint space toward it, the beaker bottom came down to the plate (0.9 mm above, then -1.3 mm) at 100 to 101.5 s, 20 to 34 mm lower than the planned line at the same horizontal position, while it was still over the plate. That is why the beaker sank onto the hotplate (my earlier note blamed a blocked wrist-torso pair; the data show a slow, off-line path instead, and the arm did reach home at 102.5 s).

**3. Retracing the recorded path in reverse.** It would **not** keep the full margin: the forward carry itself kept the beaker bottom only 35 to 45 mm above the plate top while in reach of it (the full margin needs 77.5 mm, a deficit of 31 to 43 mm), and at the pick spot the beaker sits 68 mm below the plate top, 146 mm short, because the beaker was set down within 87 mm of the believed plate edge (111 mm from the true edge), inside the full-margin reach (119 mm). Putting the beaker back where it was picked up can therefore never keep the full margin; with the filter's own margin (hotplate 0 mm) it works: carry height +35 to +45 mm clears the plate, and the pick spot is outside the 41 mm reach. Reverse retracing would avoid the home move and its creep, but does not by itself guarantee the filter lets the arm back: the shoulder link-head bracket pair was inside its margin and closing on the forward path (gap 39 mm to 22 mm between 66 and 86 s), so in reverse it would be opening (allowed), while pairs that opened on the way (link 1 to the eagle camera box: 30 to 34 mm) would close again.

## Technical block

**Data used:** m20 (forced failure, first margin reading, recording run_20261230_192746.npz, end_of_run_report.json for the world-model estimates), m21 (forced failure, built margins, run_20261230_194533.npz), m22 and m19 (normal seed 2, run_20261230_205111.npz, run_20261230_191205.npz). Scripts: docs/reports/20261230_study_data/study_home.py (home pad pose from the simulator kinematics at the recorded base and pedestal), study_torso.py (gaps of the left wrist and forearm to the torso at sent, asked and home poses). The other numbers are computed from the recordings with the same geometry module as the route check (src/backout_clearance.py).

**Q1, m20 numbers (m):**

| item | value |
|---|---|
| home pad centre (world) | (0.9556, 0.7969, 1.0907) (base (0.893, 1.130), pedestal 0.1013) |
| hotplate world-model estimate | centre (0.8267, 0.6745), top 1.028, 180 x 180 mm footprint x 0.7367 to 0.9167, y 0.5845 to 0.7645; sd 0.02148; true centre (0.800, 0.660), true top 1.0278 (30.4 mm off) |
| horizontal distance home to estimated footprint | 0.0506 (dx 0.0389, dy 0.0324); to the true footprint 0.0807 |
| reach (swept radius 0.035 + 0.006, plus margin 0.0745) | 0.1155 |
| margin | 0.010 + 3 x 0.02148 = 0.0745 |
| needed pad z | 1.028 + 0.0745 + 0.0525 (grasp_height_frac 0.525 x beaker height 0.100) = 1.1550 |
| home pad z / shortfall | 1.0907 / 0.0643 (3 sd = 0.0645) |
| beaker bottom at home (true) above true plate top | +0.0104 |
| built margin (hotplate 0, no sd) needed pad z | 1.0805 (passes, +10.2 mm) |
| 10 mm, no sd needed pad z | 1.0905 (passes by 0.2 mm); reach would be 0.051 vs distance 0.0506 |
| pedestal | now 0.1013 (range 0 to 0.418; the reference stance value is 0.155); the home pad z rises with the pedestal, 1.155 would need about 0.166 (not tried) |

The route rule is plan_backout (src/backout_clearance.py): for the last sample (home) it returns "the home position is below the clearance" when home z < top + margin + grip offset and the home xy is within swept radius + margin of the footprint; no lift height can change that.

**Q2, m22 (successful) and m21 (forced failure) over the home move:**
- Wrist (left link 7, part 2) to torso gap at the sent pose, m22: 0.235 (89.5 s), 0.198 (92.5), 0.168 (95.5), 0.141 (97.5), 0.100 (99.5); at the home pose 0.0999 (margin 0.030). No gap below the margin at any time.
- Recorded worst pair (at the asked command): link7_2|torso (shortfall 44.6 to 60.7 mm at 92 to 94 s, then link6|torso 25 to 13 mm at 97 to 98 s) in m22; link5_1|torso, then link7_2|torso (shortfall up to 105.6 mm at 96 s) in m21. Asked minus measured joints up to 0.57 rad (m22), step fractions 0.010 to 0.076, sent step 0.00038 to 0.00081 rad per tick.
- Binding pair (checked pose): head_bracket_plate|left_link1_2, gap 0.0321 -> 0.0167 (m22, 90 to 102 s), 0.0280 -> 0.0174 (m21, 94 to 101 s), margin 0.030 (inside it from about 91 s).
- Progress to home (largest joint difference): m22 0.887 rad at 89.5 s, 0.002 at 99.5 s; m21 home reached at about 102.5 s (pad (0.955, 0.797, 1.091)).
- m21 realized path (pad centre, planned line from asked poses vs measured): at 98.5 s asked home (0.956, 0.797, 1.091), measured (0.881, 0.737, 1.089), 95 mm behind; beaker bottom above plate top: planned line +0.010, measured +0.009 at 98.5 s, +0.002 at 100 s, 0.000 at 101.5 s (beaker xy (0.888 to 0.911, 0.753 to 0.773), over the true plate edge); the planned line at that horizontal progress was about +0.027 to +0.035; so 28 to 34 mm below it. Contact from 98.6 s (peak 40 N, from m21's recording).
- Same pattern in the normal run m22: left arm steps 0.0004 to 0.0013 rad per tick with the asked command 0.11 to 0.28 rad ahead during pick up, carry and lowering (checked pairs head_bracket_plate|left_link1_3, hotplate|left_link4 with shortfall up to 53 mm in the carry). Home move in m19: 89.8 to 100.9 s, m22: 89.8 to 101.1 s.

**Q3 (carry path from m22, m19; beaker bottom above the believed plate top, margin 77.5 / 76.5 mm):**

| time m22 (s) | bottom above plate top (m) | distance of beaker axis to believed / true plate edge (m) | clearance to the full margin (m) |
|---|---|---|---|
| 70.1 (at the pick spot) | -0.068 | 0.087 / 0.111 | -0.146 |
| 73.5 (lifting) | -0.015 | 0.085 / 0.110 | -0.093 |
| 75.0 | +0.044 | 0.085 / 0.110 | -0.033 |
| 78.0 | +0.037 | 0.020 / 0.044 | -0.041 |
| 81.0 (over the plate) | +0.038 | 0 / 0 | -0.040 |
| 82.5 | +0.014 | 0 / 0 | -0.063 |

Full-margin reach 0.119 m (41 mm swept radius + 77.5 mm). m19 is the same within 5 mm. With the filter's own margin (0 for the hotplate) all rows clear by +35 to +45 mm over the plate, and the pick spot is outside the 41 mm reach.

**Proposals (not built):**
1. Margin reading for the route check: keep the sd term for the horizontal reach, drop it from the vertical clearance (the sd is a horizontal sd; the plate top height is not uncertain by 3 x 21 mm). That gives needed pad z 1.0905 with a reach of 115.5 mm and would pass home by 0.2 mm, too thin to trust alone; or keep the filter's own margin (as built, hotplate 0), which passes by 10 mm.
2. Make the route follow its own line: the HOME move is the part that breaks the clearance, not the lift. Options: (a) stop checking only the straight line and sample the planned route through the filter's shortened step (replay the recorded asked and sent poses in the dry run); (b) give the home move a joint-space or waypoint path that stays above the plate until the beaker is past the plate edge (extra waypoints, needs your numbers); (c) slow the asked command so it does not run 0.4 to 0.6 rad ahead of the arm (the asked speed 0.12 m/s is far above what the filter lets through, 0.015 m/s).
3. Fix the cause of the creep, which is the left shoulder link sitting inside its 30 mm margin to the head bracket plate for the whole seed 2 task (gap 17 to 39 mm); this is a stance or margin question (not the torso).
4. Reverse retrace: feasible only with the filter's own margin; it needs the recorded joint path (sent poses) to be kept during the carry and a decision on what the filter does with pairs that open on the way out and close on the way back (link 1 to the eagle camera box). It gives a way to put the beaker back near the pick spot, which the home route cannot do.
5. Pedestal: raising it to about 0.166 m would lift home's pad z to 1.155 m (arithmetic only, not run).

**Not done / uncertain:** the claim that the realized path is a joint-space chord toward a far-ahead target is inferred from the sent versus asked poses (95 to 107 mm apart), not proved by replaying the filter; the reverse retrace was judged from geometry and recorded gaps, not by running the filter on the reversed path. No simulation was run in this study.

**Needs a decision:** (1) which margin reading the route check uses (proposal 1); (2) whether the home move after a failed lowering should keep a checked path (proposal 2) or be replaced by the reverse retrace (proposal 4); (3) whether the head bracket plate margin on the left shoulder is to be examined (proposal 3).
