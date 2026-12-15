# Filter arm shapes tightened (left link 1, both link 2) and the zombie-pose neck table rebuilt (Dec 14 run, item 1; rows M800, M801)

Date: 2026-12-15, about 07:45 UTC. Branch p-filter-shapes (worktree /home/vboxuser/projects/ot-pfs, from main dbbc47e). Not merged, not pushed. Every value PROVISIONAL.
Commits (this branch): 25e6e6e progress; 171d98e WIP tools and table script; f30962b WIP shapes, table, rows M800/M801, design plan; 714037f progress. The final commit of this report is listed in docs/progress.md.

## Headline

- **Shapes tightened, enclosure proven.** Left link 1: the middle capsule (left_link1_2, radius 45.4 mm) is replaced by two (13.7 mm and 6.6 mm). Link 2 on both arms: one capsule (49.2 mm) replaced by two (36.3 mm and 49.0 mm). Left link 2 is the mirror partner with the same definition, so it changed too; right link 1 has its own definition and did not change. Every mesh vertex of links 1 to 6, both arms, is inside the union of its capsules: max outside 0.000000 mm (exit 0).
- **Capsule volume:** left link 1 2985 to 1955 cm3 (-35 %); left and right link 2 1628 to 1509 cm3 (-7 %).
- **The working pose (pan 0, tilt 50) is still NOT inside the table.** Allowed pans at 50 deg: [-90, -59] and [60, 90] (was [-90, -59] and [66, 90]). The clamp's nearest allowed pan is still -59, so the clamp command at the working tilt does not change. The 3g bench-share numbers (report 20261214_2312_3g_camera_wiring.md, section D) are therefore still the ones for the clamped pose (-59, 50).
- **Tilts 75 to 82 deg are still closed** (no allowed pan). The smallest gap there rose from -1.36 mm to 18.6 mm at 82 deg, and the limit is now the left shoulder mount (a single capsule, not changed; see Needs a decision 2).
- **Tests: 14 of the 17 safety_filter tests of the runner pass, and the 3 guard/clamp tests pass (neck_drive_clamp_test, camera_position_check_wiring_test, four_doors_guard_test).** Three safety_filter tests fail as direct consequences of the shape change, and safety_filter_sequential_push_test fails on a saved output (their expectations were not edited): safety_filter_braking_e_test (never-close count), safety_filter_resolver_test (one SHAPE_RECHECK case), safety_filter_neck_margin_test (7 checks built on the old left link 1 bulge). The two big tests: safety_filter_spec_test passes; safety_filter_sequential_push_test fails (one saved-output check and the resolver test it calls).

## 1. Method

- The committed file was patched, not rebuilt. tools/build_filter_shapes.py does not reproduce the committed multi-capsule arm shapes: with the current code, left link 3, left link 5, right link 1 and right link 5 come out different from the file (run log data/logs/pfs_repro_20261215_0327.log, output deleted; the refactor in that run was logic-neutral). This is pre-existing and reported, not fixed here.
- tools/patch_filter_links.py: copies every entry verbatim except the changed links. Left link 1: the residual mesh points (mesh vertices outside left_link1_1 and the old left_link1_3, 7 of 179) are split into two capsules (fit_two_guarded: each part at least max(3 points, 5 percent), least total volume). Link 2 both arms: fit_two_guarded on all mesh vertices of the link. All fits use ALL collision-mesh vertices in the link body frame (the link is rigid to its body), so each new union encloses its own points by construction.
- Never-close pairs: merged list 377 to 431 pairs, plain list 184 pairs. Pairs of the changed links carried to the new capsules by geometry (same real geom). Stamps recomputed (never_close_fingerprint, shapes_fingerprint). The loader accepts the file (tests below).
- Shapes file: written as data/safety_filter/robot_shapes_new.json, checked, then renamed over robot_shapes.json (temp + rename at each step).
- Neck table: experiments/neck_allowed_angles.py, same method, now taking --shapes and --out and matching the arm shapes by part name (shoulder_mount, link1, link2, link3), so the new capsule ids do not drop pairs. Control: on the OLD file the script reproduces the committed table exactly (both variants, every tilt; data/camera_head/neck_allowed_angles_oldshapes_check.json).

## 2. Enclosure proof (experiments/filter_shape_enclosure_check.py)

Max distance of any collision-mesh vertex outside the union of the link's capsules (link body frame; 0 = inside; tolerance 1e-9 m). Output: data/camera_head/filter_shape_enclosure_20261215_0530.json (git-ignored).

| side | link | mesh vertices | old capsules | old max outside (mm) | new capsules | new max outside (mm) | changed |
|---|---|---|---|---|---|---|---|
| left | 1 | 179 | 3 | 0.000000 | 4 | 0.000000 | yes |
| left | 2 | 137 | 1 | 0.000000 | 2 | 0.000000 | yes |
| left | 3 | 1571 | 2 | 0.000000 | 2 | 0.000000 | no |
| left | 4 | 11405 | 1 | 0.000000 | 1 | 0.000000 | no |
| left | 5 | 7514 | 2 | 0.000000 | 2 | 0.000000 | no |
| left | 6 | 302 | 1 | 0.000000 | 1 | 0.000000 | no |
| right | 1 | 179 | 3 | 0.000000 | 3 | 0.000000 | no |
| right | 2 | 137 | 1 | 0.000000 | 2 | 0.000000 | yes |
| right | 3 | 1571 | 1 | 0.000000 | 1 | 0.000000 | no |
| right | 4 | 11405 | 1 | 0.000000 | 1 | 0.000000 | no |
| right | 5 | 7514 | 2 | 0.000000 | 2 | 0.000000 | no |
| right | 6 | 302 | 1 | 0.000000 | 1 | 0.000000 | no |

All new link shapes enclose: True. Shapes not on a changed link identical in both files: True (44 shapes). Left link 1 entries 1_1 and the old 1_3 (now 1_4) keep their values (only the id and note differ). Changed ids: left_link1_2 and left_link1_3 (new pieces), left_link2 and right_link2 (replaced by _1 and _2).

Note: the old file's "max outside" is also 0 (the old fits enclosed their meshes too). The change is the size of the capsules, not the enclosure.

## 3. Gaps at the worst neck poses, and the zombie-pose table

Smallest gap between the neck's moving shapes (head_pan_part, head_tilt_bracket, eagle_cam_body_box) and the arm's shoulder and upper-arm shapes, arms at the zombie pose, variant without the pan-body pair, 30 mm margin.

Worst pose, 82 deg below level (the table's top):

| file | pan (deg) | smallest-gap shape pair | gap (mm) |
|---|---|---|---|
| old | +31 | left_link1_2 vs eagle_cam_body_box | -1.36 |
| new | +36 | left_shoulder_mount vs eagle_cam_body_box | +18.63 |

The per-tilt worst gap (smallest over all pans), old vs new, variant in force:

| tilt (deg below level) | old worst gap (mm) | new worst gap (mm) |
|---|---|---|
| 0 | 32.1 | 32.1 |
| 10 | 30.0 | 30.0 |
| 20 | 26.9 | 28.1 |
| 30 | 22.4 | 26.6 |
| 40 | 17.6 | 25.5 |
| 50 (working) | 12.7 | 24.8 |
| 60 | 8.0 | 24.5 |
| 65 | 5.7 | 24.5 |
| 70 | 3.5 | 24.0 |
| 74 | 1.8 | 22.2 |
| 75 | 1.4 | 21.7 |
| 82 | -1.4 | 18.6 |

The right side's worst pose (pan -52 at 82 deg in the 2233 report) was not recomputed separately: the table only keeps the smallest over both sides. The changes on the two sides act together.

Allowed pan intervals (deg, inclusive), variant in force:

| tilt | old | new |
|---|---|---|
| 0 | [-90, 90] | [-90, 90] |
| 10 | [-90, -41], [-37, 38], [43, 90] | same |
| 20 | [-90, -57], [-14, 16], [59, 90] | same |
| 30 | [-90, -61], [-3, 4], [62, 90] | same |
| 40 | [-90, -61], [63, 90] | same |
| 45 | [-90, -60], [63, 90] | [-90, -60], [62, 90] |
| 50 (working) | [-90, -59], [66, 90] | [-90, -59], [60, 90] |
| 55 | [-90, -57], [70, 90] | [-90, -57], [58, 90] |
| 60 | [-90, -61], [77, 90] | [-90, -55], [56, 90] |
| 65 | [-90, -67] | [-90, -63], [65, 90] |
| 70 | [-90, -72] | [-90, -72], [73, 90] |
| 74 | [-90, -84] | [-90, -84], [86, 90] |
| 75 to 82 | none | none |

Summary: tilts with any allowed pan 75 of 83 in both (unchanged); allowed (tilt, pan) cells 6002 to 6467; 34 tilts changed. With every pair counted (comparison variant): 0 tilts allowed, as before. The working pose is outside in both. The clamp (src/neck_drive.py) at tilt 50 moves pan 0 to -59 in both tables.

## 4. Tests (run through experiments/run_capped.sh; logs data/logs/pfs_m800_*_20261215_0616*.log)

Small tests (the 17 safety_filter tests of the runner and the 3 guard/clamp tests): one job, CAP_GB=4 (log data/logs/pfs_m800_tests_20261215_0616_run.log, summary data/logs/pfs_m800_tests_20261215_0616_summary.txt).

| test | exit | what changed |
|---|---|---|
| safety_filter_shapes_test | 0 | none |
| safety_filter_distance_test | 0 | none |
| safety_filter_plugin_test | 0 | none |
| safety_filter_sleep_mask_test | 0 | none |
| safety_filter_link_rules_test | 0 | none |
| safety_filter_gap_rule_test | 0 | none |
| safety_filter_structure_test | 0 | none |
| safety_filter_braking_test | 0 | none |
| safety_filter_braking_b_test | 0 | none |
| safety_filter_braking_c_test | 0 | none |
| safety_filter_braking_d_test | 0 | none |
| safety_filter_braking_e_test | 1 | FAIL "the list holds 377 pairs (366 - 11 old camera body + 22 neck)": the list now holds 431 pairs after the carry by geometry (the count expectation is 377) |
| safety_filter_never_touch_test | 0 | none |
| safety_filter_touch_test | 0 | none |
| safety_filter_resolver_test | 1 | FAIL SHAPE_RECHECK: the forced case gives SHORTEN_ZERO, not the shape re-check. The fixture (left_hand_at_y_shoulder_still) relied on the old link 1 contact with the neck camera box |
| safety_filter_kong_style_test | 0 | none |
| safety_filter_neck_margin_test | 1 | 7 FAIL: the fixtures expect left_link1_2 (the old bulge) inside the margin of the eagle camera box (the new left_link1_2 is 85.2 mm away), and the old left_link1_3 (now left_link1_4) inside the margin of the head bracket plate (54.5 mm away) |
| neck_drive_clamp_test | 0 | 7 PASS (table read from the new file) |
| camera_position_check_wiring_test | 0 | RESULT PASS |
| four_doors_guard_test | 0 | none |

No expectation was edited. Big tests (run after the small ones, CAP_GB=6, headroom 0.5, alone in its job; log data/logs/pfs_m800_big_20261215_0641_run.log):
| test | exit | what changed |
|---|---|---|
| safety_filter_spec_test | 0 | none (the job was admitted at 08:27 UTC after 1 h 46 min in the queue; peak RSS 2.86 GB) |
| safety_filter_sequential_push_test | 1 | 41 of 43 checks ok. FAIL shoulder_vs_box_shortening: the output differs from the saved one by 2.4e-4 rad (expected within 1e-9): the shoulder capsules changed. FAIL resolver test exit 0: the nested safety_filter_resolver_test is the one failing above |

Not run:
- The byte check (tools/byte_check.sh, the manager's): the filter is ON in the live plug-in, so pipeline outputs may change. Not claimed.
- The 11 safety_filter_*_test files that are not in run_tests.sh: safety_filter_braking_f_test, _g_, _h_, _i_, cylinder_test, fk_test, held_identity_test, jit_test, no_layered_test, object_detector_test, release_reversal_test. Not run (not in the runner's list).

## Needs a decision

1. **Accept the shape change and the three test consequences.** The expectations of safety_filter_braking_e_test (377), safety_filter_resolver_test (SHAPE_RECHECK fixture) and safety_filter_neck_margin_test (7 fixture checks) were written for the old bulged capsules. Options: (a) update those expectations to the new shapes (new counts, new fixtures); (b) keep the old shapes for those checks; (c) revert M800. Not chosen here.
2. **The left shoulder mount is now the limit at 75 to 82 deg** (gap 18.6 mm at 82 deg, pan 36; the mount is a single capsule of radius 58.1 mm). Tighten it too (e.g. two capsules, the same method), or keep the neck closed above 74 deg?
3. **Working pose still outside.** Pan 0 at tilt 50 is not allowed (allowed -90 to -59 and 60 to 90). The clamp goes to -59. Decide whether the neck may stay at -59 while driving, or the drive waits (ties to the neck route, item 3g Needs a decision 1).
4. **Mirror rule.** Left link 2 changed with right link 2 (same definition). Right link 1 has a different definition and was not changed. Confirm.
5. **Split parameters (PROVISIONAL, worker choice).** Minimum part: 3 points and 5 percent of the points; least total volume among the splits. A different rule gives different radii.
6. **Test expectations (also for safety_filter_sequential_push_test).** Besides the three above, its saved-output check (shoulder_vs_box_shortening, 2.4e-4 rad) changes with the shapes. Re-saving that reference is David's call with item 1.
7. **Build tool.** tools/build_filter_shapes.py does not reproduce the committed multi-capsule arm shapes (links 1, 3, 5 on the arms, as above). Fix the tool, or keep the patch approach.
