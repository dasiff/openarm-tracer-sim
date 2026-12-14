# Transit crash: where the segmentation ids come from, fix A, and why the transit run fails (item 1c, Dec 14 run)

Date: 2026-12-14 22:25 UTC. Worktree `/home/vboxuser/projects/ot-p1c`, branch `p1c-transit-crash` from main 9bdec34. Decision row: M660 (fix A; no config value).
Corrects two earlier reports (see "Corrections").

## Verdict

1. **The crash is not caused by the 39 geoms the renderer leaves out.** The 35 pixels with an id the scene list does not hold are colour blends at the edges of the carry post. The render is multisampled (4 samples), so a pixel on an edge gets the average of two geom colours, and the average can be an id that no geom owns. The post is the only geom whose id has the green channel set, so its blends reach 256 + R/2, above the renderer's table (258 entries).
2. **Fix A is adopted** (`OcclusionMeter._segmentation`, `src/stance_checks.py`): the meter decodes the raw ids itself and maps them through the scene's own list; an id the list does not hold counts as nothing. The transit crash no longer happens.
3. **The transit test now runs and passes 15 of 15 (exit 0), but the episode does not complete.** The test accepts a clean stop (labelled outcome, stall reported, recovery attempted). The episode times out with the place step stalled in the transit.
4. **At the transit occlusion stance the occlusion requirement fails:** the beaker is 61.4 % hidden, limit 40 %. The left arm (link 7 and hand) hides it, with both arms at home. The hotplate is 10.9 % hidden (limit 40 %, passes).

## Step 1: trace (`experiments/segid_trace.py`, commit d38d066)

Scene: the full check's occluder model of the transit scene (295 geoms: 289 plus 6 object slots, carry post included), at the crash stance (1.14785, 0.99947, heading -2.47819 rad, pedestal 0.20277 m). One render, eagle camera, by hand (no table lookup). Output `data/logs/p1c/segid_trace_20261214_1515.json` and `.log`.

### The geoms (295 model, 257 in the render's list, table 258)

The render's list holds 256 geoms and one site entry (257 entries). The table is that list plus one (258). So 295 − 258 = 37 is a size difference, not a count of renderable geoms.

| group of absent geoms | count | why absent | drawn by default? |
|---|---|---|---|
| object slots `fc_slot_0..5` (world) | 6 | alpha 0 (the full check's unused slots) | no |
| wheel and caster contact geoms (base_link, group 4) | 6 | alpha 0 | no |
| `task_beaker_liquid` (group 4) | 1 | alpha 0 | no |
| pedestal base and top collision meshes | 2 | group 3 | no (group 3 is hidden by default) |
| `openarm_body_link0_collision` | 1 | group 3 | no |
| left arm collision meshes (link0 to link7, hand, two fingers) | 11 | group 3 | no |
| right arm collision meshes (same parts) | 11 | group 3 | no |
| `face_head` (eagle_cam_body) | 1 | group 5 | no |
| **total absent** | **39** | 13 alpha 0, 26 group 3 or more | **0 of 39** |

The robot is drawn from its visual meshes (in the list, e.g. `openarm_right_link1_visual_2`); the collision meshes are the group 3 ones. The absent geoms never reach the table or any pixel: none of the 35 unlisted pixels borders one of them.

### The 35 unlisted pixels

| raw id | pixels | rgb | what it is |
|---|---|---|---|
| 282 | 25 | (26, 1, 0) | 50/50 blend of `openarm_right_link1_visual_2` (raw 52 = (52,0,0)) and `carry_post` (raw 256 = (0,1,0)) |
| 307 | 6 | (51, 1, 0) | same form (R, 1, 0), not traced pixel by pixel |
| 268 | 3 | (12, 1, 0) | same form, not traced pixel by pixel |
| 314 | 1 | (58, 1, 0) | same form, not traced pixel by pixel |

- All 35 lie on the carry post's silhouette (rows 109 to 209, columns 241 to 286). Each has the post among its listed neighbours and at least two listed neighbours in total. The neighbouring geoms hit: `carry_post` (35), `bench_top` (25), `openarm_right_link1_visual_2` (21), `pan_servo_case_base` (6), `task_hotplate_base` (4), others fewer.
- None borders the beaker (`task_beaker_*` is not among the neighbours), so the 35 cannot change the beaker count.
- **Multisampling off** (model `vis.quality.offsamples` 4 to 0, same scene and stance): 0 unlisted pixels, highest raw id 256 (the post), table 258. So the source is the multisampled edge blend. The counts move: beaker 712 to 769 px, hotplate 4637 to 4750 px, post 2809 to 2889 px. Removing the blends at the source therefore changes the byte baselines; that is a decision (below).
- Why only the transit scene: the post is the only geom whose raw id is 256; the layouts have no post, and their highest raw id is 255 (segfix report, table 257).

## Step 2: fix A (commit c093d41, WIP; the progress and design-plan commits follow)

- `src/stance_checks.py`: new `OcclusionMeter._segmentation(r)`; `_count` takes the object id and type from it. It reads the pass the classic renderer makes (`mjr_render`, `mjr_readPixels`, flipped on EGL), sets the table from the data (at least scene.ngeom + 1, at least the highest raw id + 1), and maps through the scene's own geom list. An id the list does not hold has type −1 and counts as nothing. The flags are restored. Uses `r._scene`, `r._rect`, `r._mjr_context`, `r._gl_context` (MuJoCo 3.13.0).
- Decision row M660 in `docs/mpvi_decisions.md`. No value is set.
- `experiments/four_doors_guard_test.py`: the line numbers of the pinned `src/stance_checks.py` entries moved by +35 (the new method). Re-pinned by matching the reads in order (41 reads before and after, same text). No count changed. The guard passes.
- Equivalence of the new path with the removed classic path: 2 stances (one layout 00 candidate with a full-check record, and the crash stance without the post, where the classic path does not crash). All counts equal. The 1,028-stance comparison in `docs/reports/20261214_0221_segfix_counts.md` was of the study's copy of the same decode (0 changed counts, 0 verdict flips); the `src` copy was not repeated on those stances.

Tests (all through `experiments/run_capped.sh`, the occlusion tests are the ones that call `StanceChecks` or `OcclusionMeter`):

| test | result | budget | log |
|---|---|---|---|
| `four_doors_guard_test.py` | PASS (static, no simulation) | none needed | run directly |
| equivalence check (2 stances) | equal | CAP 4 | `data/logs/p1c/fixA_equiv_20261214_1601.log` |
| `full_check_test.py` | 32 of 32 PASS, exit 0 | CAP 6 | `data/logs/p1c/full_check_test_fixA2_*.log` (peak RSS 4.85 GB) |
| `home_pose_test.py` | 34 of 34 PASS, exit 0 | CAP 4 | `data/logs/p1c/home_pose_test_fixA_20261214_1856.log` |
| `transit_clearance_test.py` | 15 of 15 PASS, exit 0 | CAP 6, alone | `data/logs/p1c/transit_clearance_fixA_20261214_1949.log` |

- The first `full_check_test.py` run at CAP 4 was OOM-killed 20 s in (journal, 17:58:38, exit 143; its first checks passed). It needs CAP 6, as the common rules say for big tests; the rerun passed.
- Byte baselines (`experiments/baselines/`, `data/cc_baseline/`) were not run here; the manager runs `byte_check.sh`. Fix A should change nothing on non-crashing stances (see the equivalence and the F10 numbers).

## Step 3: transit run (no fix made)

### What the run does now

- The other 14 checks (geometry and the held-beaker checks) pass. Check 15 (the episode with the carry post) passes through its clean-stop clause. The episode log `data/logs/transit_episode_20261214_205234.log`:
  - plan of 4 steps; the grip check passes at t 64 s; step 2 (pick) and step 3 (go to the hotplate) end at t 70 s;
  - step 4, place on the hotplate, fails at t 73 s: `STALL: BACK (transit): the hand has stopped for 2.0 s, 50.0 mm from its waypoint, outside the 15 mm stop tolerance`; the recovery re-attempts (zombie pose, BACK, HOME) and gives up;
  - outcome **TIMEOUT**; the test records: stall reported, recovery attempted, closest approach of the post to the arms or the beaker 29.5 mm (the beaker's bottom) against 10 mm.
- So the transit run does not complete the task. The test's pass condition accepts this (labelled outcome, stall, recovery). This is a test-design question (below), not changed here.

### Why the occlusion check fails at the transit stance

The stance is the one the transit run asked the occlusion meter about (`data/logs/f10/transit_calls_20261214_000023.json`, now rejected by fix A's verdict). Measured with `experiments/transit_hide_trace.py` (commit 703af5a; log `data/logs/p1c/transit_hide_20261214_2055.log`), arms at home (the zombie pose), fingers open:

| requirement | value | limit | result |
|---|---|---|---|
| home clearance, arms | 107.1 mm | at least 20 mm | pass |
| placed beaker | 154.1 mm | at least 20 mm | pass |
| view margin | 0.230 | at least 0.10 | pass |
| beaker hidden | 61.4 % (712 of 1843 px) | at most 40 % (M382) | **FAIL** |
| hotplate hidden | 10.9 % (4637 of 5205 px) | at most 40 % | pass |

Only the occlusion requirement fails; the view and clearance requirements pass, so the occlusion meter is the step that decides.

What hides the beaker (1131 hidden pixels):
- `openarm_left_link7`: 793 px (70.1 %);
- `openarm_left_hand`: 217 px (19.2 %);
- `openarm_left_left_finger`: 11 px;
- 32 px where the scene render holds no listed geom (blend or background pixels; fix A counts them as hidden);
- 78 px from other scene objects that are in front of the beaker from this side (bunsen burner 15, safety station 11, head pan 10, lab stool 8, balance scale 5, bench 5, light fixture 4, rolling cart 4, others).

What hides the hotplate (568 hidden pixels): `openarm_left_left_finger` 480 px (84.5 %); fume hood 42; left hand 16; test tube rack 15; head pan 12.

The carry post is in both renders, so it never counts as hiding. The occlusion limit is `STANCE_REQUIREMENTS["occlusion_max_hidden"]` = 1 − 0.60 = 0.40 for both objects (M382, PROVISIONAL, David to revisit). The design plan's "at most 5 %" (§3.4 and §14.1) is out of date.

With the stance rejected, the episode goes on and picks the beaker, so the stance search used another stance; the episode log does not name it.

## Corrections to earlier reports

- `docs/reports/20261213_2236_transit_crash.md` says 38 geoms are absent from the scene (13 alpha 0, 33 group 3 or more). Correct: 39 absent (13 alpha 0, 26 group 3 or more, no overlap).
- The same report says id 282 is geom 281 (`task_beaker_wall_37`) and that geom 281 is not in the scene. Wrong: geom 281 is in the scene (30 beaker pixels). The match "id minus one = geom" is a coincidence. The cause is the blend described above.
- `docs/reports/20261214_0221_segfix_counts.md` says the 35 unlisted pixels cannot flip the verdict. Still true, and now shown: they are at the post's edge, not at the beaker's.

## Needs a decision (David)

1. **Occlusion limit.** The plan says 5 % for the beaker (§3.4, §14.1); the config and M382 say 40 % (PROVISIONAL). Which stands? Nothing changed here.
2. **Multisampling of the segmentation render.** Options: (a) keep fix A (current; the 35 blend pixels count as nothing); (b) render the segmentation with multisampling off (no unlisted ids; counts change: beaker +8 %, hotplate +2.4 %, byte baselines move); (c) keep the crash guard only. Not chosen.
3. **Transit check 15.** It accepts a TIMEOUT with a reported stall and a recovery attempt. Keep, or require a completed run? A test change; not made.
4. **The place stall.** The hand stops 50 mm from its waypoint in the transit BACK move, and recovery gives up. This is the run's next failure after the occlusion change; it needs its own look (not part of this item).
5. **The 32 pixels with no listed geom** count as hidden under fix A. Accept, or drop them from both sides?

## Not done

- Byte baselines not run (manager's `byte_check.sh`).
- Equivalence on 2 stances only (the 1,028 stances were checked on the study's copy).
- The transit run was not re-run with any change, and no run was pushed.
- The blend pixels' colours were checked as a pattern for 282 only; for 307, 268 and 314 the form (R, 1, 0) is the same but not traced pixel by pixel.
- Thirty-two of the 1131 hidden beaker pixels are not attributed to a geom beyond "no listed id"; not traced further.

## Files

- Scripts (committed): `experiments/segid_trace.py` (d38d066), `experiments/transit_hide_trace.py` (703af5a).
- Source: `src/stance_checks.py` (`OcclusionMeter._segmentation`, `_count`), commit c093d41.
- Guard: `experiments/four_doors_guard_test.py` (re-pinned, c093d41).
- Decisions and docs: `docs/mpvi_decisions.md` (M660), `docs/design_plan.md` (status markers at §3.4 and §14.1 and the transit item, 9f70540), `docs/progress.md`.
- Data (git-ignored): `data/logs/p1c/` (trace JSON and log, hide trace log, test logs, chain outputs), `data/logs/transit_episode_20261214_205234.log`.

## Commits

d38d066 (trace script), 1c550b3 (progress), c093d41 (fix A and guard), 10bb1e1 (progress), 703af5a (hide trace), 9f70540 (design plan markers), then the report commit. Not pushed.
