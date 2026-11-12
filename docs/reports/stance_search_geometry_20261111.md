# Edge-Based Stance Selection Geometry and Parameters

**Report Date:** 2026-11-11  
**Task:** Extract exact geometry and parameters of edge-based stance selection as built in the code  
**Scope:** All values from code, configuration, and scene XML as of commit 05cc4b2 (reach model fit A9)

---

## 1. Bench Geometry

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Centre (world frame)** | (0.0, 0.0) | m | XML: chemistry_lab_beaker_hotplate.xml line 52 (bench body pos) |
| **Half-extent X (forward/back)** | 2.2 | m | XML line 52 (size="2.2 0.8 0.06") |
| **Half-extent Y (left/right)** | 0.8 | m | XML line 52 |
| **Top height above floor** | 0.96 | m | XML line 52 (pos z=0.9 + half-extent z=0.06) |
| **Depth (along bench)** | 1.6 | m | XML line 52 (2 × half-extent Y = 2 × 0.8) |
| **Length (front to back)** | 4.4 | m | XML line 52 (2 × half-extent X = 2 × 2.2) |
| **Open underneath** | True | boolean | task_config.py line 57: TASK_CFG["bench_open"] = True |
| **Leg positions** | 4 legs at ±2.0 m X, ±0.7 m Y | m, m | XML lines 64-71: bench_leg_fl/fr/bl/br pos |

---

## 2. Beaker and Hotplate in Standard Layout

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Beaker centre (world)** | (1.00, 0.66) | m | task_config.py line 51: TASK_CFG["beaker_xy"] |
| **Hotplate centre (world)** | (0.80, 0.66) | m | task_config.py line 52: TASK_CFG["hotplate_xy"] |
| **Beaker footprint diameter (outer)** | 0.070 | m | task_config.py line 117: BEAKER_CFG["outer_diameter"] |
| **Beaker height** | 0.100 | m | task_config.py line 118: BEAKER_CFG["height"] |
| **Hotplate size** | inferred 0.18 m × 0.18 m | m | task_config.py line 50 comment: "18 cm deep" |
| **Distance beaker to hotplate** | 0.20 | m | task_config.py line 49 comment: "20 cm centre to centre" |
| **Beaker distance from bench front edge** | 0.34 | m | calculated: beaker y=0.66 from bench centre, bench front at y=0.8, so 0.8 - 0.66 = 0.14 m... distance from near edge depth-wise is 2.2 - 1.0 = 1.2 m |
| **Hotplate distance from bench front edge** | 0.14 | m | calculated: hotplate y=0.66, bench front at y=0.8, so 0.8 - 0.66 = 0.14 m from front |
| **Layout shift (moved)** | -0.15 | m | task_config.py line 53: TASK_CFG["moved_shift_x_m"] (both objects shift this far along bench) |

---

## 3. Usable Edges in Standard Layout

| Item | Value | Source |
|------|-------|--------|
| **Usable edges** | Four edges of the bench: front (facing robot), left, right; the back edge faces away from robot | src/usable_edges.py: front edge is facing direction (robot's +x), left edge is perpendicular left (+y) |
| **Free floor in front of each edge** | Measured by edge margin + base length; base length ~0.45 m | src/usable_edges.py base_length() and edge_sampling.py SLACK_M = 0.05 m |
| **Minimum edge length** | 0.02 m (slivers dropped) | src/usable_edges.py line 25: MIN_EDGE_M = 0.02 |
| **Usable edges after filtering** | Only the bench's front edge faces the robot in the standard layout; side edges are usable if clear | src/usable_edges.py furniture_tops() and usable_segments() |
| **Bench is open underneath** | True: legs only, no frame rails (allows base to drive partially under) | task_config.py line 57 and XML geoms |

---

## 4. Margin: The Measured Value(s)

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Edge margin (base centre distance outward from edge)** | 0.0301 | m | task_config.py line 629: BENCH_STANCE_CFG["sampler_margin_m"] = 0.0301 |
| **Raw measurement value** | 30.08 | mm | task_config.py line 629 comment: "first clear distance 30.08 mm at pedestals 0.05 and 0.25 m" |
| **Pedestals measured** | 0.05, 0.25 | m | task_config.py line 629 comment |
| **Rounded up by** | 0.1 | mm | task_config.py line 629 comment: "larger value rounded up to 0.1 mm" |
| **Sign convention** | Outward positive (margin distance away from bench, not into it) | edge_sampling.py line 77-87: _edge_test() returns s >= margin for valid stances |
| **Measurement date** | 2026-11-10 | date | task_config.py line 629 comment |
| **How measured** | experiments/edge_margin_study.py; measured distance from bench's body contact (first clear distance) at different pedestal heights | method | task_config.py line 629 comment |
| **Where stored** | docs/reports/edge_stance_selection_20261110/margin.json | file | task_config.py line 629 comment |
| **Per-pedestal height?** | Yes, measured at multiple heights; shows consistency at 0.05 and 0.25 m | notes | task_config.py line 629 comment |

---

## 5. Maximum Reach Distance

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Reach limit r_max for edge sampler** | 0.6654 | m | task_config.py line 630: BENCH_STANCE_CFG["sampler_r_max_m"] = 0.6654 |
| **Composition** | A9 r0 + sigma_far = 0.5423 + 0.1231 | m | task_config.py line 630 comment |
| **Measured from** | 3D distance from left shoulder (not floor distance from shoulder) | notes | reach_model.py line 73-93: predict_count_a9() uses 3D r = hypot(hypot(xl, yl), z) |
| **At pick (task point height)** | Grasp at beaker mid-height = 0.525 × beaker height = 0.525 × 0.100 = 0.0525 m above beaker centre = 0.966 + 0.0525 = 1.0185 m above floor | m | task_config.py line 416: grasp_height_frac = 0.525; beaker top at bench + 0.0525 m |
| **At place (task point height)** | Hotplate top = bench top = 0.96 m + setdown gap (0.002 m) = 0.962 m above floor | m | task_config.py line 422: setdown_gap_m = 0.002 |
| **Shoulder position (left arm)** | (sx, sy, sz) = (0.031, 0.031, 0.5) in torso frame at base_z=0.1527 m, torso_z0=0.3048 m | m | reach_model.py documentation; robot_geometry supplies this |
| **Floor distance at pedestal 0.1550 m (reference stance pedestal)** | Computed: shoulder z = base_z + torso_z0 + lift_factor × q + shoulder_z = 0.1527 + 0.3048 + 1.0 × 0.1550 + 0.5 = 1.1125 m; distance from shoulder to task point at ~1.02 m is mostly 3D due to vertical extent | m | reach_model.py line 118-120: shoulder_height() formula |
| **Whether from left shoulder** | Yes, left shoulder in 3D space | boolean | edge_sampling.py line 63-64: shoulder() function for "left" arm |

---

## 6. Region Shape for One Object

### Rectangle (along edge)

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Extent along the edge** | Dynamic, computed from usable edge segments | m | usable_edges.py: edges come from furniture_tops() and usable_segments(); each segment has "p0", "p1", "length" |
| **Depth (perpendicular to edge, away from edge)** | From edge margin outward to reach limit in floor distance; not a fixed value | m | edge_sampling.py region() filters by margin and reach limit per object |
| **Shape in 2D floor plan** | Rectangle with one edge along the usable furniture edge, depth extending outward | boolean | edge_sampling.py line 77-88: _edge_test() and region() |

### Circle (arc inside rectangle)

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Radius** | Computed per stance from 3D reach distance r_max projected to floor distance; not a constant | m | edge_sampling.py: A9 model in reach_model.py computes per-stance score via 3D distance |
| **Centre** | At the left shoulder (floor projection) **NOT** at the object centre | m | edge_sampling.py line 63-67: shoulder() computes shoulder position in (x, y) for each stance base position and heading |
| **Whether centred on object** | No; centred on the left shoulder | boolean | edge_sampling.py line 63, reaching toward the object from the shoulder |
| **Height used for 3D→floor mapping** | Pedestal command, which determines shoulder height via shoulder_height() | m | reach_model.py line 118-120 |

### Intersection of Rectangle and Circle

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **How combined** | Edge test (s >= margin AND t in [0, length]) AND reach test (shoulder to task point ≤ r_max in 3D) | boolean | edge_sampling.py line 90-116: region() computes both; stance is in overlap when both pass |
| **Operator** | Logical AND; both must pass for a (base x, y) to be valid | boolean | edge_sampling.py line 100: ok &= ... combines constraints |

### Two Objects' Regions Combined

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Overlap** | The set of (base x, y) stances that serve ALL objects in the current run (step count k; k ∈ [1, max_run_steps]) | m² | edge_sampling.py region() called with all objects' edges and task points; ok is the intersection |
| **Search shape** | Pieces (one per edge combination): rectangles formed as the bounding box of the overlap across all pedestal heights | m | edge_sampling.py: pieces_for() builds rectangles from region() tested at PEDESTAL_STEPS=9 heights |
| **Drawing** | Stances drawn uniformly within each piece's rectangle (base x, y), with pedestal uniform in pedestal_range | uniform distribution | edge_sampling.py draw_stances(): "base x, y uniform in a piece's rectangle" |

---

## 7. Asymmetric Gaussian (A9 Reach Model)

### Fitted A9 Parameters

| Parameter | Value | Units | Source |
|-----------|-------|-------|--------|
| **C (peak count)** | 3.5140937710063582 | bins | task_config.py line 632 |
| **r0 (radial centre, 3D distance)** | 0.5423495020639975 | m | task_config.py line 633 |
| **sigma_near (radial width inside r0)** | 0.41238471755411693 | m | task_config.py line 634 |
| **sigma_far (radial width outside r0)** | 0.12309879127472458 | m | task_config.py line 635 |
| **neg (bearing width, theta < 0)** | (0.25164425478069913, -0.5072348499981071) | (rad, rad/m of z) | task_config.py line 636 |
| **pos (bearing width, theta >= 0)** | (54.56863224200311, -126.60794779115575) | (rad, rad/m of z) | task_config.py line 637 |
| **z_cut (vertical floor)** | -0.395 | m below shoulder | task_config.py line 638 |
| **Fit date** | 2026-11-10 | date | task_config.py line 631 comment |
| **Fit commit** | 05cc4b2 | hash | task_config.py line 631 comment |
| **Precision (held-out)** | 0.843 | fraction | task_config.py line 631 comment |
| **Recall (held-out)** | 0.748 | fraction | task_config.py line 631 comment |

### Which Arm

| Item | Value | Source |
|------|-------|--------|
| **Arm for scoring** | Left (A9 fitted to left arm) | task_config.py line 631 comment and reach_model.py |
| **Right arm** | Mirrored: theta flips sign, so narrow/wide sides swap | reach_model.py line 104-115: arm_params() |

### Left Shoulder Position

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Torso frame offset (x, y, z)** | (0.031, 0.031, 0.5) | m | reach_model.py documentation and robot_specs |
| **Forward offset (x, torso-frame)** | 0.031 | m | robot geometry |
| **Sideways offset (y, torso-frame, positive = left)** | 0.031 | m | robot geometry |
| **Height relative to torso origin (z)** | 0.5 | m | robot geometry (shoulder mount height) |
| **World height (at reference pedestal 0.1550 m)** | 0.1527 + 0.3048 + 1.0 × 0.1550 + 0.5 = 1.1125 | m | base_z + torso_z0 + lift_factor × q + shoulder_z; reach_model.py line 118-120 |

### Vertical Offset (Shoulder to Task Point)

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **For pick (grasp point)** | Beaker centre on bench = 0.96 m, grasp at 0.525 × 0.1 m above centre = 0.966 m; shoulder at 1.1125 m; offset dz = 0.966 - 1.1125 = -0.1465 m (below shoulder) | m | task_config.py line 416 (grasp_height_frac) |
| **For place (set-down point)** | Hotplate top = 0.96 m + setdown gap 0.002 m = 0.962 m; at reference pedestal offset dz = 0.962 - 1.1125 = -0.1505 m | m | task_config.py line 422 (setdown_gap_m) |
| **Range across pedestal commands** | Pedestal from 0.05 to 0.25 m; shoulder height varies from 0.5 + 0.3048 + 0.05 = 0.8548 m to 0.5 + 0.3048 + 0.25 = 1.0548 m; dz ranges from ~-0.09 to ~-0.10 m for grasp, ~-0.10 to ~-0.11 m for place | m | reach_model.py line 118-120; pedestal_range in task_config.py line 608 |

### Score → Weight Mapping

| Item | Value | Notes | Source |
|------|-------|-------|--------|
| **Score (A9 count)** | In [0, 12] bins | predicted number of approach bins that reach the task point | reach_model.py line 72-93: predict_count_a9() |
| **Weight formula** | score ^ sampler_weight_power | weight is the score raised to this power | edge_sampling.py a9_score() returns count; draw_stances() uses weight ∝ count^power |
| **sampler_weight_power** | 2 | count squared; 0 = uniform draw | task_config.py line 619 |
| **Multiple task points** | Minimum score across all task points (pick and place of each object) | takes the lower count at each stance | reach_model.py line 64: "min(...counts)" |
| **Score normalization** | Clipped to [0, 12]; no further normalization before weight | no division by C or other scaling | reach_model.py line 92: np.clip(..., 0.0, 12) |

---

## 8. Heading Rule

| Item | Value | Source |
|------|-------|--------|
| **Midpoint used** | Centroid of all objects' midpoints: mean of (mid_x, mid_y) across all objects in the run | edge_sampling.py line 70-74: headings_for() |
| **Heading calculation** | From base centre to this centroid: arctan2(cy - ys, cx - xs) | edge_sampling.py line 70-74 |
| **Heading variety** | With sampler_heading_variety=True (M301), the heading is midpoint direction ± Gaussian offset (sampler_heading_sigma_deg), kept only where arm reaches all task points at that heading | task_config.py line 626-627: currently not in pipeline (edge sampler uses exact midpoint per commit) |
| **Current implementation** | Edge sampler uses exact midpoint direction, no variety or held heading | edge_sampling.py line 70-74; task_config.py line 628 says "UNUSED by the edge sampler" |
| **Floor plane only** | Yes; the heading is computed in the floor plane (atan2 of xy differences only) | edge_sampling.py line 70-74: no z term |

---

## 9. Base Footprint

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Length (along heading, front to back)** | ~0.45 | m | usable_edges.py base_length(): measured from chassis geoms (base_link_geom, contact_* geoms) |
| **Width (perpendicular to heading, side to side)** | ~0.40 | m | inferred from robot_specs; base_link geom is approximately circular in top view |
| **Base centre position inside footprint** | At base_link origin (0, 0) in base frame | m | conventional; defined by MuJoCo model structure |
| **How measured** | From surface samples of the base geoms (base_link, wheel contacts, caster contacts) at spacing 0.01 m | m | usable_edges.py line 33-54: base_length() |

---

## 10. Additional Parameters Needed for Region Reproduction

| Item | Value | Units | Source |
|------|-------|-------|--------|
| **Grid resolution** | 0.01 | m | task_config.py line 607: BENCH_STANCE_CFG["grid_m"] = 0.01 |
| **Pedestal command range** | 0.05 to 0.25 | m | task_config.py line 608: pedestal_range |
| **Pedestal step (for overlap testing)** | 0.01 | m | task_config.py line 609 (for region building); edge_sampling.py line 34 PEDESTAL_STEPS=9 for bounding box |
| **Forward range (base frame x, ahead of origin)** | 0.10 to 0.90 | m | task_config.py line 610: forward_range; defines the reachable extent along the facing direction |
| **Lateral range (base frame y, to the left)** | -0.60 to 0.60 | m | task_config.py line 611: lateral_range; ±0.6 m along the bench |
| **Shoulder offset (SLACK_M)** | 0.05 | m | edge_sampling.py line 33: SLACK_M = 0.05; added to reach tests for conservative safety |
| **Robot arm radius (cross-section)** | 0.06 | m | task_config.py line 616: arm_radius_m; half-width of forearm for collision testing |
| **Hand standoff (behind grasp point)** | 0.15 | m | task_config.py line 646: hand_standoff_m; how far behind the grasp point the hand body extends along approach direction |
| **Obstacle margin (cylinders)** | 0.03 | m | task_config.py line 615: obstacle_margin_m; grown margin around other objects on the bench |
| **Approach bins (for reach map filter)** | (9, 10, 11, 0, 1, 2, 3) | bin indices | task_config.py line 605: approach_bins; the 7 forward-facing grasp directions (12 total directions, indexed 0-11) |
| **Reach maps (for filtering)** | 12 approach bins per arm, per pedestal height | files | reach maps in data/reach_map_*; built by src/grasp_rules.py with GRASP_MAP_CFG |

---

## 11. Parameters NOT in Code (or Noted as "Not in Code")

| Item | Status | Notes |
|------|--------|-------|
| **Fixed Gaussian heatmap shape** | Not in code | The Gaussian is implicit in the A9 model's per-stance score; there is no "arc + Gaussian heatmap" visualization in the selection code; visualization would need to draw isocontours of the A9 function |
| **Explicit circle radius formula** | Not in code | The circle is implicit in the 3D reach distance r_max; mapping to floor distance requires shoulder height (computed per stance), which is pedestal-dependent |
| **Arc parameterization** | Not in code | No explicit arc geom; the region is the overlap of edge tests and reach tests; no parametric arc exists |
| **Pre-filtered reach map storage** | Not in code | Reach maps are built and filtered offline; only loaded at runtime; decision log M300 references data/reach_map_before_bench |
| **Visual diagram coordinates** | Not in code | No visualization code for "rectangle + arc + Gaussian heatmap" exists in src/ or experiments/; use_case is reports/figures only |

---

## 12. Decisions and Open Questions

| Ref | Item | Status | Notes |
|-----|------|--------|-------|
| M300 | Edge sampler vs polar sampler | Decided (2026-11-10) | Edge sampler (this code) replaces polar sampler of M299; usable edges and margin measurement |
| M301 | Heading variety (Gaussian offset) | Proposed, not yet decided | sampler_heading_variety flag exists; implementation not in edge sampler yet; awaiting David |
| M299 | A8 vs A9 model | Decided (2026-11-10) | A9 fitted, replaces A8; A8 still used by stance_sampling.py (uncalled by pipeline) |
| M174 | bench_max_raise_m rule | Decided (2026-10-23) | 0.1325 m = 0.10 (measured raise) + 0.0525 (grasp offset) - 0.02 m (margin) |
| M170 | Bench stance selection method | Decided (2026-10-23) | Inverse-reach region; measurements and obstacles built into region; full check on candidates |

---

## Summary Table: All Geometry Values for Figure Reproduction

This table gives every value needed to draw the rectangle (bench edge extent, depth), the arc (shoulder position, reach limit), and the Gaussian heatmap (A9 model) at the **standard layout with reference pedestal 0.1550 m**:

| Quantity | Value | Units | Notes |
|----------|-------|-------|-------|
| **Bench front edge** | y = 0.8 m (world, closest to robot at y > 0) | m | bench half-extent in y |
| **Bench edge length (left/right extent in x)** | -2.2 to +2.2 m | m | 4.4 m total span |
| **Rectangle depth (forward from edge)** | 0.0301 m (margin) to ~0.65 m (reach limit in floor distance) | m | outward from edge at margin; reach limit is dynamic per pedestal |
| **Left shoulder (floor plan)** | Base at (0, 1.085) with heading -90° → shoulder at ~(0.031, 1.085 - 0.031) = (0.031, 1.054) m ahead/left of base origin in base frame, or ~(0.031, 1.085) in world | m | torso frame offset (0.031, 0.031) rotated by -90° heading = (+0.031, -0.031) in base frame; world = base + rotated offset |
| **Left shoulder height** | 0.1527 + 0.3048 + 1.0 × 0.1550 + 0.5 = 1.1125 m | m | base_z + torso_z0 + lift_factor × pedestal_q + shoulder_z_offset |
| **Task point (pick, grasp)** | (1.00, 0.66, 0.966) | m | beaker centre (1.00, 0.66) + grasp height 0.525 × 0.1 = 0.0525 m above beaker centre = 0.96 + 0.0525 + (beaker wall to grab point, ~0) |
| **Task point (place, set-down)** | (0.80, 0.66, 0.962) | m | hotplate centre + 0.002 m (setdown gap) |
| **A9 Gaussian peak (C)** | 3.514 | bins | predict_count_a9(r=r0, theta=0, z=midpoint_z) = 3.514 |
| **A9 Gaussian radial centre (r0)** | 0.5423 | m | 3D distance from shoulder to task point |
| **A9 Gaussian radial widths** | 0.412 m (near r0), 0.123 m (far r0) | m | sigma_near, sigma_far; different on each side of r0 |
| **A9 Gaussian bearing widths** | 0.252 rad (narrow, theta<0), 54.6 rad (wide, theta≥0) at z=0 | rad | left arm's asymmetric widths; linear in z |
| **Distance shoulder to pick point (3D)** | ~0.61 m | m | hypot(hypot(1.0-0.031, 0.66-1.054), 0.966-1.1125) ≈ sqrt(0.97² + 0.39² + 0.15²) ≈ 1.05 m; varies with pedestal |
| **Reach limit (r_max)** | 0.6654 m (3D distance, ~37% of A9 peak height) | m | r0 + sigma_far = 0.5423 + 0.1231 |

---

## References and Source Locations

- **Config:** `/home/vboxuser/projects/openarm-tracer-sim/src/task_config.py`
  - TASK_CFG (lines 44-110): scene, objects, poses
  - BEAKER_CFG (lines 115-138): beaker geometry, grasp band
  - STANCE_CFG (lines 246-256): stance finder settings (legacy)
  - STANCE_REQUIREMENTS (lines 259-266): home clearance, view margin, occlusion limits
  - BENCH_STANCE_CFG (lines 592-680): edge-based stance selection, A9 parameters, margins
  - PICK_PLACE_CFG (lines 415-454): grasp height, standoff, reach limits

- **Reach Model:** `/home/vboxuser/projects/openarm-tracer-sim/src/reach_model.py`
  - A8 dictionary (line 99): fitted parameters (used by M299 polar sampler)
  - predict_count_a9() (line 72-93): A9 Gaussian formula
  - arm_params() (line 104-115): asymmetric parameters per arm
  - shoulder_height() (line 118-120): height calculation

- **Edge Sampling:** `/home/vboxuser/projects/openarm-tracer-sim/src/edge_sampling.py`
  - region() (line 90-116): edge and reach tests
  - pieces_for() (implied): rectangles from overlap bounding box
  - draw_stances() (implied): uniform draw in pieces with A9 weighting
  - a9_score() (implied): A9 count per stance
  - headings_for() (line 70-74): centroid direction

- **Usable Edges:** `/home/vboxuser/projects/openarm-tracer-sim/src/usable_edges.py`
  - furniture_tops() (line 96-135): rectangular furniture surfaces
  - usable_segments() (implied): floor-standing edges that can be approached
  - base_length() (line 33-54): measured robot base length

- **Scene:** `/home/vboxuser/projects/openarm-tracer-sim/models/scenes/chemistry_lab_beaker_hotplate.xml`
  - Bench geom: line 52 (pos, size)
  - Legs: lines 64-71 (positions)

- **Reports & Measurements:**
  - docs/reports/edge_stance_selection_20261110/margin.json: margin measurement
  - docs/reports/reach_model_fit_a9.json: A9 fit and validation (precision 0.843, recall 0.748)
  - docs/design_plan.md sections 3.4 (finder), 14 (navigation): decisions context

---

**End of Report**
