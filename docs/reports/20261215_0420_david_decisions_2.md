# David's decisions, second list (Dec 14 late evening)

Verbatim, as received by the run manager on Dec 15 ~04:20 UTC. Every decision gets a row in docs/mpvi_decisions.md in the commit that implements it.

1. NECK WHILE DRIVING: tighten the safety filter's left_link1_2 and right link2 shapes (e.g. two capsules each) so they still FULLY ENCLOSE the meshes (prove it: max mesh point outside = 0), then rebuild the zombie-pose safe-angle table. The navigation code commands the neck while driving: aim it at the bench, or at the viewpoint plan's next target once 5d exists. Report whether the working pose (pan 0, tilt 50) is now inside the table and the bench share the camera sees during the approach. This changes filter behaviour everywhere: report which tests and baselines change, do not edit expectations.

2. NAV-76 (unseen space while lost): keep "unseen = blocked", but only for space the UPPER BODY would actually sweep during the move. The lidar covers floor level all around. The robot looks around by turning in small steps toward where the camera has just looked, so the arms only sweep into seen space. Pick the study option (A1-A4) that matches, or report if none does. Run the camera check ONLY WHILE STOPPED (option C: removes the turning false blocks). Diagnose start 25 separately, read-only (option D). Rerun the 30 lost starts; target ~28/30 with 0 false confidence.

3. 3e PLANNED/ALARM BENCH DISTANCE: SHELVED. Do not merge p3e-build's values. Keep the creep's "within 10 mm of the parking pose" stop. In the 3h 30-layout rerun, log the TRUE pose beside the estimate and every localizer update, and report sigma of arrival error and of estimate jumps plus overshoot. Drive alarm 50 mm unchanged.

4. SAFETY-FILTER BRAKING (4a): measure, in the sim, the arm's achievable deceleration and jerk (per joint and at the hand); set the filter's braking constants to about 80% of that (PROVISIONAL); keep the 0.20 m/s hand cap. Rerun seed 1 PLACE OVER and report the new hold distance, release speed and OVER duration.

5. DETECTOR KINDS (2c), all approved:
   - Detect ALL known kinds: beaker, hotplate, stools, chairs, test-added objects.
   - Loose furniture and test objects enter the world model as their own entries; detections of map fixtures are logged only.
   - Hotplate: locate with a geometric correction from its catalogue size (flat box, top face seen).
   - Objects resting on the hotplate use the hotplate top as their resting surface (from the world model), not the bench.
   - One box per object (no merging of two objects of one kind).
   - Hotplate noise = beaker values without the glass term (PROVISIONAL).

6. CHECK ORDER LINE (1a): print the computed order only in analysis mode or on request, so normal outputs stay byte-identical; then rerun the byte check.

Final chat message as before (plain summary first, ALL technical info in one block at the end, Needs a decision list, remind David to push main).
