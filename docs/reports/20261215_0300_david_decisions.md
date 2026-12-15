# David's decisions on the "Needs a decision" list (Dec 14 evening)

Verbatim, as received by the run manager on Dec 15 ~03:00 UTC. Workers implement from this text; every decision gets a row in docs/mpvi_decisions.md in the commit that implements it (record-only decisions in a docs commit).

1. LOST STARTS (3g): already sent; no change. Depth-check values stay PROVISIONAL.

2. ROUTE FOLLOWER (3a/3b/3c):
   - The S-shaped creep-in may angle the base up to 5 deg. If that is too complicated or does not work, the robot may instead pivot slightly at a point that yields the right final pose.
   - Change nav_follow_test check 6 to expect follow ON (approved).
   - Heading-aware planner becomes the default (follow tests 14/14).
   - Back-off trigger 5 mm / 0.10 m stay PROVISIONAL.
   - Merge p3b once the localizer pipeline test result on main is in: if main fails the same way, merge and note it; if the follower causes the 7/14, diagnose read-only and report before merging.

3. NECK:
   - Neck moves continuously while driving, clamped to the safe-angle table for the zombie pose, pan-body pair EXCLUDED (already never-close, M470).
   - The neck moves only while the arms are still. If it stops at a non-default angle before the arms move, pass that angle to the safety filter as a fixed value (no live neck tracking, no RobotState redesign beyond that).
   - Leave the link1_2 / link2 capsule shapes as they are.
   - Neck range level to 82 deg down stays PROVISIONAL. Fix the stale docs: the "10 deg up" line (M580) and docs/TODO.md lines 20-21 (older SO-101 neck).

4. ARM REACH (1d): quick score hard reach limit 0.745 m (kinematic); soft preference starting at about 0.65 m (PROVISIONAL), lower score out to 0.745 m; replace the 0.634 m elbow limit. Leave the grasp sampler pool as is; record its 0.665 m limit. (Feeds 5b.)

5. TRANSIT VIEW (1c): occlusion limit 40% (update the plan's 5%); do not count the HELD beaker during carrying (hotplate still counts); a stalled TIMEOUT counts as a FAILURE in transit check 15 (approved expectation change); read-only diagnosis of the place stall (hand 50 mm off its waypoint). MSAA OFF for the visibility check's label image only; normal camera images unchanged.

6. LEAN (3f): not a limit (the sim is the whole world); keep current NAV_CFG speeds; no further sweep. Beaker slip (gripped, not welded) and the carry-pose arm stall are deferred to the carrying work.

7. TEST SUITE (4b): adopt the 65-test quick set for daytime runs, full suite overnight. In the final message, explain in plain words each proposed retirement/merge/trim (what it protects, why safe to drop), the M536-M538 expectation changes (before/after, why), the known-failing list, and the runner header change. Decide nothing; do not diagnose failing tests in this run.

8. LOCATOR (2b): coefficient 0.25 PROVISIONAL; defer 2-D fusion covariance, occlusion term and angle-dependent bound. Phantom ("ghost") check deferred to a later session.

9. DEPTH (2f): use the sim's direct depth image with realistic added noise instead of stereo from rendered image pairs. No camera-model or glass changes now.

10. TEST RUNNER (1b): median of last 5 passes; a test with no history uses the M630 timing table if listed, else 1 h; a HUNG test is marked and the run continues within the memory rules (does not stop the run).

11. SMALL ITEMS: camera log stays per tick (1f); exact-check order details accepted (1a); furniture-tally short sim run APPROVED (4c); Oct 20 recording: ignore, drop from the list; 2a seed-2 1.60 cm and the F7 what-if script's self-check accepted, script unchanged.

Final chat message as before (plain summary per item first, ALL technical info in one block at the end, Needs a decision list, remind David to push main).
