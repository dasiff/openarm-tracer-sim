# David's final item (Dec 14): demo video — brief, verbatim as received Dec 15 ~05:00 UTC

FINAL ITEM (David, Dec 14): DEMO VIDEO. Do this LAST, after every item that will merge in this run has merged, on main's HEAD. Read-only with respect to src/ (the overlay code may live in experiments/ or a small viewer module; no change to robot behaviour). Commit the script and the report; do not commit the video if over 20 MB (say where it is).

THE RUN
- A NEW random layout: a seed never used in any earlier run or test (say which). Normal episode, robot's own sensing and planning only: perception ON (world model is the stance search's source, NOT the ORACLE), localizer ON, route follower ON, camera check ON, neck behaviour as decided. No truth anywhere in the robot's decisions.
- If the episode fails (no stance, drive failure, pick or place failure), keep that video anyway, then try up to 2 more new seeds. Report EVERY attempt and how far each got; do not hide failures. Label the video files with seed and outcome.

THE VIDEO (low resolution is fine: about 640x480, MP4 at 2-4x speed; if no MP4 encoder is installed, write an animated GIF or a numbered PNG sequence instead; no installs)
- The real robot rendered normally (truth; allowed for a video).
- GHOST 1, "where it thinks it is": a translucent copy of the robot (base at least; whole robot if easy) at the localizer's ESTIMATED pose, one colour (e.g. blue, alpha ~0.3).
- GHOST 2, "where it plans to go": a translucent robot at the CURRENT CHOSEN STANCE, another colour (e.g. green, alpha ~0.3). When the stance search changes its choice, the green ghost jumps to the new stance and the old one fades out over about 1 s.
- The planned route drawn as a thin line on the floor; redrawn when replanned.
- A caption panel in a corner, up to 4 short lines, updated live (small font is fine; legible at 640x480):
  Line 1, PHASE and step, e.g. "LOST: turning to look (camera check: 412/450 px agree)", "LOOKING: viewpoint 2 of 3", "CHOOSING STANCE: quick score 38 candidates -> exact check #4", "EXACT CHECK: view PASS, clearance PASS, reach...", "DRIVING: following route, 1.42 m to go (curve / pivot)", "FAST CHECK while driving: 3 of 6 tests fit, all PASS", "FINAL APPROACH: S-curve, sideways error 4 mm", "PICK: reach / close gripper / lift", "CARRY", "PLACE: over / lower / release".
  Line 2, WHAT IT BELIEVES: localizer spread (e.g. +-6 mm, 0.4 deg) and whether it is confident; beaker and hotplate estimate spread.
  Line 3, VIDEO-ONLY TRUTH (labelled "truth, not used by robot"): estimate error vs true pose (mm, deg), beaker estimate error (mm).
  Line 4, EVENTS for about 2 s each: "NEW PLAN: stance changed (score 0.71 -> 0.78)", "REPLAN: route", "SAFETY FILTER slowing left arm", "CHECK FAILED: view -> next candidate", "RETRY".
  Plus sim time in the corner.
  Take every number from the logs the robot already writes; if a value is not logged, show "n/a" rather than adding new robot-side logging.
- Camera: a high three-quarter view that keeps the robot, the bench and both ghosts in frame (follow the robot if needed). Optional, only if cheap: a small inset of the neck camera's view.
- Overlays must be visual only (added to the render scene, no collision, no mass), and must not change the episode: confirm by comparing the episode log with and without the overlays (same outcome, same stance, same final poses).

RULES: run_capped.sh, alone at 6 GB (big render); Haiku workers for grunt work; no push.

In the FINAL CHAT MESSAGE add: the video path(s), seed(s), outcome of each attempt, the number of stance changes and replans seen, and one or two sentences I can use as a caption.
