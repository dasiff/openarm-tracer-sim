# Place diagnosis, CAD neck, default layout (2026-12-09 16:33)

Read-only. Nothing in the pipeline, the maps or the score was changed. Decision row M526.

Episode: data/camera_head/episode_cad_20261208_2110 (the successful default-layout run with the CAD neck).
Script: experiments/place_diagnosis_cad.py. Output: data/camera_head/place_diagnosis_cad.json.

Method: the logged left-arm joints (episode_log.csv, phases "PLACE OVER", "PLACE DOWN", "PLACE BACK") go through batch forward kinematics to the pad centre
(pad offset 0.00017, 0.0, 0.0025 m in the TCP frame, from the grasp config). Positions are in the left shoulder frame (torso axes, origin at the left shoulder
mount). Each target's pad is compared with the planned place target (move_targets, same frame). The approach direction is the hand's approach axis in
the torso frame; its azimuth gives the 30 degree bin (bin k centred at k x 30 deg). Reachability is from the level-grasp reach map (data/reach_map), per bin
and in the robot-side bin (the bin used by the place rule, bin 1).

## Results

| target | phase (log) | pad, shoulder frame (m) | planned, shoulder frame (m) | tracking error | approach azimuth | bin (azimuth) | robot-side bin | level (elev) | reachable in bin 1 (robot side) | reachable in bins |
|---|---|---|---|---|---|---|---|---|---|---|
| above | 3/3 PLACE: OVER | (0.504, 0.046, -0.115) | (0.512, 0.025, -0.040) | 77.8 mm | -20.4 deg | 11 | 1 | yes (-0.8 deg) | no | 0, 10, 11 |
| set_down | 3/3 PLACE: DOWN | (0.508, 0.028, -0.126) | (0.512, 0.025, -0.140) | 14.7 mm | -20.1 deg | 11 | 1 | yes (-0.4 deg) | no | 0, 10, 11 |
| release_retreat | 3/3 PLACE: BACK | (0.464, 0.044, -0.029) | (0.442, -0.014, -0.040) | 62.7 mm | -19.9 deg | 11 | 1 | yes (1.3 deg) | no | 0, 10, 11 |

Pad position (world, planned): above (0.80, 0.66, 1.18) m; set_down (0.80, 0.66, 1.08) m; release_retreat (0.805, 0.740, 1.18) m.

Reachability per bin (level-grasp map, the three targets are the same in every bin):

| bin | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| above | yes | no | no | no | no | no | no | no | no | no | yes | yes |
| set_down | yes | no | no | no | no | no | no | no | no | no | yes | yes |
| release_retreat | yes | no | no | no | no | no | no | no | no | no | yes | yes |

## Answer

The cause is the bin choice. The place rule put the place targets in the robot-side bin 1, where none of the three place points has a reachable level-grasp
voxel. The hand actually came in at yaw -20 deg (bin 11), and bin 11 reaches all three points (the episode is the successful default-layout run).

Checked and not the cause:
- Level-grasp assumption: the approach elevation is within 1.3 deg of level at all three targets.
- Frame conversion: the set_down pad is 14.7 mm from the planned point, which is the tracking error, not a frame offset (a frame error would shift all three
  the same way; the above and release points are off by different amounts, 78 mm and 63 mm, in different directions).

Separate, not decided here: the 78 mm (above) and 63 mm (release_retreat) tracking errors are a controller or target issue, not a reachability one, because
the points are reachable in bin 11.

Fix: NOT applied (David's instruction: fix nothing). Under decision c (M523) the place voxel rule no longer applies to the score, so the choice of bin is
left to the exact check.
