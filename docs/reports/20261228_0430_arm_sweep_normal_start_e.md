# Part E: what the arm sweep costs on a normal start (measured with a throwaway prototype)

Date 2026-12-28 (run 2026-12-27 22:14 to 22:18). The Dec 25 report (`20261225_1530_normal_start_arm_sweep.md`) estimated "about 11 s extra" from one start. This measures it. No repo file was changed.

## The prototype
`~/scratch/m5/e_sweep.py` (outside the repo) runs `experiments/self_orientation_turn_kind_demo.py`'s `run()` for the first 4 starts of the self-orientation study (camera on, realistic odometry, remembered pose = true pose + 0.05 m along x and 3 degrees, the demo's choice), twice each: once as main is, and once with `SelfOrientation._stepped` patched to `return self.depth is not None` (the stepped turn, with its stops and the arm sweep check, on a remembered start too). 3 min 44 s wall-clock for all 8 runs, 2.3 GB peak.

## Measured

| Start | Variant | Stops | Time stopped | Time to handover | Turned at handover | Camera renders | Final position error |
|---|---|---|---|---|---|---|---|
| 0 | as main | 0 | 0 s | 7.5 s | 113.8 deg | 4 | 0.16 cm |
| 0 | stepped | 16 | 8.0 s | 13.22 s | 78.2 deg | 109 | 0.28 cm |
| 1 | as main | 0 | 0 s | 12.0 s | 182.1 deg | 6 | 0.25 cm |
| 1 | stepped | 29 | 14.5 s | 24.34 s | 144.4 deg | 201 | 0.33 cm |
| 2 | as main | 0 | 0 s | 10.0 s | 152.8 deg | 8 | 0.34 cm |
| 2 | stepped | 15 | 7.5 s | 12.36 s | 73.0 deg | 102 | 0.37 cm |
| 3 | as main | 0 | 0 s | 5.6 s | 84.2 deg | 4 | 0.45 cm |
| 3 | stepped | 17 | 8.5 s | 14.08 s | 83.5 deg | 116 | 0.27 cm |

**Extra time to the handover: +5.7, +12.3, +2.4 and +8.5 s (mean 7.2 s, median 7.1 s).** My estimate of 11 s was too high for three of the four starts. The reason: with stops the lidar scans a still robot, so the pose becomes confident after less turning (73 to 78 deg instead of 113 to 153 deg in starts 0 and 2), which saves part of the cost of the stops. In start 3, where main already turned only 84 deg, the saving is nil and the cost is the full 8.5 s. The extra camera renders are 98 to 195 (mean 143; estimate was about 160); wall-clock for the 8 runs was 3 min 44 s, so a stepped start costs roughly 15 to 25 s of wall-clock more on this VM (estimated from the total, not timed separately). All four ended "confident", no fallback to the whole-map start, position error 0.3 to 0.5 cm in both variants, no upper-body block raised.

Limits: 4 starts, one remembered-pose offset (0.05 m, 3 deg), the demo's own path only. The demo's normal start does not exercise the remembered start's creep, later tries, face turn or retry drive, and `_stepped()` also gates those (`src/self_orientation.py` lines 659, 680 to 696, 725, 775 to 785, 901, 918), so the prototype changes them too; their cost was not measured. The prototype's check result (no block) says nothing about what the sweep would catch when something is in the way: no obstacle was placed.

## What it would change in code
One line, `src/self_orientation.py:766-772`, `_stepped()`: from `return self.depth is not None and self.remembered_pose is None` to `return self.depth is not None`. That also changes: the creep steps, the camera confirmation timing and the retry drive of a remembered start (all of them check at stops as the lost start does). Row M1048 (David, Dec 24: "only when lost") would be superseded and needs a new decision row; the tests that pin the old rule (`self_orientation_test`, the Dec 24 turn-kind demo) would have to be updated. `look_turn_step_deg` (5 deg) and `look_dwell_s` (0.5 s) are the existing numbers; the prototype used them unchanged and added none.

## For David
Whether a normal start should pay about 7 s of sim time (range 2 to 12 s, 4 starts) and about 140 extra renders for the arm sweep check, or keep the arms-at-home circle checks only.
