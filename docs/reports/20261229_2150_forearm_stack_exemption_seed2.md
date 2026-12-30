# The forearm joins the support-stack exemption: seed 2 once (rows M1095, M1096)

Written 2026-12-29, 9:50 pm EST, on branch hotplate-camera. No push, no merge. Seed 2 once, `filter_from_measured` OFF (so this change is seen alone), tag m16 (data/m7/m16_seed2, recording run_20261230_023421.npz). Compared with m12 (same code except the forearm change, same seed).

## Plain summary

**The change (row M1095).** During a pick or place the forearm (links 5 and 6) is now treated like the wrist, hand, fingers and held beaker: against the surface being picked from or placed on (and the lower surfaces of its support stack) it has no margin, no stop and no push, all the way to contact. The existing zone speed limit (0.04 m/s at the tool point) applies while any of these parts, now including the forearm, is inside the surface's danger zone (10 mm + 3 sd = 74.5 mm for the hotplate). It replaces the Dec 27 forearm exclusion. The elbow (link 4), the upper arm (links 1 to 3), the uncertain neighbours (they keep the old list without the forearm), fixed furniture outside the stack, the time window and every number are unchanged.

**The result on seed 2: the place now succeeds.** It was a stall with the forearm still held out by the margin in m11 and m12.
- **DOWN gets down.** DOWN took 1.4 s (82.1 to 83.5 s) and ended when the hand was blocked at z 1.0839 m, against its target z 1.0849 m (1 mm). The beaker's base was 0.1 mm above its resting height when the gripper opened. In m12 DOWN stalled for 4 s and never got down.
- **The place succeeds.** The success check says SUCCESS, place offset 8.4 mm: the beaker ends at (0.8055, 0.6664 m), the plate centre is (0.8000, 0.6600 m), and the whole base disc is on the plate (room to the plate edge 34.5 and 33.6 mm). The release was gentle: 0.1 mm above the plate, 0.07 m/s at first contact, peak beaker-plate force 0.87 N (m10 had dropped it from 50 mm at 71 N). No second hotplate track formed. Everything before the place (the first arm move and the pick, up to 76.6 s) has the same phase timing as m12 (the filter statuses differ only in pick IN, see below).
- **The forearm.** Its closest TRUE distance to the hotplate was 64.0 mm (link 5) and 64.6 mm (link 6), at 84.4 to 84.5 s, as the hand opened and lifted. It never came close to contact: there was no forearm contact with the hotplate or the bench, so no contact force. So the exemption was used (the filter-side gap to its estimated hotplate went down to 28.3 mm for link 6 and 30.2 mm for link 5, far inside the 74.5 mm margin, with no push), but the forearm did not need to go near contact for this place.
- **The forearm's speed inside the zone.** It is not limited itself: the 0.04 m/s limit caps the tool point, and the forearm's body speed follows from it. In the zone (true distance under 74.5 mm) the forearm's body speed had a median of 7 mm/s (link 5, 133 samples) and 8 mm/s (link 6, 123 samples). **It was above 0.04 m/s in a few moments, all in the last 0.2 s of DOWN, as the hand landed:** link 5 on 6 samples between 82.94 and 83.07 s (largest 0.045 m/s) and link 6 on 7 samples between 82.99 and 83.15 s (largest 0.064 m/s). The wrist (link 7) did the same on 19 samples (82.67 to 83.15 s, largest 0.066 m/s); in m12, where DOWN stalled, the wrist stayed under 0.034 m/s. The speeds are the simulator's true body speeds sampled every 4th tick; the filter's limit is on the tool point's speed from the commanded profile, and the arm's motion can overshoot it for a moment as it lands (it did so for the wrist before this change too, only that m12 never landed).

**Anything elsewhere that differed.** The filter's worst pair during DOWN is now the ELBOW (link 4) against the hotplate (172 of 211 ticks, gap 74.9 to 78 mm, KONG_PUSH 169): the elbow still has the full margin, as decided, and it is now the part that pushes. With the forearm exempt, the push in the place OVER was 695 ticks (m12: 1166) and the HOME move 1100 (m12: 1233). Pick IN (the forearm is now exempt from the bench too): 193 pushes (m12: 271) but 56 shortened steps (m12: 5); the other pick phases have identical filter statuses.

## Results (m16 against m12)

| | m12 | m16 (forearm exempt) |
|---|---|---|
| outcome | FAILURE, place offset 119.74 mm, overhang 53.3 mm | SUCCESS, 8.4 mm, fully on the plate |
| place DOWN | 85.1 to 89.1 s, stalled (hand 52 mm short) | 82.1 to 83.5 s, landed 1 mm from target z |
| filter status in DOWN | KONG_PUSH 601 (worst pair link 6, filter gap 17.4 mm) | PASS 42, KONG_PUSH 169 (worst pair link 4, gap 75 to 78 mm) |
| true link 6 distance to hotplate in DOWN | 89.3 to 101.6 mm (median 100.9) | 65.7 to 88.6 mm (median 80.2) |
| source command ahead of the arm in DOWN (max joint) | 0.297 rad median | 0.079 rad median (0.110 max) |
| forearm closest true distance | not measured (link 6 89.3 mm) | link 5 64.0 mm, link 6 64.6 mm |
| contact | beaker 45.4 N peak on the plate (HOME) | forearm none; beaker on the plate 0.87 N |
| release height / speed at first contact | not reached (dropped later) | 0.1 mm / 0.07 m/s |
| second hotplate track | none | none (0 looks under 100 after 80 s) |
| hotplate moved | 0.11 mm | 0.022 mm |

## Tests

safety_filter_neighbours_test (the quickest existing filter test covering the changed code: touch.py pair rules and the surface exemption), forearm change on, filter_from_measured off: exit 0, all 19 checks passed, 5.2 s, peak 2.76 GB, log data/logs/m1095_neighbours_test_0216.log. It has one check on the forearm (d), "the left forearm still has margin as a NEIGHBOUR", which still holds because the neighbour list is unchanged. No existing test checks the forearm against the support stack (before or after): none was written (light testing only). Not run: the other safety filter tests (no full suite).

## Needs a decision (David)

1. **The forearm's own speed is not limited** (the 0.04 m/s limit caps the tool point). It briefly reached 0.045 (link 5) and 0.064 m/s (link 6) in the last 0.2 s of DOWN. Same as the wrist, which reached 0.066. Whether to limit the forearm's own speed too (a rule choice, not built) or accept this.
2. The pick failure risk of one seed: this is one run (seed 2). Seeds 1 and 3 were not run (light testing only).
3. The elbow now does the pushing in the place DOWN (172 ticks, gap 75 to 78 mm): decide whether the elbow should stay at the full margin (as decided now).
4. A test for the forearm in the stack exemption (no existing test covers it) could be added.

## Taste and design decisions I made (options considered)

1. A second list `SURFACE_STACK_EXEMPT_PARTS` (old list plus link5, link6) instead of adding the forearm to `SURFACE_EXEMPT_PARTS`, so the uncertain-neighbour rule keeps its old parts as decided ("neighbours stay").
2. The forearm is the shape parts link5 and link6 (the filter's own categories: SF-28 forearm = links 5, 6); alternative: link 4 too (elbow) was explicitly excluded.
3. The exemption statistics (top_in_zone) now include the forearm's points (a side effect of the part classes).
4. The seed run went in a new folder with the switch off; the lead-trial rerun m17 was run first, with the forearm change switched off in my throwaway observer so the two do not mix.

## Files

Code: commit 500bdef8 (src/safety_filter/config.py, touch.py, surface_exemption.py; row M1095). Scripts: docs/reports/20261228_build_task2_data/forearm_check.py, cmp_m12_m13.py.
