# Locator mid-height ray (item 2a, Dec 14 run)

Branch p2a-locator-ray (from main 9bdec34). Decided by David 2026-12-14: for a known object kind, the box-centre ray meets the plane raised by half
the catalogue height; the base is that point dropped by half the height (row M700). Rows M700 to M702 (M701, M702 are PROVISIONAL build choices).

## What changed

| File | Change |
|---|---|
| src/perception/locator.py | `locate(..., object_height_m=0.0)`: the ray meets surface_z + h/2; the base is the hit with z = surface_z; sigma and grazing angle use the raised plane. `known_height(kind)` reads OBJECT_CATALOG (beaker 0.10 m). With h = 0 the code path is the old one. |
| src/perception/source.py | `_sighting`: the beaker's catalogue height is passed explicitly to both the hotplate and bench tries and to the steady-offset floor. Unknown kinds pass 0 (unchanged). |
| experiments/perception_locator_test.py | New checks only (existing checks untouched): known_height; noise-free mid-height recovery < 1 mm for top-down, 30 and 60 deg pitch (the old answer is off by 1.76 cm there); sigma on the raised plane; unknown kind unchanged. |
| experiments/locator_midheight_check.py | New. Views = the diagnosis's handoff seeds 1 to 3; before = support-plane ray (today's path), after = PerceptionSource._sighting; noise off (exact box) and noise on (20 detector draws). |
| docs/design_plan.md, docs/mpvi_decisions.md | Section 18.3 and the 18.8 open item marked DECIDED and BUILT; rows M700 to M702. |

## Tests

- experiments/perception_locator_test.py: PASS (exit 0), all old and new checks.
- All pure perception tests (detector, fusion, locator, no_peek, shared_source, switch): exit 0 each.
- experiments/locator_midheight_check.py (run through run_capped, CAP_GB=4, log data/logs/locator_midheight_20261214_1601.log): exit 0, max difference
  between the code's base and the what-if's mid-height hit 4.2e-17 m (the code and the F7 b_mid agree).
  A first run (data/logs/locator_midheight_20261214_1516.log) gave the same numbers but failed its own cross-check: the script compared the height as well,
  and the what-if's hit sits h/2 higher. Script fixed (commit 255817d) and rerun. The numbers were identical.

## Error before and after (horizontal error to beaker_base, cm; seeds 1 to 3 = handoff views)

| View | Noise off: before | Noise off: after | Noise on (20 draws): before median | Noise on: after median | Noise on: after max | Misses |
|---|---|---|---|---|---|---|
| handoff_seed1 | 4.71 | 0.81 | 4.31 | 1.43 | 2.60 | 0 |
| handoff_seed2 | 5.84 | 0.53 | 5.28 | 1.60 | 3.09 | 0 |
| handoff_seed3 | 3.94 | 1.14 | 3.58 | 1.49 | 2.90 | 0 |

Noise off, after: 0.53 to 1.14 cm, inside the 0.3 to 1.5 cm range of the F7 what-if. Noise on, after: medians 1.43 to 1.60 cm; seed 2 is 0.1 cm above
1.5 cm, the others are inside. The spread is the detector's own noise (steady offset, wobble, blur), not the geometry.

## Existing checks that now differ by design (not edited)

- experiments/ray_whatif_study.py, check "today's locator path equals PerceptionSource._sighting" (max_diff_today_vs_psrc_sighting_m < 1e-9): its "today"
  is the support-plane ray, and _sighting now applies the raised plane, so the check fails by about 4 to 8 cm. Not run (not needed for the new check; a run
  would need a sim slot). The what-if's b_mid column is the same as the code now (verified by the new check script).
- experiments/perception_bias_diagnosis.py: its "today" column is the old path reimplemented; its numbers are unchanged. Its _sighting call only fills a
  report column.

## Needs a decision (David)

1. Whether the 0.3 to 1.5 cm target is the bar for the noise-on case: seed 2's noise-on median is 1.60 cm. The noise-off case meets the range. ACCEPTED 2026-12-15 (David, Dec 14 evening, item 11; M779): the 1.60 cm stands.
2. M701 (catalogue height as the known-kind source) and M702 (the same raised plane for the hotplate test and the floor): PROVISIONAL build choices.
3. The F7 what-if's psrc check (above): whether to retire it or point it at the new path. ACCEPTED 2026-12-15 (David; M779): the script is unchanged and its self-check fails by design.
4. Bottom-edge option (the box's bottom row) stays unbuilt; it was the alternative in the 18.8 open question.

Default runs are unchanged: PERCEPTION_CFG source stays "sim_truth", and locate() is not called on that path.
Nothing pushed. Commits: see the progress log.
