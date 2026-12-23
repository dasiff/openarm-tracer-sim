"""PERCEPTION IMAGE CHECK, pure tests of the binning, coverage, resume, feasibility and partial-occluder rules (Step 3d, David, Dec 20; row M991).
No rendering, no simulator.

The harness (experiments/perception_image_check.py) is imported only for its pure helpers. Checks:
  1. band_index: the distance bands (0.4 to 1.6 m, 4 bands) and the viewing-angle bands (3 bands): the edges, the closed last edge, the outside;
  2. stratum_of: the 24 strata (4 x 3 x 2) are all reached in 24 consecutive ids, and repeat every 24; stratum_index and stratum_info are inverses;
  3. covered: the 2-D gate 2.45 sd and the 3-D gate 2.80 sd (the strict inequality at the gate, the zero sd is not covered, no sd is not covered);
  4. the gates are the 95 % lines: 2.45 is within 0.01 of sqrt(-2 ln 0.05) and 2.80 within 0.01 of sqrt(chi-square 3 dof 0.95 = 7.8147);
  5. summarize: coverage, the median error and the median of error / sd, per bin, on synthetic rows; rows that are not ok are not scored;
  6. pending_ids and done_base_ids: resumable (a base image is done when its view-A row is in the file; a view-B row alone does not count);
  7. the seeds: the image seeds (seed_base + id) are all >= 1000, so none is an episode seed (1 to 5);
  8. the summary names the two offline variants as not built;
  9. feasibility: on a synthetic camera and bench, a big bench makes every cell feasible, a bench out of reach makes every cell infeasible, the draw
     bound is respected (0 draws: nothing feasible), a feasible cell's draws land in their band; the strata are spread evenly over the feasible cells only;
  10. the summary shows an infeasible stratum as "infeasible" (not as a zero), and leaves it out of the row count;
  11. the partial occluder: the lateral offset hides the drawn share of the beaker's image width (both sides, shares 0.3 to 0.7), a far occluder hides
      nothing, and the drawn shares stay in the configured range.

Run: python experiments/perception_image_check_test.py   (exit 0 = pass).
"""

import csv
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import perception_image_check as pic  # noqa: E402
from src.task_config import IMAGE_CHECK_CFG as C  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def synth(dist, view, occ, status="ok", on_err=0.0, on_sd=1.0, off_err=0.0, off_sd=1.0, on_err3=None, off_err3=None):
    return {"dist_band": dist, "view_band": view, "occluded": occ, "moving": 0, "stratum": 0, "status": status,
            "on_err_xy": on_err, "on_err_3d": on_err if on_err3 is None else on_err3, "on_sd": on_sd,
            "off_err_xy": off_err, "off_err_3d": off_err if off_err3 is None else off_err3, "off_sd": off_sd}


def synth_geom(bench_c, bench_half, cam_z=1.35, bench_top=0.95):
    """A synthetic camera (height cam_z, pitched 50 deg below level, at the origin's x) over a bench at bench_c; the same frame conventions as the harness:
    axis = optical axis (forward), e1 and e2 = the camera's x and y axes, all orthonormal."""
    p = math.radians(50.0)
    axis = np.array([math.cos(p), 0.0, -math.sin(p)])
    e1 = np.array([0.0, -1.0, 0.0])
    e2 = np.array([-math.sin(p), 0.0, -math.cos(p)])
    return dict(cam=np.array([0.0, 0.0, cam_z]), axis=axis, e1=e1, e2=e2, z_mid=bench_top + 0.05,
                bench_c=np.array(bench_c, float), bench_half=np.array(bench_half, float), hot_xy=np.array([50.0, 50.0]))


def main():
    print("1. the bands")
    ed, ev = C["dist_edges_m"], C["view_edges_deg"]
    check("4 distance bands over 0.4 to 1.6 m", len(ed) == 5 and ed[0] == 0.4 and ed[-1] == 1.6)
    check("3 viewing-angle bands", len(ev) == 4)
    check("distance: 0.4 is band 0, 0.69 band 0, 0.7 band 1, 1.3 band 3", [pic.band_index(x, ed) for x in (0.4, 0.69, 0.7, 1.3)] == [0, 0, 1, 3])
    check("distance: the last edge 1.6 is band 3 (closed); 0.39 and 1.61 are outside", pic.band_index(1.6, ed) == 3
          and pic.band_index(0.39, ed) is None and pic.band_index(1.61, ed) is None)
    check("view: 0 deg band 0, 14.9 band 0, 15 band 1, 45 band 2, 46 outside",
          [pic.band_index(x, ev) for x in (0.0, 14.9, 15.0, 45.0)] == [0, 0, 1, 2] and pic.band_index(46.0, ev) is None)

    print("2. the strata")
    seen = {tuple(pic.stratum_of(i)[k] for k in ("dist_band", "view_band", "occluded")) for i in range(24)}
    check("24 ids give 24 distinct strata", len(seen) == 24 and pic.N_STRATA == 24, f"({len(seen)})")
    check("the strata repeat every 24 ids", pic.stratum_of(5) == pic.stratum_of(29) and pic.stratum_of(0) == pic.stratum_of(24))
    check("stratum_index and stratum_info are inverses for all 24",
          all(pic.stratum_index(**{k: pic.stratum_info(s)[k] for k in ("dist_band", "view_band", "occluded")}) == s for s in range(24)))

    print("3. the coverage gates")
    check("2-D: 2.44 sd is covered, 2.46 sd is not", pic.covered(2.44, 1.0, C["gate_2d"]) and not pic.covered(2.46, 1.0, C["gate_2d"]))
    check("3-D: 2.79 sd is covered, 2.81 sd is not", pic.covered(2.79, 1.0, C["gate_3d"]) and not pic.covered(2.81, 1.0, C["gate_3d"]))
    check("a zero sd is not covered; no sd is not covered", not pic.covered(0.0, 0.0, 2.45) and not pic.covered(0.1, None, 2.45))

    print("4. the gates are the 95 % lines")
    check("2.45 is the 2-D 95 % line (sqrt(-2 ln 0.05) = 2.4477)", abs(C["gate_2d"] - math.sqrt(-2.0 * math.log(0.05))) < 0.01)
    check("2.80 is the 3-D 95 % line (sqrt(7.8147) = 2.7955)", abs(C["gate_3d"] - math.sqrt(7.814727903)) < 0.01)

    print("5. the summary")
    rows = [synth(0, 0, 0, on_err=0.5, off_err=0.5) for _ in range(20)]               # covered, ratio 0.5
    rows += [synth(0, 0, 0, on_err=3.0, off_err=3.0, on_sd=1.0)]                      # not covered
    rows += [synth(0, 0, 0, status="miss") for _ in range(5)]                          # not scored
    summ = pic.summarize(rows)
    ov = summ["overall"]["on"]
    check("the miss rows are counted in the status, not scored", summ["status"]["miss"] == 5 and summ["n_scored"] == 21 and ov["n"] == 21)
    check("coverage 2-D is 20 of 21", abs(ov["cov2d"] - 20.0 / 21.0) < 1e-12, f"({ov['cov2d']:.4f})")
    check("median error over sd is 0.5", abs(ov["median_err_over_sd"] - 0.5) < 1e-12)
    b = summ["per_bin"]["dist_band"]["0"]["on"]
    check("the per-bin numbers equal the overall for a one-bin set", b["n"] == 21 and abs(b["cov2d"] - ov["cov2d"]) < 1e-12)
    rows2 = [synth(1, 2, 1, on_err=0.1, on_sd=1.0), synth(1, 2, 1, on_err=0.2, on_sd=1.0)]
    summ2 = pic.summarize(rows + rows2)
    check("a second bin has its own count", summ2["per_bin"]["dist_band"]["1"]["on"]["n"] == 2 and summ2["per_bin"]["occluded"]["1"]["on"]["n"] == 2)
    check("the offline variants are named as not built", summ["not_built"] == ["render-and-compare fit", "earlier-view box convention"])

    print("6. resume")
    check("pending ids skip the done ones", pic.pending_ids(5, {0, 2}) == [1, 3, 4])
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "images.csv"
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["id", "view"])
            w.writeheader()
            w.writerows([{"id": "000000", "view": "A"}, {"id": "000001", "view": "A"}, {"id": "000001", "view": "B"}, {"id": "000002", "view": "B"}])
        rows_file = pic.load_done(path)
        done = pic.done_base_ids(rows_file)
        check("a base image is done by its view-A row (0 and 1 done; 2 has only a B row)", done == {0, 1}, f"({sorted(done)})")
        check("a rerun with 4 images does ids 2 and 3", pic.pending_ids(4, done) == [2, 3])
    check("a missing file gives no rows", pic.load_done(Path(tempfile.gettempdir()) / "no_such_image_check.csv") == [])

    print("7. the seeds")
    check("every image seed (seed_base + id) for ids 0 to 9999 is at least 1000 and above the episode seeds 1 to 5",
          C["seed_base"] >= 1000 and C["seed_base"] > 5)

    print("8. the offline variants")
    check("the summary names the two offline variants as not built", pic.summarize(rows)["not_built"] == summ["not_built"])

    print("9. feasibility and the strata over the feasible cells")
    # The camera is 1.35 m high, pitched 50 deg down, the mid-height point is 0.35 m below it. A viewing cone of half angle b1 reaches the depression
    # angles 50 - b1 to 50 + b1 deg, so the horizontal distance is 0.35 / tan(depression): view 0-15 reaches 0.16 to 0.50 m, view 15-30 reaches
    # 0.06 to 0.96 m, view 30-45 reaches 0 to 4.0 m (all bands). With a big bench the feasible cells are therefore exactly these seven:
    big = synth_geom(bench_c=(1.0, 0.0), bench_half=(3.0, 3.0))
    cells_big = pic.feasible_cells(big)
    expect = {(0, 0), (0, 1), (1, 1), (0, 2), (1, 2), (2, 2), (3, 2)}
    check("a big bench: the feasible cells are the 7 the cone geometry reaches", {k for k, ok in cells_big.items() if ok} == expect,
          f"({sum(cells_big.values())} of 12)")
    far = synth_geom(bench_c=(10.0, 0.0), bench_half=(0.5, 0.5))
    cells_far = pic.feasible_cells(far)
    check("a bench out of reach: all 12 cells infeasible (no crash)", not any(cells_far.values()))
    check("the draw bound: with 0 draws nothing is feasible", not any(pic.feasible_cells(big, tries=0).values()))
    rng = np.random.default_rng(3)
    inside = True
    n_draws = 0
    for (d, v) in sorted(expect):
        for _ in range(20):
            xy = pic.draw_beaker_xy(big, rng, d, v)
            if xy is None:
                inside = False
                continue
            n_draws += 1
            mid = np.array([xy[0], xy[1], big["z_mid"]])
            vec = mid - big["cam"]
            dist = float(np.hypot(vec[0], vec[1]))
            ang = math.degrees(math.acos(float(np.dot(vec / np.linalg.norm(vec), big["axis"]))))
            inside = inside and ed[d] <= dist < ed[d + 1] and ev[v] - 1e-6 <= ang <= ev[v + 1] + 1e-6
    check("the draws of the feasible cells land in their distance band and viewing-angle band", inside and n_draws == 20 * len(expect))
    one_out = {k: True for k in cells_big}
    one_out[(0, 0)] = False
    feas = pic.feasible_strata(one_out)
    missing = sorted(set(range(24)) - set(feas))
    check("one infeasible cell removes its 2 strata (occluded 0 and 1) and no other",
          missing == [pic.stratum_index(0, 0, 0), pic.stratum_index(0, 0, 1)] and len(feas) == 22, f"({missing})")
    ids = [pic.stratum_of(i, feas)["stratum"] for i in range(44)]
    counts = {s: ids.count(s) for s in feas}
    check("the 44 images spread evenly over the 22 feasible strata (2 each) and skip the infeasible ones",
          set(ids) == set(feas) and all(c == 2 for c in counts.values()))
    check("with no infeasible cell the strata are the 24 as before", pic.feasible_strata({k: True for k in cells_big}) == list(range(24)))

    print("10. the summary shows infeasible strata as infeasible")
    inf_rows = [pic.infeasible_row(0), pic.infeasible_row(12)]
    summ3 = pic.summarize(rows + rows2 + inf_rows)
    check("the infeasible strata are listed, with the label", [x["stratum"] for x in summ3["infeasible_strata"]] == [0, 12]
          and all(x["label"] == "infeasible" for x in summ3["infeasible_strata"]))
    check("the per-stratum table shows them as 'infeasible', not as a zero score", summ3["per_bin"]["stratum"]["0"] == "infeasible"
          and summ3["per_bin"]["stratum"]["12"] == "infeasible")
    check("the infeasible rows are not counted as image rows", summ3["n_rows"] == summ["n_rows"] + len(rows2) and summ3["n_scored"] == summ["n_scored"] + 2)

    print("11. the partial occluder")
    r_b = 0.035
    frac = float(C["occluder_frac"])
    hw = 0.03
    ok_formula = True
    for hidden in (0.3, 0.5, 0.7):
        for side in (1, -1):
            bx, depth = 0.1, 1.0
            delta = pic.occluder_lateral_offset_m(hidden, side, r_b, hw, frac)
            got = pic.hidden_fraction_1d(bx, depth, r_b, frac * bx + delta, frac * depth, hw)
            ok_formula = ok_formula and abs(got - hidden) < 1e-9
    check("the offset hides exactly the drawn share (0.3, 0.5, 0.7; both sides)", ok_formula)
    check("a far occluder hides nothing", pic.hidden_fraction_1d(0.1, 1.0, r_b, 5.0, 1.0, hw) == 0.0)
    check("an occluder that covers the whole width hides all of it", pic.hidden_fraction_1d(0.1, 1.0, r_b, 0.1, 1.0, 1.0) == 1.0)
    lo, hi = C["occluder_hidden_frac"]
    check("the configured share is a range inside (0, 1), about 0.3 to 0.7", 0.0 < lo < hi < 1.0 and abs(lo - 0.3) < 1e-12 and abs(hi - 0.7) < 1e-12,
          f"({lo}, {hi})")
    rng = np.random.default_rng(11)
    draws = [float(rng.uniform(lo, hi)) for _ in range(2000)]
    check("drawn shares stay in the range", min(draws) >= lo and max(draws) <= hi)
    rng_bad = [h for h in draws[:200] if abs(pic.hidden_fraction_1d(0.1, 1.0, r_b, frac * 0.1 + pic.occluder_lateral_offset_m(h, -1, r_b, hw, frac),
                                                                    frac, hw) - h) > 1e-9]
    check("each drawn share is hidden exactly (200 draws, one side)", not rng_bad)

    print("PASS" if not FAILS else f"FAILED: {len(FAILS)} check(s): {FAILS}")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
