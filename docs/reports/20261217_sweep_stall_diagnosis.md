# Seed 3 sweep stall: read-only diagnosis (2026-12-17)

Read-only. No config value, decided constant, src/ file, or docs/mpvi_decisions.md row was changed. Scripts and outputs are under `data/safety_filter/stall_views/` (git-ignored by `data/safety_filter/*`). Logs are under `data/logs/sweep_stall_diag_20261217/`.

**Status:** steps 1, 2, 3 and 4 are done. Step 5 (replay of rounds 10/20/30) and step 6 (stop_m sensitivity) are **not run**: the replay job is blocked by the simulator memory admission (section 3). Section 5 gives what is established without them.

**Corrections to my earlier answers in this session:**
- I said the forearm was probably "pressed" on the bench. It is not. Exact clearance is at least 25 mm at every captured pose (section 1).
- I said the stall was probably a bad stance. The evidence now points at the gap rule and the hold, not at contact. The stance question stays open (section 5).
- I said the stop line and the re-check line make the outcome a coin toss. That is wrong. A sweep that stops because the worst shortfall fell under stop_m always passes the re-check. A fail needs the 10-round cap to end the sweep with a residual of stop_m or more (section 2; by the code, a natural stop should always pass).

## 1. Contact question

**Is the forearm ever in contact?** No, not in any captured pose.

Exact MuJoCo clearance (`mujoco.mj_geomDistance`, `data/safety_filter/stall_views/contact_scan.py`, log `data/logs/sweep_stall_diag_20261217/contact_scan_20261217.log`):

| Set | Forearm (left link 5 or 6) to bench_top | Forearm to beaker |
|---|---|---|
| 241 captured poses, 81.0–81.2 s (`sweep_capture.pkl`) | min 25.38 mm (t 81.193, start) | min 170.47 mm (t 81.053, after push 2) |
| Sent pose, every tick 81.0–83.7 s (`run_20261217_123040.npz`) | min 63.02 mm (t 81.347) | min 222.30 mm (t 83.693; beaker from `s3_sweeplog/episode_log.csv`, nearest sample) |

Beaker position check: at 81.5 s the episode log gives (0.99999, 0.66000, 0.95981), the same as the handoff.

**Filter gap at the start pose vs exact clearance** (`fk_vs_collision.py`, log `data/logs/sweep_stall_diag_20261217/fk_vs_collision_20261217.log`):
- The filter's gap for bench_top | left_link5_2 is 13.77 mm. The exact minimum over the link 5 geoms is 31.17 mm. The filter's shapes are larger than the real geometry, as M288 requires. So the filter is conservative: it reports a smaller clearance than the real one.
- For link 6: filter 14.89 mm, exact 25.38 mm.

**forearm_fk.py vs collision gap.** The FK estimate (lowest z of the link 5 and 6 geoms minus the bench top plane) gives −11.84 mm: the forearm sinks 12 mm below the bench top plane. The exact MuJoCo distance is positive (25.4 mm). Both cannot be contact tests. The FK is a height test only; it ignores the x-y footprint of the bench box. The exact distance is the correct one. The forearm must be horizontally outside the bench footprint at the lowest point, which the FK does not check. I did not measure the footprint separately, so this explanation is inferred from the two numbers. Retire or fix `forearm_fk.py` before using it for contact.

**The raw command** keeps the filter's clearance at 13.77 mm for the whole stall window (npz `worst_gap` is constant at 13.765 mm from 80.95 s to 83.6 s). That is a real command that stops 13.8 mm above the filter's shapes and roughly 31 mm above the real geometry. It is not a collision.

## 2. Too-close chart (series_too_close_pairs_811113.csv)

**Chart:** `data/safety_filter/stall_views/series_too_close_pairs_811113.csv` (tick 81.113 s, 11 poses), and `series_too_close_pairs.csv` (tick 81.073 s, the passing tick, rendered earlier). Images: `series_00_start_811113.png` to `series_10_after_push_10_811113.png`. Log: `data/logs/sweep_stall_diag_20261217/render_811113_20261217_135327.log` (exit 0).

**Why a pair at 186 mm gets a shortfall.** The formula is in `src/safety_filter/gap_rule.py`:
- `allowed_approach_speed(g, m) = approach_per_s × (g − m)` with approach_per_s = 30 /s (GAP_RULE).
- `required_gap_next(g0, m, dt) = g0 − allowed × dt`.
- `shortfall = max(0, required − gap_now)` (`shortfall()` in gap_rule.py).
- The reference `g0` is the gap at the **last sent** command, not at the raw command or at any fixed clearance (`tick.py` `_LazyGaps`, `shortfall()` at tick.py:462).

With tick rate 150 Hz (`src/safety_filter/config.py:245`), dt = 1/150 s, so approach_per_s × dt = 0.2. With margin m = 10 mm (`MARGINS arm_world_m`):

  required = g0 − 0.2 × (g0 − m) = 0.8 × g0 + 0.2 × m = 0.8 × g0 + 2 mm

The margin is not the cause; the approach speed is. A pair may only close by 20% of (gap − margin) per tick. The required gap is therefore a rate limit anchored to the last sent gap.

Working backwards from the logged shortfalls (`sweep_capture.pkl`; required = gap + shortfall):

| Pair | Pose | Actual gap | Shortfall | Required | Implied g0 (last sent gap) |
|---|---|---|---|---|---|
| bench_top \| left_link5_2 | 81.000 start | 13.77 | 34.54 | 48.30 | 57.9 mm |
| bench_top \| left_link5_2 | 81.073 start | 13.77 | 31.23 | 44.99 | 53.7 mm |
| bench_top \| left_link5_2 | 81.113 start | 13.77 | 30.80 | 44.57 | 53.2 mm |
| bench_top \| left_link5_1 | 81.000 start | 96.52 | 13.76 | 110.29 | 135.4 mm |
| beaker \| left_link5_2 | 81.113 after push 10 | 185.36 | 0.50 | 185.86 | 229.8 mm |

So the `45 mm` in the brief is not a clearance. It is 0.8 × (last sent gap ≈ 54 mm) + 2 mm. The 13.8 mm actual gap is the raw command's gap. The "+31.2 mm shortfall" is the rate limit closing from the last sent pose to the raw pose faster than the rule allows.

The 186 mm beaker pair is flagged for the same reason. Its last sent gap was about 230 mm. The candidate after the pushes is at 185 mm: a closing of about 45 mm in one tick, more than the 0.2 × (230 − 10) = 44 mm the rule allows. This is a fast change relative to the last sent pose, not closeness. The pair is nowhere near contact (exact beaker clearance ≥ 170 mm).

The formula was derived by hand from the gap rule and the logged shortfalls. I did not check it against a run (that needs the replay, section 3).

## 3. Replay (steps 5 and 6): NOT RUN, blocked

- A first attempt at CAP_GB=4 was killed by the kernel OOM killer at 34 s wall clock: `data/logs/sweep_stall_diag_20261217/replay_20261217_135541.log` (exit 143). Journal: `oom-kill` in `run-p1438815-i1439799.scope` at 13:56:15, anon RSS 4.18 GB. So the pipeline needs more than 4 GB, and CAP_GB=4 is too small. The memory rule (feedback_memory_half_budget) says to set the cap from a measured peak; the only measurement is this kill, so CAP_GB=6 (the pipeline-episode value in progress.md, 2026-12-13) is the next step.
- A second attempt at CAP_GB=6 (`data/logs/sweep_stall_diag_20261217/replay_cap6_20261217_135725.log`, tmux `stall_replay2`) is waiting for admission. Admission needs MemAvailable ≥ cap + 1 GB = 7 GiB (`experiments/run_capped.sh`, `SIM_ADMIT_HEADROOM_GB`). MemAvailable has been 6.79–6.82 GiB since 13:57, with no other simulator job admitted. The background processes (VS Code servers, codegraph, Claude sessions) use about 2.4 GB. I did not stop any process I do not own.
- The job stays queued. When it is admitted it runs `data/safety_filter/stall_views/replay_sweeps.py`, which writes `replay_raw.jsonl` (rounds 10, 20, 30; stop_m 0.45, 0.40, 0.30 mm; each tick 81.0–83.7 s; the real step is unchanged and the recording is compared with run_20261217_123040 afterwards).
- Step 5(d), one joint solve over all active pairs, is not feasible without new code. `kong_style` solves one pair's push at a time (`_push_pair` → `_convert` → `solve_arm`), so a joint solve is a resolver change, which I did not make.

Results tables for steps 5 and 6 will go into `data/safety_filter/stall_views/replay_results.md` once the replay runs.

## 4. stop_m sensitivity: NOT RUN

Expected direction, not measured: a lower stop_m asks the sweeps for a smaller residual with the same 10 rounds, so more ticks should hit the cap with a residual above the line. That would make the stall more frequent, not less. This is a prediction and needs the replay to confirm.

## 5. What the results imply for each option in the handoff

1. **Sweep convergence (more rounds, or one solve for all active pairs).** Supported as the leading candidate. At the stuck ticks the sweeps always reach the cap (10 sweeps at 81.113 and 81.173 s, `data/safety_filter/stall_views/sweep_trace_seed3.txt`). The beaker pair's residual falls by about 0.7× per sweep: 8.65, 6.74, 5.05, 3.56, 2.62, 1.91, 1.38 mm (sweeps 3 to 9). Under that trend about three to four more sweeps would bring it under 0.5 mm, but other pairs (bench_top | left_link6, bench_top | left_link5_1) keep reappearing. Not verified until the replay runs. One joint solve is not feasible without a resolver change.
2. **Threshold separation (stop line vs re-check line).** Weaker than the handoff said. A natural stop should always pass the re-check (`kong_style.py` `_sweep` / `list_pairs` and `tick.py` `worst` use the same test; the 81.000 s tick, which stopped at 0.493 mm, passed), so the two lines are not what decides the stall. The stall is the cap. Separating the lines would only help if the re-check were set above the stop line (a looser check), which is a value change to be decided by David (SF-35 uses the 0.5 mm line for the re-check). A tighter stop line makes things worse (see section 4).
3. **Stance change.** Not supported by the contact evidence. The forearm is not near contact (≥ 25 mm exact), and the raw target stays 13.8 mm (filter) clear for the whole stall. The stance is still a candidate for making the approach shorter, but it is not required to avoid contact. Seed 3's base yaw is −159.6° at 81 s, against −133.5° for seed 1 and −105.9° for seed 2 (`data/pick_end_20261215/s1/episode_log.csv`, `s2/…`, `s3/…`). That difference is the only stance evidence, and it is circumstantial.
4. **Hold-freeze fix.** This is the piece the handoff did not name. When a tick ends with the cap and a residual of 0.67 mm, the filter sends the last accepted pose. The next tick computes the same required gap from the same last pose, so the stall repeats. From the frozen state (last sent gap ≈ 52 mm for the link 6 pair, from the required gap 43.94 mm and the 0.8 g0 + 2 formula) the rate rule alone would allow about 8–9 mm of descent per tick toward the raw 13.8 mm. That is about 11 ticks (about 75 ms) to get within 1 mm of the raw command. This is arithmetic from the rule, not a simulated result. Changing the hold behaviour changes SF-35 ("Hold returns the last filtered command"), a design decision for David.

## 6. Open questions for David

1. Should the sweeps get more rounds (SF-31, RESOLVER rounds), or a single joint solve? The replay (section 3) answers whether 20 or 30 rounds converge. A joint solve is a resolver change.
2. Should a HOLD caused by the cap keep the last sent pose (SF-35), or send the rate-limited candidate?
3. Should the re-check line (SF-35) be separate from the sweep stop line (SF-31)? If so, what value?
4. The forearm_fk.py estimate ignores the bench footprint. Retire it, or add the footprint?
5. Memory: the replay needs a 6 GB cap and 7 GiB available. The box has 6.8 GiB available with no simulator job running. Options: wait; close the other sessions (not done by me); or allow CAP_GB=5 with a risk of OOM (the 4 GB cap was killed at 4.18 GB anon RSS).

## Files and logs

- Capture check (step 1): `data/logs/pick_end_20261215/seed3_capture_20261217_1420.log` (exit file value 1 from the EGL teardown traceback after "captured 241 poses -> data/safety_filter/stall_views/sweep_capture.pkl"; the pickle loads: 241 entries, 30 ticks). `run_20261217_132540.npz` (the capture run) vs `run_20261217_123040.npz`: same number of ticks (4842), identical `t`, `status`, `sent`, `reason`, `worst_shortfall` (max difference 0.0). The comparison was run inline, not saved as a script.
- Render (step 2): `data/logs/sweep_stall_diag_20261217/render_811113_20261217_135327.log`; script `data/safety_filter/stall_views/render_series_tick.py` (new; `render_series.py` unchanged).
- Clearance and FK (step 3): `data/logs/sweep_stall_diag_20261217/fk_vs_collision_20261217.log`, `data/logs/sweep_stall_diag_20261217/contact_scan_20261217.log`; scripts `data/safety_filter/stall_views/fk_vs_collision.py`, `contact_scan.py`.
- Replay (steps 5–6): blocked; logs `data/logs/sweep_stall_diag_20261217/replay_20261217_135541.log` (OOM, exit 143) and `replay_cap6_20261217_135725.log` (waiting). Script `data/safety_filter/stall_views/replay_sweeps.py`.
- Sweep trace: `data/safety_filter/stall_views/sweep_trace_seed3.txt`; recording `data/safety_filter/plugin_runs/run_20261217_123040.npz`.
