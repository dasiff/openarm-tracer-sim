"""Tables for the at-rest grids (2026-11-29): five static poses and move-and-stop, three cases (no correction / integrating rule / smoothing rule).

Analysis only (numpy, no MuJoCo). Reads the JSON written by experiments/climb_perturb_diag.py static (<static dir>/<case>/static.json) and by
experiments/stage2_teleop_offset_analysis.py moves-motion (move_summary.json). Prints markdown.

    python experiments/rest_grid_tables.py --root data/logs/rest_grid_20261129 [--out PATH.md]
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

CASES = ["off", "nudge", "measure"]
CASE_NAME = {"off": "no correction", "nudge": "integrating rule (nudge)", "measure": "smoothing rule (measure)"}


def static_tables(root):
    S = {c: json.loads((root / "static" / c / "static.json").read_text()) for c in CASES}
    names = [p["name"] for p in S["measure"]["poses"]]
    out = ["## Table 1: five static poses, model error on (position mm and rotation mrad against the reference, 1 s and 2 s after each stop)",
           "",
           "Reference = the source target (the static test has no bridge). Home is the start transient (the first hold of the run).",
           "",
           "| pose | pos 1 s: no correction | integrating | smoothing | pos 2 s: no correction | integrating | smoothing | rot 1 s: no correction | integrating | smoothing | rot 2 s: no correction | integrating | smoothing | largest \\|C_p\\| in the hold (mm): none / integrating / smoothing |",
           "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for i, nm in enumerate(names):
        lab = nm + " (start transient)" if nm == "home" else nm
        cells = []
        for key in ["hand_1s_mm", "hand_2s_mm", "rot_1s_mrad", "rot_2s_mrad"]:
            for c in CASES:
                p = S[c]["poses"][i]
                cells.append(f"{p[key]:.2f}")
        cp = [f"{S[c]['poses'][i]['largest_C_p_hold_mm']:.2f}" for c in CASES]
        out.append(f"| {lab} | " + " | ".join(cells) + f" | {' / '.join(cp)} |")
    out += ["", "### Validity check (whole static run)", "",
            "| case | rule requested | rule read from config | switch read | largest \\|C_p\\| (mm) | largest \\|C_r\\| (mrad) | valid |",
            "|---|---|---|---|---|---|---|"]
    for c in CASES:
        v = S[c]["validity"]
        out.append(f"| {CASE_NAME[c]} | {S[c]['rule_requested']} | {S[c]['rule_read_from_config']} | enabled={S[c]['enabled_read']} | "
                   f"{v['largest_C_p_mm_whole_run']:.4f} | {v['largest_C_r_mrad_whole_run']:.4f} | {v['valid']} |")
    out.append("")
    return "\n".join(out) + "\n"


def move_tables(root):
    M = json.loads((root / "move_summary.json").read_text())

    def cell(v, x, kind):
        vals = v["checks"][str(x)][kind]
        if not vals:
            return "n/a"
        return f"{np.mean(vals):.2f} ({min(vals):.2f} to {max(vals):.2f})"

    out = ["## Table 2: move and stop (joints 1 to 4, 0.3 rad out and back, 4 cycles, 3 s holds; bridge on; safety filter off)", "",
           "Each cell: mean over the stops that were reached, (range). Stops from the motion: the first tick after which the reference changes by "
           "less than 1e-4 rad/s on every joint until the next move (the reference speed is measured over a 0.1 s window). The number of reached stops "
           "is in Table 3. Hand error = pad of the reference minus pad of the measured joints.", ""]
    for kind, label in [("pos_mm", "Position error (mm)"), ("rot_mrad", "Rotation error (mrad)")]:
        out += [f"### {label}", "",
                "| speed (rad/s), physics | no correction 0.5 s | 1 s | 2 s | integrating 0.5 s | 1 s | 2 s | smoothing 0.5 s | 1 s | 2 s |",
                "|---|---|---|---|---|---|---|---|---|---|"]
        for sp in ["0.1", "0.25", "0.5"]:
            for ph in ["normal", "perturbed"]:
                cells = []
                for c in CASES:
                    v = M[f"v{sp}_{ph}_{c}"]
                    for x in (0.5, 1.0, 2.0):
                        cells.append(cell(v, x, kind))
                phl = "normal physics" if ph == "normal" else "model error"
                out.append(f"| {sp}, {phl} | " + " | ".join(cells) + " |")
        out.append("")
    out += ["### Table 3: stops reached, validity, largest correction (move runs)", "",
            "| speed (rad/s), physics | no correction: reached / moves without a stop; valid; largest \\|C_p\\| / \\|C_r\\| | integrating: same | smoothing: same |",
            "|---|---|---|---|"]
    for sp in ["0.1", "0.25", "0.5"]:
        for ph in ["normal", "perturbed"]:
            cells = []
            for c in CASES:
                v = M[f"v{sp}_{ph}_{c}"]
                cells.append(f"{len(v['stop_times_s'])} / {v['moves_without_stop']}; {v['valid']}; "
                             f"{v['largest_C_p_mm']:.2f} mm / {v['largest_C_r_mrad']:.2f} mrad")
            phl = "normal physics" if ph == "normal" else "model error"
            out.append(f"| {sp}, {phl} | " + " | ".join(cells) + " |")
    out.append("")
    return "\n".join(out) + "\n"


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    root = Path(a.root)
    text = static_tables(root) + "\n" + move_tables(root)
    if a.out:
        Path(a.out).write_text(text)
    print(text)


if __name__ == "__main__":
    main(sys.argv[1:])
