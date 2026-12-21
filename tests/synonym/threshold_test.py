"""The threshold and gap test of the object-name encoder (Dec 21 decisions): which words are accepted without asking the operator.

    CUDA_VISIBLE_DEVICES="" ~/synonym_test/venv/bin/python tests/synonym/threshold_test.py OUT_DIR

Every word of the three lists in tests/synonym/data/ is encoded with all-MiniLM-L6-v2 (CPU, offline; data/models/all-MiniLM-L6-v2/) and compared by cosine similarity with the
catalogue kinds only. A kind is written as its name with the underscore as a space ("bench_top" -> "bench top"). The rule under test: a word is accepted without asking when its best
kind has similarity >= threshold AND is ahead of the second best by >= gap. Otherwise the operator is asked: the list holds every kind within `gap` of the best one, at most 3.

Writes to OUT_DIR: scores.csv (every word, its similarity to each kind), grid.csv (threshold x gap: known accept rate, unknown wrong-accept rate, ...), offered.csv (the ambiguous
pairs and the operator's list per gap), summary.json. The run is deterministic: two runs give byte-identical files.
"""

import csv
import json
import os
import sys
from pathlib import Path

os.environ["HF_HUB_OFFLINE"] = "1"
os.environ["TRANSFORMERS_OFFLINE"] = "1"

import numpy as np  # noqa: E402
from sentence_transformers import SentenceTransformer  # noqa: E402

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parent.parent / "data" / "models" / "all-MiniLM-L6-v2"
THRESHOLDS = [round(0.30 + 0.05 * i, 2) for i in range(13)]      # 0.30 .. 0.90
GAPS = [round(0.02 * i, 2) for i in range(16)]                    # 0.00 .. 0.30
CAP = 3                                                           # the operator's list holds at most this many kinds
EPS = 1e-9                                                        # a value exactly on a grid line counts as meeting it
TARGET_ACCEPT, TARGET_WRONG = 0.95, 0.01


def read_rows(name):
    return [l.split(" | ") for l in (HERE / "data" / name).read_text().splitlines() if l.strip() and not l.startswith("#")]


def kind_text(kind):
    return kind.replace("_", " ")


def main(argv):
    out = Path(argv[1])
    out.mkdir(parents=True, exist_ok=True)
    known = read_rows("known_synonyms.txt")                       # [kind, word] or [kind, word, "variant"]
    unknown = [r[0] for r in read_rows("unknown_words.txt")]
    ambiguous = read_rows("ambiguous_words.txt")                  # [word, kind A, kind B]
    kinds = sorted({r[0] for r in known}, key=[r[0] for r in known].index)
    words = [r[1] for r in known] + unknown + [r[0] for r in ambiguous]
    model = SentenceTransformer(str(MODEL_DIR), device="cpu")
    kv = model.encode([kind_text(k) for k in kinds], convert_to_numpy=True, normalize_embeddings=True)
    wv = model.encode(words, convert_to_numpy=True, normalize_embeddings=True, batch_size=32)
    sims = wv @ kv.T                                              # (words, kinds) cosine similarity
    np.save(out / "vectors.npy", wv)
    entries = ([{"group": "known", "word": r[1], "kind": r[0], "variant": len(r) == 3} for r in known] + [{"group": "unknown", "word": w, "kind": None, "variant": False} for w in unknown]
               + [{"group": "ambiguous", "word": r[0], "kind": None, "variant": False, "pair": (r[1], r[2])} for r in ambiguous])
    for e, s in zip(entries, sims):
        order = np.argsort(-s, kind="stable")
        e["sims"] = [float(x) for x in s]
        e["rank"] = [kinds[i] for i in order]
        e["top"], e["top_sim"] = kinds[order[0]], float(s[order[0]])
        e["gap_to_second"] = float(s[order[0]] - s[order[1]])
    with open(out / "scores.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["group", "word", "true_kind", "variant"] + [f"sim_{k}" for k in kinds] + ["top", "top_sim", "gap_to_second", "rank"])
        for e in entries:
            w.writerow([e["group"], e["word"], e["kind"] or "", int(e["variant"])] + [f"{x:.6f}" for x in e["sims"]] + [e["top"], f"{e['top_sim']:.6f}", f"{e['gap_to_second']:.6f}", " > ".join(e["rank"])])

    kn = [e for e in entries if e["group"] == "known"]
    un = [e for e in entries if e["group"] == "unknown"]
    am = [e for e in entries if e["group"] == "ambiguous"]

    def accepted(e, t, g):
        return e["top_sim"] >= t - EPS and e["gap_to_second"] >= g - EPS

    grid = []
    for t in THRESHOLDS:
        for g in GAPS:
            ok_known = sum(1 for e in kn if accepted(e, t, g) and e["top"] == e["kind"])
            wrong_kind = sum(1 for e in kn if accepted(e, t, g) and e["top"] != e["kind"])
            asked = len(kn) - ok_known - wrong_kind
            wrong_unknown = sum(1 for e in un if accepted(e, t, g))
            grid.append({"threshold": t, "gap": g, "known_accept": ok_known / len(kn), "known_accepted_wrong_kind": wrong_kind / len(kn), "known_asked": asked / len(kn),
                         "unknown_wrong_accept": wrong_unknown / len(un), "ambiguous_auto_accepted": sum(1 for e in am if accepted(e, t, g)) / len(am)})
    with open(out / "grid.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(grid[0]))
        w.writeheader()
        for r in grid:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})

    def offered(e, g):
        """The operator's list: the kinds within g of the best, best first, at most CAP."""
        return [k for k, s in sorted(zip(kinds, e["sims"]), key=lambda p: -p[1]) if s >= e["top_sim"] - g - EPS][:CAP]

    offered_rows = []
    for g in GAPS:
        both = a_in = b_in = 0
        for e in am:
            lst = offered(e, g)
            a_in += e["pair"][0] in lst
            b_in += e["pair"][1] in lst
            both += e["pair"][0] in lst and e["pair"][1] in lst
        known_missing = sum(1 for e in kn if e["kind"] not in offered(e, g))
        top3_missing = sum(1 for e in kn if e["kind"] not in e["rank"][:CAP])
        offered_rows.append({"gap": g, "pairs_kind_A_offered": a_in / len(am), "pairs_kind_B_offered": b_in / len(am), "pairs_both_offered": both / len(am),
                             "known_right_kind_not_offered": known_missing / len(kn), "known_right_kind_not_in_top3": top3_missing / len(kn)})
    with open(out / "offered.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(offered_rows[0]))
        w.writeheader()
        for r in offered_rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})
    with open(out / "ambiguous_lists.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["word", "kind_A", "kind_B"] + [f"list_at_gap_{g:.2f}" for g in GAPS])
        for e in am:
            w.writerow([e["word"], e["pair"][0], e["pair"][1]] + [" + ".join(offered(e, g)) for g in GAPS])

    meets = [r for r in grid if r["known_accept"] >= TARGET_ACCEPT - EPS and r["unknown_wrong_accept"] <= TARGET_WRONG + EPS]
    summary = {"kinds": kinds, "counts": {"known": len(kn), "known_variants": sum(e["variant"] for e in kn), "unknown": len(un), "ambiguous": len(am)}, "cap": CAP,
               "pairs_meeting_both": [(r["threshold"], r["gap"], r["known_accept"], r["unknown_wrong_accept"]) for r in meets],
               "known_right_kind_is_top_share": sum(e["top"] == e["kind"] for e in kn) / len(kn), "cap_cutoff_top3": offered_rows[0]["known_right_kind_not_in_top3"]}
    (out / "summary.json").write_text(json.dumps(summary, indent=1) + "\n")
    print(json.dumps({k: v for k, v in summary.items() if k != "pairs_meeting_both"}), "| pairs meeting both targets:", len(meets))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
