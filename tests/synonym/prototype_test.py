"""Experiment: match operator words to object kinds by comparing against a prototype per kind (the kind name plus its known synonyms), not the kind name alone.

    CUDA_VISIBLE_DEVICES="" ~/synonym_test/venv/bin/python tests/synonym/prototype_test.py [OUT_DIR]      (OUT_DIR defaults to tests/synonym/results)

Leakage rule: the synonyms and the variants of each kind are split in two halves with seed 1 (tests/synonym/split.json). Each prototype is the mean of the encoder vectors of the kind name and
the TUNING half of that kind's words, scaled to length 1. The HELD-OUT half, the unknown words and the ambiguous words are scored against the three prototypes. Nothing is chosen from the
held-out numbers: the candidate (threshold, gap) comes from the unknown words (zero wrong accepts) and the tuning half, scored leave-one-out (a tuning word is scored against prototypes
rebuilt without it, so the word is not compared with itself). The grid is read from tests/synonym/results/grid.csv (the earlier test) and is not changed.

Rule under test (as in the earlier test): a word is accepted without asking when its best kind has similarity >= threshold AND is ahead of the second best by >= gap; otherwise the operator is asked.

Writes to OUT_DIR: prototype_grid.csv, prototype_report.md. Deterministic: two runs give byte-identical files.
"""

import csv
import json
import os
import random
import sys
from pathlib import Path

os.environ["HF_HUB_OFFLINE"] = "1"
os.environ["TRANSFORMERS_OFFLINE"] = "1"

import numpy as np  # noqa: E402
from sentence_transformers import SentenceTransformer  # noqa: E402

HERE = Path(__file__).resolve().parent
MODEL_DIR = HERE.parent.parent / "data" / "models" / "all-MiniLM-L6-v2"
SEED = 1
EPS = 1e-9


def read_rows(name):
    return [l.split(" | ") for l in (HERE / "data" / name).read_text().splitlines() if l.strip() and not l.startswith("#")]


def kind_text(kind):
    return kind.replace("_", " ")


def make_split(known):
    """Per kind, synonyms and variants each shuffled with seed 1 and cut in two: the tuning half gets the extra word of an odd count."""
    rng = random.Random(SEED)
    split = {"seed": SEED, "rule": "per kind, the synonyms and the variants are shuffled separately (random.Random(1)); the first ceil(n/2) are tuning, the rest held out", "kinds": {}}
    for kind in dict.fromkeys(r[0] for r in known):
        entry = {}
        for tag, is_variant in (("synonyms", False), ("variants", True)):
            words = [r[1] for r in known if r[0] == kind and (len(r) == 3) == is_variant]
            rng.shuffle(words)
            cut = (len(words) + 1) // 2
            entry[f"tuning_{tag}"], entry[f"heldout_{tag}"] = words[:cut], words[cut:]
        split["kinds"][kind] = entry
    return split


def accepted(top_sim, gap_to_second, t, g):
    return top_sim >= t - EPS and gap_to_second >= g - EPS


def top_two(sims):
    order = np.argsort(-sims, kind="stable")
    return int(order[0]), float(sims[order[0]]), float(sims[order[0]] - sims[order[1]])


def main(argv):
    out = Path(argv[1]) if len(argv) > 1 else HERE / "results"
    out.mkdir(parents=True, exist_ok=True)
    known = read_rows("known_synonyms.txt")
    unknown = [r[0] for r in read_rows("unknown_words.txt")]
    ambiguous = [r[0] for r in read_rows("ambiguous_words.txt")]
    kinds = list(dict.fromkeys(r[0] for r in known))

    split = make_split(known)
    path = HERE / "split.json"
    if path.exists():
        assert json.loads(path.read_text()) == split, "split.json does not match the seed-1 split"
    else:
        path.write_text(json.dumps(split, indent=1) + "\n")
    print("1. split (per kind: tuning / held-out; synonyms, variants)")
    for k, e in split["kinds"].items():
        print(f"   {k}: synonyms {len(e['tuning_synonyms'])}/{len(e['heldout_synonyms'])}, variants {len(e['tuning_variants'])}/{len(e['heldout_variants'])}")

    model = SentenceTransformer(str(MODEL_DIR), device="cpu")
    all_words = sorted({r[1] for r in known} | set(unknown) | set(ambiguous))
    enc = dict(zip(all_words, model.encode(all_words, convert_to_numpy=True, normalize_embeddings=True, batch_size=32)))
    name_vec = dict(zip(kinds, model.encode([kind_text(k) for k in kinds], convert_to_numpy=True, normalize_embeddings=True)))

    tuning = {k: split["kinds"][k]["tuning_synonyms"] + split["kinds"][k]["tuning_variants"] for k in kinds}
    heldout = {k: split["kinds"][k]["heldout_synonyms"] + split["kinds"][k]["heldout_variants"] for k in kinds}

    def prototypes(without=None):
        rows = []
        for k in kinds:
            members = [name_vec[k]] + [enc[w] for w in tuning[k] if w != without]
            m = np.mean(members, axis=0)
            rows.append(m / np.linalg.norm(m))
        return np.array(rows)

    protos = prototypes()
    print("2. prototype-to-prototype cosine similarity (built from tuning halves + kind name):")
    print("            " + "  ".join(f"{k:>9}" for k in kinds))
    for i, k in enumerate(kinds):
        print(f"   {k:>9} " + "  ".join(f"{float(protos[i] @ protos[j]):9.3f}" for j in range(len(kinds))))

    def scored(word, truth, p):
        i, top_sim, gap = top_two(p @ enc[word])
        return {"word": word, "truth": truth, "top": kinds[i], "top_sim": top_sim, "gap": gap}

    sets = {"tuning": [scored(w, k, protos) for k in kinds for w in tuning[k]],
            "tuning_loo": [scored(w, k, prototypes(without=w)) for k in kinds for w in tuning[k]],
            "heldout": [scored(w, k, protos) for k in kinds for w in heldout[k]]}
    unk = [scored(w, None, protos) for w in unknown]
    amb = [scored(w, None, protos) for w in ambiguous]

    grid_rows = list(csv.DictReader(open(HERE / "results" / "grid.csv")))
    thresholds = sorted({float(r["threshold"]) for r in grid_rows})
    gaps = sorted({float(r["gap"]) for r in grid_rows})

    rows = []
    for half, kn in sets.items():
        for t in thresholds:
            for g in gaps:
                acc = [accepted(s["top_sim"], s["gap"], t, g) for s in kn]
                right = sum(a and s["top"] == s["truth"] for a, s in zip(acc, kn))
                wrong_kind = sum(a and s["top"] != s["truth"] for a, s in zip(acc, kn))
                unk_wrong = sum(accepted(s["top_sim"], s["gap"], t, g) for s in unk)
                amb_auto = sum(accepted(s["top_sim"], s["gap"], t, g) for s in amb)
                n = len(kn)
                asked_known = n - right - wrong_kind
                rows.append({"half": half, "threshold": t, "gap": g, "known_accept": right / n, "known_accepted_wrong_kind": wrong_kind / n, "known_asked": asked_known / n,
                             "unknown_wrong_accept": unk_wrong / len(unk), "ambiguous_auto_accepted": amb_auto / len(amb), "known_n": n, "known_accepted_right_count": right,
                             "known_accepted_wrong_kind_count": wrong_kind, "unknown_wrong_accept_count": unk_wrong, "ambiguous_auto_accepted_count": amb_auto,
                             "offered_known": asked_known, "offered_unknown": len(unk) - unk_wrong, "offered_ambiguous": len(amb) - amb_auto,
                             "offered_total": asked_known + (len(unk) - unk_wrong) + (len(amb) - amb_auto)})
    with open(out / "prototype_grid.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})

    def pick(half):
        ok = [r for r in rows if r["half"] == half and r["unknown_wrong_accept_count"] == 0]
        best = max(r["known_accept"] for r in ok)
        return min((r for r in ok if r["known_accept"] >= best - EPS), key=lambda r: (r["threshold"], r["gap"]))

    cand = pick("tuning_loo")
    cand_insample = pick("tuning")
    at = lambda half, r: next(x for x in rows if x["half"] == half and x["threshold"] == r["threshold"] and x["gap"] == r["gap"])   # noqa: E731
    held = at("heldout", cand)
    print(f"candidate (tuning, leave-one-out): threshold {cand['threshold']:.2f}, gap {cand['gap']:.2f}; held-out known accepted on the right kind {held['known_accepted_right_count']}/{held['known_n']}, "
          f"unknown wrong accepts {held['unknown_wrong_accept_count']}, offered {held['offered_total']}")

    # the earlier test (kind name alone), same grid point
    old = next(r for r in grid_rows if float(r["threshold"]) == cand["threshold"] and float(r["gap"]) == cand["gap"])
    old_scores = [r for r in csv.DictReader(open(HERE / "results" / "scores.csv"))]
    held_words = {w for k in kinds for w in heldout[k]}
    old_held = [r for r in old_scores if r["group"] == "known" and r["word"] in held_words]
    old_held_right = sum(float(r["top_sim"]) >= cand["threshold"] - EPS and float(r["gap_to_second"]) >= cand["gap"] - EPS and r["top"] == r["true_kind"] for r in old_held)
    old_unk = [r for r in old_scores if r["group"] == "unknown"]
    old_unk_wrong = sum(float(r["top_sim"]) >= cand["threshold"] - EPS and float(r["gap_to_second"]) >= cand["gap"] - EPS for r in old_unk)
    old_amb = [r for r in old_scores if r["group"] == "ambiguous"]
    old_amb_auto = sum(float(r["top_sim"]) >= cand["threshold"] - EPS and float(r["gap_to_second"]) >= cand["gap"] - EPS for r in old_amb)

    pct = lambda n, d: f"{n}/{d} ({100 * n / d:.0f}%)"   # noqa: E731
    L = []
    L.append("# Prototype experiment: kind name plus known synonyms\n")
    L.append("Branch `synonym-test`. Encoder all-MiniLM-L6-v2, CPU, offline. Prototype of a kind = mean of the vectors of the kind name and the kind's TUNING words (synonyms and variants), length 1. "
             "Scored: the HELD-OUT half of the known words (30), the 40 unknown words, the 7 ambiguous words. Grid: the earlier test's grid (13 thresholds x 16 gaps), unchanged.\n")
    L.append("## Candidate (not a decision)\n")
    L.append(f"Chosen from the unknown words and the TUNING half only (zero unknown wrong accepts, then the highest known accept on the tuning words scored leave-one-out, then the smallest threshold, then the smallest gap): "
             f"**threshold {cand['threshold']:.2f}, gap {cand['gap']:.2f}**. (Scored in-sample, a tuning word is compared with a prototype that contains itself; that would pick threshold "
             f"{cand_insample['threshold']:.2f}, gap {cand_insample['gap']:.2f}. The leave-one-out pick is used.)\n")
    L.append("| at the candidate | tuning half (leave-one-out) | tuning half (in-sample) | HELD-OUT half |")
    L.append("|---|---|---|---|")
    tl, ti = at("tuning_loo", cand), at("tuning", cand)
    L.append(f"| known accepted on the right kind | {pct(tl['known_accepted_right_count'], tl['known_n'])} | {pct(ti['known_accepted_right_count'], ti['known_n'])} | {pct(held['known_accepted_right_count'], held['known_n'])} |")
    L.append(f"| known accepted on the WRONG kind | {tl['known_accepted_wrong_kind_count']} | {ti['known_accepted_wrong_kind_count']} | {held['known_accepted_wrong_kind_count']} |")
    L.append(f"| known words offered to the operator | {tl['offered_known']} | {ti['offered_known']} | {held['offered_known']} |")
    L.append(f"| unknown words wrongly accepted | {tl['unknown_wrong_accept_count']} of 40 | same | {held['unknown_wrong_accept_count']} of 40 |")
    L.append(f"| ambiguous words auto-accepted | {held['ambiguous_auto_accepted_count']} of 7 | same | same |")
    L.append(f"| all words offered to the operator (held-out known + unknown + ambiguous) | | | {held['offered_total']} of {held['known_n'] + 47} |\n")
    L.append("## Side by side with the kind-name-only result, same grid point\n")
    L.append("| at threshold {:.2f}, gap {:.2f} | kind name only (earlier test) | prototype (this test) |".format(cand["threshold"], cand["gap"]))
    L.append("|---|---|---|")
    L.append(f"| known accepted on the right kind, the 30 held-out words | {pct(old_held_right, len(old_held))} | {pct(held['known_accepted_right_count'], held['known_n'])} |")
    L.append(f"| known accepted on the right kind, all 63 words (earlier test's own number) | {pct(round(float(old['known_accept']) * 63), 63)} | not comparable (33 of the 63 are tuning words) |")
    L.append(f"| unknown words wrongly accepted | {old_unk_wrong} of 40 | {held['unknown_wrong_accept_count']} of 40 |")
    L.append(f"| ambiguous words auto-accepted | {old_amb_auto} of 7 | {held['ambiguous_auto_accepted_count']} of 7 |")
    best_old = max((r for r in grid_rows if float(r["unknown_wrong_accept"]) <= EPS), key=lambda r: (float(r["known_accept"]), -float(r["threshold"]), -float(r["gap"])))
    L.append(f"| the earlier test's own best point with zero unknown wrong accepts | threshold {float(best_old['threshold']):.2f}, gap {float(best_old['gap']):.2f}: {float(best_old['known_accept']) * 100:.0f}% of 63 | |\n")
    L.append("## Prototype-to-prototype similarity\n")
    L.append("| | " + " | ".join(kinds) + " |")
    L.append("|---|" + "---|" * len(kinds))
    for i, k in enumerate(kinds):
        L.append(f"| {k} | " + " | ".join(f"{float(protos[i] @ protos[j]):.3f}" for j in range(len(kinds))) + " |")
    L.append("\n## Held-out known words NOT accepted on the right kind at the candidate\n")
    L.append("| true kind | word | outcome | best match | similarity | gap to second |")
    L.append("|---|---|---|---|---|---|")
    for s in sets["heldout"]:
        acc = accepted(s["top_sim"], s["gap"], cand["threshold"], cand["gap"])
        if acc and s["top"] == s["truth"]:
            continue
        L.append(f"| {s['truth']} | {s['word']} | {'accepted, wrong kind' if acc else 'asked'} | {s['top']} | {s['top_sim']:.3f} | {s['gap']:.3f} |")
    L.append("\n## Unknown words and ambiguous words at the candidate\n")
    L.append("Highest-scoring unknown words (best match, similarity, gap):\n")
    L.append("| word | best match | similarity | gap | outcome |")
    L.append("|---|---|---|---|---|")
    for s in sorted(unk, key=lambda s: -s["top_sim"])[:8]:
        L.append(f"| {s['word']} | {s['top']} | {s['top_sim']:.3f} | {s['gap']:.3f} | {'ACCEPTED' if accepted(s['top_sim'], s['gap'], cand['threshold'], cand['gap']) else 'asked'} |")
    L.append("\nAmbiguous words:\n")
    L.append("| word | best match | similarity | gap | outcome |")
    L.append("|---|---|---|---|---|")
    for s in amb:
        L.append(f"| {s['word']} | {s['top']} | {s['top_sim']:.3f} | {s['gap']:.3f} | {'AUTO-ACCEPTED' if accepted(s['top_sim'], s['gap'], cand['threshold'], cand['gap']) else 'asked'} |")
    L.append("\n## Other zero-wrong-accept points on the held-out half (for information, not used to choose)\n")
    L.append("| threshold | gap | held-out known accepted on the right kind | wrong kind |")
    L.append("|---|---|---|---|")
    zero = [r for r in rows if r["half"] == "heldout" and r["unknown_wrong_accept_count"] == 0]
    for r in sorted(zero, key=lambda r: (-r["known_accept"], r["threshold"], r["gap"]))[:5]:
        L.append(f"| {r['threshold']:.2f} | {r['gap']:.2f} | {r['known_accepted_right_count']}/{r['known_n']} | {r['known_accepted_wrong_kind_count']} |")
    (out / "prototype_report.md").write_text("\n".join(L) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
