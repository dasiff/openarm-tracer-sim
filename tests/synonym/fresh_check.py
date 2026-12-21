"""Fresh unknown-word check and the ambiguity gap (Dec 21).

    CUDA_VISIBLE_DEVICES="" ~/synonym_test/venv/bin/python tests/synonym/fresh_check.py [OUT_DIR]      (OUT_DIR defaults to tests/synonym/results)

Prototypes: built exactly as in tests/synonym/prototype_test.py (mean of the kind name's vector and the TUNING words' vectors, length 1), from tests/synonym/split.json.
Threshold fixed at 0.30. The gap rule: the smallest gap in results/prototype_grid.csv at which all 7 original ambiguous pairs are asked. If no gap meets it, the fallback is the smallest
grid gap with the fewest auto-accepted original ambiguous pairs (stated in the report; not chosen by looking at the fresh words).

Writes OUT_DIR/fresh_check.md. Deterministic: two runs give byte-identical files.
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
THRESHOLD = 0.30
EPS = 1e-9
EARLIER_LISTS = ["known_synonyms.txt", "unknown_words.txt", "ambiguous_words.txt"]


def read_words(path):
    return [l.split(" | ")[0].strip() for l in path.read_text().splitlines() if l.strip() and not l.startswith("#")]


def read_known():
    return [l.split(" | ") for l in (HERE / "data" / "known_synonyms.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]


def kind_text(kind):
    return kind.replace("_", " ")


def top_two(sims):
    order = np.argsort(-sims, kind="stable")
    return kinds_global[int(order[0])], float(sims[order[0]]), float(sims[order[0]] - sims[order[1]]), [kinds_global[int(i)] for i in order]


kinds_global = []


def main(argv):
    out = Path(argv[1]) if len(argv) > 1 else HERE / "results"
    out.mkdir(parents=True, exist_ok=True)
    global kinds_global
    split = json.loads((HERE / "split.json").read_text())
    kinds = list(split["kinds"])
    kinds_global = kinds
    known = read_known()
    earlier_known = {r[1] for r in known}                       # the synonym is the second field of known_synonyms.txt
    earlier = read_words(HERE / "data" / "unknown_words.txt") + read_words(HERE / "data" / "ambiguous_words.txt") + sorted(earlier_known)
    earlier = set(earlier)
    fresh_unknown = read_words(HERE / "data" / "fresh_unknown.txt")
    fresh_amb = read_words(HERE / "data" / "fresh_ambiguous.txt")
    orig_amb = [l.split(" | ") for l in (HERE / "data" / "ambiguous_words.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]

    # checkpoint 1: counts and overlaps
    print("1. fresh_unknown.txt:", len(fresh_unknown), "words; fresh_ambiguous.txt:", len(fresh_amb), "phrases")
    print("   fresh_unknown on earlier unknown or ambiguous lists:", sorted(set(fresh_unknown) & set(read_words(HERE / "data" / "unknown_words.txt"))))
    print("   fresh_unknown on earlier known list:", sorted(set(fresh_unknown) & earlier_known))
    print("   fresh_ambiguous on earlier known list:", sorted(set(fresh_amb) & earlier_known))

    model = SentenceTransformer(str(MODEL_DIR), device="cpu")
    tune_words = {k: split["kinds"][k]["tuning_synonyms"] + split["kinds"][k]["tuning_variants"] for k in kinds}
    every = sorted({w for k in kinds for w in tune_words[k]} | set(fresh_unknown) | set(fresh_amb) | {r[0] for r in orig_amb} | {r[1] for r in known})
    enc = dict(zip(every, model.encode(every, convert_to_numpy=True, normalize_embeddings=True, batch_size=32)))
    name_vec = dict(zip(kinds, model.encode([kind_text(k) for k in kinds], convert_to_numpy=True, normalize_embeddings=True)))
    protos = []
    for k in kinds:
        m = np.mean([name_vec[k]] + [enc[w] for w in tune_words[k]], axis=0)
        protos.append(m / np.linalg.norm(m))
    protos = np.array(protos)

    # checkpoint 2: prototype overlap, the original ambiguous pairs, and the gap rule
    print("2. prototype similarity:", {f"{a}-{b}": round(float(protos[i] @ protos[j]), 3) for i, a in enumerate(kinds) for j, b in enumerate(kinds) if i < j})
    grid = [r for r in csv.DictReader(open(HERE / "results" / "prototype_grid.csv")) if r["half"] == "heldout" and abs(float(r["threshold"]) - THRESHOLD) < EPS]
    grid.sort(key=lambda r: float(r["gap"]))

    def score(word):
        top, s, gap, rank = top_two(protos @ enc[word])
        return {"word": word, "top": top, "sim": s, "gap": gap, "rank": rank}

    orig_scores = [dict(score(w), truth=k) for w, k, _ in orig_amb]
    # the original ambiguous phrases are the first word of each line, scored against the prototypes (the grid's own count, cross-checked below)
    gap_rule = None
    for r in grid:
        g = float(r["gap"])
        asked_all = all(not (s["sim"] >= THRESHOLD - EPS and s["gap"] >= g - EPS) for s in orig_scores)
        if asked_all:
            gap_rule = g
            break
    fallback_gap = None
    if gap_rule is None:
        best = min(int(r["ambiguous_auto_accepted_count"]) for r in grid)
        fallback_gap = min(float(r["gap"]) for r in grid if int(r["ambiguous_auto_accepted_count"]) == best)
    chosen = gap_rule if gap_rule is not None else fallback_gap
    print(f"   gap rule (all 7 original ambiguous pairs asked): {'met at gap %.2f' % gap_rule if gap_rule is not None else 'NOT MET by any gap in the grid (up to %.2f)' % float(grid[-1]['gap'])}")
    if fallback_gap is not None:
        print(f"   fallback gap: {fallback_gap:.2f} (smallest grid gap with the fewest original ambiguous pairs auto-accepted)")
        row = next(r for r in grid if abs(float(r["gap"]) - fallback_gap) < EPS)
        print("   grid row (heldout, threshold 0.30, gap %.2f): ambiguous_auto %s, heldout right %s/%s, unknown wrong %s" % (fallback_gap, row["ambiguous_auto_accepted_count"], row["known_accepted_right_count"], row["known_n"], row["unknown_wrong_accept_count"]))
    print(f"   chosen gap for this check: {chosen:.2f}")
    row = next(r for r in grid if abs(float(r["gap"]) - chosen) < EPS)
    cross = sum(not (s["sim"] >= THRESHOLD - EPS and s["gap"] >= chosen - EPS) for s in orig_scores)
    assert cross == 7 - int(row["ambiguous_auto_accepted_count"]), "original ambiguous count does not match the grid"

    # fresh checks at the chosen gap
    fu = [score(w) for w in fresh_unknown]
    fa = [score(w) for w in fresh_amb]
    acc = lambda s, g: s["sim"] >= THRESHOLD - EPS and s["gap"] >= g - EPS   # noqa: E731
    new_only = [s for s in fu if s["word"] not in earlier]
    wrong = [s for s in fu if acc(s, chosen)]
    amb_auto = [s for s in fa if acc(s, chosen)]

    L = []
    L.append("# Fresh unknown-word check and the ambiguity gap\n")
    L.append("Branch `synonym-test`. Encoder all-MiniLM-L6-v2, CPU, offline. Prototypes as in `prototype_test.py` (kind name plus the TUNING half from `split.json`). Threshold fixed at 0.30.\n")
    L.append("## Gap\n")
    if gap_rule is not None:
        L.append(f"Gap rule met: the smallest gap at which all 7 original ambiguous pairs are asked is **{gap_rule:.2f}**.\n")
    else:
        L.append("**The gap rule is not met by any gap in the grid.** At threshold 0.30, the original ambiguous pair `glass surface` (to beaker, gap 0.339) is still auto-accepted at every gap up to 0.30.\n")
        L.append(f"The check below uses the **fallback gap {fallback_gap:.2f}**, the smallest grid gap with the fewest auto-accepted original ambiguous pairs ({row['ambiguous_auto_accepted_count']} of 7). It is not a rule-derived value and needs David's decision.\n")
    L.append("## Word lists and overlap\n")
    on_unknown = sorted(w for w in fresh_unknown if w in set(read_words(HERE / "data" / "unknown_words.txt")))
    on_known = sorted(w for w in fresh_unknown if w in earlier_known)
    L.append(f"- `fresh_unknown.txt`: {len(fresh_unknown)} words. **{len(new_only)} are on no earlier list.** On the earlier unknown list ({len(on_unknown)}): {', '.join(on_unknown) or 'none'}. "
             f"On the earlier known list, i.e. synonyms of a kind, not unknown words ({len(on_known)}): {', '.join(on_known) or 'none'}.")
    L.append(f"- `fresh_ambiguous.txt`: {len(fresh_amb)} phrases; on the earlier known list: {', '.join(sorted(w for w in fresh_amb if w in earlier_known)) or 'none'}.\n")
    L.append("## Result at the chosen gap\n")
    L.append(f"| check | result (gap {chosen:.2f}) |")
    L.append("|---|---|")
    L.append(f"| fresh unknown words wrongly accepted (all {len(fresh_unknown)}) | **{len(wrong)} of {len(fresh_unknown)}**" + (": " + ", ".join(f"{s['word']} -> {s['top']} ({s['sim']:.3f}, gap {s['gap']:.3f})" for s in wrong) if wrong else "") + " |")
    L.append(f"| fresh unknown words wrongly accepted (the {len(new_only)} not on any earlier list) | **{sum(acc(s, chosen) for s in new_only)} of {len(new_only)}** |")
    L.append(f"| fresh unknown words asked | {len(fresh_unknown) - len(wrong)} of {len(fresh_unknown)} |")
    L.append(f"| fresh ambiguous phrases auto-accepted | {len(amb_auto)} of {len(fresh_amb)}" + (": " + ", ".join(f"{s['word']} -> {s['top']} ({s['sim']:.3f}, gap {s['gap']:.3f})" for s in amb_auto) if amb_auto else "") + " |")
    L.append(f"| held-out known accepted on the right kind (prototype_grid.csv, threshold 0.30, gap {chosen:.2f}) | {row['known_accepted_right_count']} of {row['known_n']} ({100 * float(row['known_accept']):.0f}%) |")
    L.append(f"| original ambiguous pairs auto-accepted (same gap) | {7 - cross} of 7 |\n")
    L.append("## Every fresh unknown word and phrase\n")
    known_kind = {r[1]: r[0] for r in known}
    notes = [f"`{s['word']}` is on the known list as a synonym of `{known_kind[s['word']]}`, so accepting it as `{s['top']}` matches the known list; it is not an unknown word" for s in wrong if s["word"] in known_kind]
    real_wrong = [s for s in wrong if s["word"] not in known_kind]
    L.append(f"Real wrong acceptances (words on no earlier list): **{len(real_wrong)}**." + ("" if not notes else " Words the list calls unknown but that are known synonyms: " + "; ".join(notes) + "."))
    L.append("")
    L.append("| word | kind | best match | similarity | gap | outcome at chosen gap |")
    L.append("|---|---|---|---|---|---|")
    for s in fu:
        L.append(f"| {s['word']} | unknown{'' if s['word'] not in earlier else ' (also on an earlier list)'} | {s['top']} | {s['sim']:.3f} | {s['gap']:.3f} | {'ACCEPTED (wrong)' if acc(s, chosen) else 'asked'} |")
    L.append("")
    L.append("| ambiguous phrase | best match | similarity | gap | outcome at chosen gap |")
    L.append("|---|---|---|---|---|")
    for s in fa:
        L.append(f"| {s['word']} | {s['top']} | {s['sim']:.3f} | {s['gap']:.3f} | {'AUTO-ACCEPTED' if acc(s, chosen) else 'asked'} |")
    L.append("\n## Fresh unknown words wrongly accepted at each gap (for information, threshold 0.30)\n")
    L.append("| gap | fresh unknown wrongly accepted (of 25) | held-out known right kind (of 30) | original ambiguous auto-accepted (of 7) |")
    L.append("|---|---|---|---|")
    for r in grid:
        g = float(r["gap"])
        L.append(f"| {g:.2f} | {sum(acc(s, g) for s in fu)} | {r['known_accepted_right_count']} | {r['ambiguous_auto_accepted_count']} |")
    (out / "fresh_check.md").write_text("\n".join(L) + "\n")
    print(f"chosen gap {chosen:.2f}: fresh unknown wrong accepts {len(wrong)} of {len(fresh_unknown)}; fresh ambiguous auto-accepted {len(amb_auto)} of {len(fresh_amb)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
