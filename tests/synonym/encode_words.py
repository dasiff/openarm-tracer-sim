"""Encodes a fixed list of words with the pinned encoder, on the CPU only, and saves the vectors (the determinism check; the synonym test's encoder setup).

    CUDA_VISIBLE_DEVICES="" ~/synonym_test/venv/bin/python tests/synonym/encode_words.py OUT.npy [timing]

Run it twice into two files and compare them with tests/synonym/compare_vectors.py. With the word "timing" it also times 100 words. The model is read from
data/models/all-MiniLM-L6-v2/ (commit 1110a243, model.safetensors sha256 53aa5117...8d9db); nothing is downloaded (the hub is set offline before the libraries load).
Run it with the test venv, which has torch, sentence-transformers and transformers; the project venv does not.
"""

import hashlib
import os
import sys
import time
from pathlib import Path

os.environ["HF_HUB_OFFLINE"] = "1"
os.environ["TRANSFORMERS_OFFLINE"] = "1"

import numpy as np  # noqa: E402
import torch  # noqa: E402
from sentence_transformers import SentenceTransformer  # noqa: E402

MODEL_DIR = Path(__file__).resolve().parent.parent.parent / "data" / "models" / "all-MiniLM-L6-v2"
WORDS = ["beaker", "hotplate", "flask", "test tube", "bottle"]


def main(argv):
    model = SentenceTransformer(str(MODEL_DIR), device="cpu")
    vectors = model.encode(WORDS, convert_to_numpy=True, normalize_embeddings=False)
    np.save(argv[1], vectors)
    print("device", model.device, "| cuda available", torch.cuda.is_available(), "| params on", {p.device.type for p in model.parameters()}, "| threads", torch.get_num_threads())
    print("shape", vectors.shape, "sha256 of vectors", hashlib.sha256(vectors.tobytes()).hexdigest())
    if len(argv) > 2 and argv[2] == "timing":
        words100 = ["beaker", "hotplate", "flask", "cup", "bowl", "lid", "window", "bottle", "vial", "glass"] * 10
        t = time.perf_counter()
        model.encode(words100)
        first = time.perf_counter() - t
        times = []
        for _ in range(5):
            t = time.perf_counter()
            model.encode(words100)
            times.append(time.perf_counter() - t)
        t = time.perf_counter()
        for w in words100:
            model.encode(w)
        one_by_one = time.perf_counter() - t
        print(f"100 words: first call {first:.3f} s, then median {sorted(times)[2]:.3f} s (min {min(times):.3f}, max {max(times):.3f}); one word at a time x100: {one_by_one:.3f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
