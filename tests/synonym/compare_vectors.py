"""Compares two saved vector files byte for byte (the determinism check). Exits 0 when they are identical.

    python tests/synonym/compare_vectors.py RUN1.npy RUN2.npy
"""

import sys

import numpy as np


def main(argv):
    a, b = np.load(argv[1]), np.load(argv[2])
    same = a.tobytes() == b.tobytes()
    print("identical bytes:", same, "| max abs diff", float(abs(a - b).max()))
    return 0 if same else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
