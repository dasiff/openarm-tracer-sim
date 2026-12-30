"""usage: read_parts.py <parts file> <out npz>: rebuilds the arrays of a plug-in recording from an unfinished run's parts file (read-only on the parts; throwaway)"""
import sys, json, numpy as np
src, out = sys.argv[1], sys.argv[2]
d = {}; b = open(src, "rb").read(); i = 0
while i < len(b):
    n = int.from_bytes(b[i:i+8], "little"); i += 8
    h = json.loads(b[i:i+n]); i += n
    dt = np.dtype(h["dtype"]); cnt = int(np.prod(h["shape"])) if h["shape"] else 1
    if i + cnt * dt.itemsize > len(b): print("truncated record", h["key"]); break
    d.setdefault(h["key"], []).append(np.frombuffer(b[i:i+cnt*dt.itemsize], dtype=dt).reshape(h["shape"])); i += cnt * dt.itemsize
a = {k: np.concatenate(v) for k, v in d.items()}
n = min(len(v) for v in a.values()); a = {k: v[:n] for k, v in a.items()}
np.savez(out, **a); print("rows", n, "t", a["t"][0], a["t"][-1])
