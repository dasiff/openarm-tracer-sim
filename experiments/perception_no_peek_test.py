"""PERCEPTION no-peek check (design plan section 18.5; rows M473, M484; Job 13 step 2). Static (AST), no simulation.

The rule: only the stand-in recognizer's camera side (src/perception/camera_frames.py, PERCEPTION STAND-IN) reads the simulator's object state. The perception
chain's other modules (detector, locator, fusion, source) and the switch (src/perception_source.py) must not read object poses or lookup object
bodies, sites or geoms from the data. The passive log (src/perception/log.py) is the oracle-labelled exception: it reads the truth only through
src/oracle.py.

Forbidden, in every module under src/perception/ except camera_frames.py and log.py, and in src/perception_source.py:
  * an attribute of a data-like name (data, d, scene_data, self.data, ...) named xpos, xmat, xquat, qpos, geom_xpos, geom_xmat, site_xpos, site_xmat,
    xipos, ximat, cvel, subtree_com;
  * a call of body(...), site(...), geom(...), joint(...) on a data-like name (a name lookup into the live state);
  * any call of mj_name2id or mj_id2name.
Also checked: the exempt files exist and the log reads the truth only through oracle.beaker_position (no direct data read).

Run: python experiments/perception_no_peek_test.py   (exit 0 = pass). The self-check at the start proves the scanner flags planted reads.
"""

import ast
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

DATA_NAMES = {"data", "d", "d2", "sc", "scene_data", "sim_data", "live", "live_data"}
OBJECT_ATTRS = {"xpos", "xmat", "xquat", "xipos", "ximat", "qpos", "geom_xpos", "geom_xmat", "site_xpos", "site_xmat", "cvel", "subtree_com"}
LOOKUP_CALLS = {"body", "site", "geom", "joint"}
LOOKUP_FUNCS = {"mj_name2id", "mj_id2name"}
EXEMPT = {"camera_frames.py", "log.py"}                   # camera_frames: the stand-in's segmentation (the one allowed reader); log: the ORACLE log (through oracle.py)


def _trailing_name(node):
    """The identifier an expression ends with: a Name's id, or an Attribute's attr (self.data -> "data")."""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return node.attr
    return None


def violations(source_text, filename="<text>"):
    """The forbidden reads in one module's source: a list of (line, what)."""
    out = []
    tree = ast.parse(source_text, filename=filename)
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and node.attr in OBJECT_ATTRS and _trailing_name(node.value) in DATA_NAMES:
            out.append((node.lineno, f"{_trailing_name(node.value)}.{node.attr}"))
        elif isinstance(node, ast.Call):
            f = node.func
            if isinstance(f, ast.Attribute) and f.attr in LOOKUP_CALLS and _trailing_name(f.value) in DATA_NAMES:
                out.append((node.lineno, f"{_trailing_name(f.value)}.{f.attr}(...)"))
            name = f.attr if isinstance(f, ast.Attribute) else (f.id if isinstance(f, ast.Name) else None)
            if name in LOOKUP_FUNCS:
                out.append((node.lineno, f"{name}(...)"))
    return out


def scanned_files():
    """Every module the rule covers: src/perception/*.py except the exempt files, and src/perception_source.py."""
    files = [p for p in sorted((ROOT / "src" / "perception").glob("*.py")) if p.name not in EXEMPT]
    files.append(ROOT / "src" / "perception_source.py")
    return files


def main():
    fails = []

    def check(name, cond, detail=""):
        print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
        if not cond:
            fails.append(name)

    print("0. the scanner flags planted reads (self-check)")
    planted = "def f(data, self):\n    a = data.qpos[0]\n    b = self.data.site('x').xpos\n    c = d.body('y')\n    e = mj_name2id(m, 0, 'z')\n    return a, b, c, e\n"
    found = violations(planted, "planted")
    check("planted reads are flagged (4 or more)", len(found) >= 4, f"(found {len(found)}: {[w for _, w in found]})")
    check("a clean snippet is not flagged", violations("def f(data):\n    return data.time, data.ncon\n") == [])

    print("1. the perception modules (src/perception/*.py except the exempt camera and log, and src/perception_source.py)")
    for p in scanned_files():
        found = violations(p.read_text(), str(p))
        check(f"{p.relative_to(ROOT)}: no object-state read", not found, "" if not found else f"(lines {found})")

    print("2. the exempt files exist, and the log reads the truth only through the oracle")
    for name in sorted(EXEMPT):
        check(f"src/perception/{name} exists", (ROOT / "src" / "perception" / name).exists())
    log_text = (ROOT / "src" / "perception" / "log.py").read_text()
    check("log.py takes the truth from oracle.beaker_position", "oracle.beaker_position(model, data)" in log_text)
    check("log.py has no direct data read", violations(log_text, "log.py") == [])

    print("PASS" if not fails else f"FAIL ({len(fails)}): " + ", ".join(fails))
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
