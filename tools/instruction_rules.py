"""Review the sentence patterns the planner proposed from LLM replies (row M867). A rule is added to the decoder's grammar only when a person approves it here.

    python tools/instruction_rules.py list                 # the pending candidates, numbered
    python tools/instruction_rules.py approve 0            # add candidate 0 to models/instruction_grammar.json (then commit the file)
    python tools/instruction_rules.py reject 0             # drop candidate 0
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from src.instruction_learning import approve, load_pending, reject  # noqa: E402


def main(argv):
    cmd = argv[1] if len(argv) > 1 else "list"
    if cmd == "list":
        pending = load_pending()
        for i, c in enumerate(pending):
            print(f"{i}: [{c['shape']}] {c['pattern']}    from {c['example']!r} (x={c['x']!r}, y={c['y']!r}, proposed {c['proposed']})")
        print(f"{len(pending)} pending")
        return 0
    if cmd in ("approve", "reject") and len(argv) == 3:
        if cmd == "approve":
            print("added:", approve(int(argv[2])))
        else:
            print("dropped:", reject(int(argv[2]))["pattern"])
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
