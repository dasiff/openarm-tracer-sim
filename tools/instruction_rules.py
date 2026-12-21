"""Review the sentence patterns the planner proposed from LLM replies (row M867). A pattern reaches the decoder only when a person approves it here and pastes it into DECODER_PATTERNS.

    python tools/instruction_rules.py list                 # the pending candidates, numbered
    python tools/instruction_rules.py approve 0            # print candidate 0 as a dict to paste into DECODER_PATTERNS in src/task_config.py, and clear it from the pending list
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
            print(f"{i}: [{c['plan']}] verbs {c['verbs']} preps {c['preps']}    from {c['example']!r} (x={c['x']!r}, y={c['y']!r}, proposed {c['proposed']})")
        print(f"{len(pending)} pending")
        return 0
    if cmd in ("approve", "reject") and len(argv) == 3:
        if cmd == "approve":
            print("paste into DECODER_PATTERNS in src/task_config.py:\n   ", approve(int(argv[2])))
        else:
            print("dropped:", reject(int(argv[2]))["verbs"])
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
