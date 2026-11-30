import sys
from pathlib import Path

RL = Path(__file__).resolve().parents[1]
REPO = RL.parent
for p in (str(RL), str(REPO / 'src' / 'vacuum_coverage')):
    if p not in sys.path:
        sys.path.insert(0, p)
