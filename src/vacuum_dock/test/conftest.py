import os
import sys

# The pure tests run from a plain checkout too (no colcon install): put the sibling source packages on the path.
SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
for pkg in ('vacuum_dock', 'vacuum_sim_bridge', 'vacuum_grid'):
    path = os.path.join(SRC, pkg)
    if path not in sys.path:
        sys.path.insert(0, path)
