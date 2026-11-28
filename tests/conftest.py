import os
import sys
from pathlib import Path

# MAVLink 2 everywhere, as on the drone (flight/bridge.py sets it before pymavlink is imported); test files
# that import pymavlink first would otherwise get the v1 dialect without extension fields (flow_rate_x/y).
os.environ.setdefault("MAVLINK20", "1")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
