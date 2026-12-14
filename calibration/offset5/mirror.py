"""Start the repository OSC bridge with a local copy for offset capture."""
import os
from pathlib import Path
import sys

if __name__ == '__main__':
    bridge = Path(__file__).resolve().parents[2] / 'osc' / 'vive_to_core_ubuntu.py'
    os.execv(sys.executable, [sys.executable, str(bridge), '--mirror-offset', *sys.argv[1:]])
