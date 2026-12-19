"""The yardstick modules (aav_camera_stream/ beside test/) are never installed: from source."""

from pathlib import Path
import sys

HERE = str(Path(__file__).resolve().parents[1])
if HERE not in sys.path:
    sys.path.insert(0, HERE)
