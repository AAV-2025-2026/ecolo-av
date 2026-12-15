"""
The repository's root, and our ROS packages' Python straight from the source tree.

A tool that needs one of our ROS packages imports this first:

    from _source_tree import ROOT
    from aav_description import vehicle

Then it runs with no colcon build and no ROS sourced. The name starts with `_` so it sorts
before every `aav_` package, as flake8's import order wants. The tools' own folder stays
first on the path; the packages' folders come next, ahead of a built copy (with
`colcon build --symlink-install` that copy is the same files).
"""

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]

# Each folder holds the package of the same name: ros/<part>/<package>/<package>/.
PACKAGES = (
    'bringup/aav_description',
    'control/aav_ego',
    'inputs/aav_actuator_tests',
    'perception/aav_detector_py',
    'perception/aav_lidar',
    'perception/aav_voxels_py',
    'plan/aav_routes',
    'safety/aav_io_mux',
    'safety/aav_safety',
    'sensors/aav_camera_stream_py',
    'sim/aav_bench',
    'sim/aav_carla',
    'sim/aav_sim_models',
    'spine/aav_legacy_py',
)

sys.path[1:1] = [folder for folder in (str(ROOT / 'ros' / p) for p in PACKAGES)
                 if folder not in sys.path]
