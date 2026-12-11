"""
The vectors the Rust ports are checked against are what the Python answers today.

Each gen_vectors.py runs our Python through many cases and saves the answers; the Rust's
`cargo test` must give the same ones. Change the Python alone and the Rust would still pass,
against old answers: here, building them again must give the committed file. If this fails,
rerun the gen_vectors.py it names, and port the change to the Rust. (The other generators'
tests sit beside their Python packages.)
"""

import importlib.util
import json
import math
from pathlib import Path
import platform
import shutil
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
PURE = ['ros/can_bridge/aav_legacy_rs', 'ros/drivers/aav_rc_rs', 'ros/ego/aav_ego_rs',
        'ros/safety/aav_watchdog_rs']
# OpenCV's answers differ a little from one kind of processor to another.
MADE_HERE = sys.platform == 'darwin' and platform.machine() == 'arm64'


def generator(package, needs=()):
    """Load a package's gen_vectors.py; skip where a library it needs isn't installed."""
    for library in needs:
        pytest.importorskip(library)
    path = ROOT / package / 'gen_vectors.py'
    spec = importlib.util.spec_from_file_location(f'{path.parent.name}_gen_vectors', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def same(a, b, where='', tol=1e-9):
    """Compare two decoded JSON trees: numbers to tol, everything else exactly."""
    if isinstance(a, dict):
        assert isinstance(b, dict) and a.keys() == b.keys(), where
        for k in a:
            same(a[k], b[k], f'{where}.{k}', tol)
    elif isinstance(a, list):
        assert isinstance(b, list) and len(a) == len(b), where
        for i, (x, y) in enumerate(zip(a, b)):
            same(x, y, f'{where}[{i}]', tol)
    elif isinstance(a, float) and isinstance(b, (int, float)):
        assert math.isclose(a, b, rel_tol=tol, abs_tol=tol), f'{where}: {a} != {b}'
    else:
        assert a == b, f'{where}: {a!r} != {b!r}'


def check(module, saved, *leave_out):
    """Compare what the generator builds now with the file it saved."""
    old = json.loads(saved.read_text())
    new = json.loads(json.dumps(module.build()))
    for key in leave_out:
        old.pop(key)
        new.pop(key)
    same(old, new, f'rerun {Path(module.__file__).relative_to(ROOT)}: ')


@pytest.mark.parametrize('package', PURE)
def test_the_vectors_are_what_the_python_answers(package):
    module = generator(package, needs=['yaml'])
    check(module, module.OUT)


def test_the_lidar_scans_vectors():
    module = generator('ros/perception/aav_lidar_rs', needs=['numpy'])
    check(module, module.OUT, 'numpy')


@pytest.mark.skipif(not MADE_HERE, reason='made on an Apple processor, and checked there')
def test_the_camera_streams_vectors():
    module = generator('ros/sources/aav_camera_stream_rs', needs=['cv2'])
    check(module, module.OUT, 'opencv')


@pytest.mark.skipif(not MADE_HERE, reason='made on an Apple processor, and checked there')
def test_the_lane_finders_vectors(tmp_path):
    # It writes its pictures again as it goes: into a copy.
    module = generator('ros/perception/aav_lane_finder_rs', needs=['cv2'])
    module.PICTURES = shutil.copytree(module.PICTURES, tmp_path / 'pictures')
    check(module, module.OUT)
