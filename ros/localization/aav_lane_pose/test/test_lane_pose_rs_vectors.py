"""
The vectors the Rust lane_pose is checked against hold this package's answers.

aav_lane_pose_rs/gen_vectors.py runs lane_fix.py (the lines, the covariance, the lane
map's roads_at, and runs of the gates on five maps under four settings); lane-fix's
`cargo test` must give the same answers. Here: running it again now gives exactly the
committed file. After a change to lane_fix.py or lane_map.py, rerun gen_vectors.py (and
port the change).
"""

import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
GENERATOR = ROOT / 'ros/localization/aav_lane_pose_rs/gen_vectors.py'
VECTORS = ROOT / 'ros/localization/aav_lane_pose_rs/crates/lane-fix/tests/vectors.json'


def generator():
    spec = importlib.util.spec_from_file_location('lane_pose_rs_gen_vectors', GENERATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_rust_vectors_are_what_this_package_answers():
    """vectors.json holds lane_fix.py's answers: rerun gen_vectors.py after a change."""
    assert json.loads(VECTORS.read_text()) == generator().build()


def test_the_vectors_reach_every_gate():
    runs = json.loads(VECTORS.read_text())['runs']
    reasons = {s['why'] for r in runs for s in r['steps']}
    assert reasons == {'ok', 'no line', 'confidence', 'turned', 'off road', 'junction',
                       'heading', 'bend', 'width', 'jump', 'innovation'}
