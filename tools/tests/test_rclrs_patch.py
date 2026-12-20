"""
Every Rust workspace builds rclrs with the fix for its early timeout.

docs/languages.md, "rclrs from Ben's fork".

rclrs 0.8.0 from crates.io ends a node's spin when `rcl_wait` reports a timeout the node
never asked for (ros2-rust issue 741). Our nodes no longer spin again by hand: the fix is
in rclrs itself, from Ben's fork, through a `[patch.crates-io]` block in each workspace
that builds rclrs (only those: the firmware and the crates with no ROS never see it).
These checks fail if any `Cargo.lock` would build rclrs without it, so a safety input
(pose_check) can't quietly go back to dying of it.
"""

from pathlib import Path
import re
import subprocess
import tomllib

import pytest

ROOT = Path(__file__).resolve().parents[2]
FORK = 'https://github.com/zander1976/ros2_rust'
# crates.io releases of rclrs that wait out rcl_wait's early timeout themselves. None yet:
# when ros2-rust releases the fix, add its version here, then drop the patch blocks.
FIXED_RELEASES = ()
# The nodes that spun again on RCL_RET_TIMEOUT until the fix (removed 20 Dec).
NODES = [
    'ros/bringup/aav_parts/crates/parts-node/src/bin/parts_keeper.rs',
    'ros/pose/aav_pose_check/crates/pose-check-node/src/main.rs',
    'ros/hud/aav_hud/crates/panel-feed/src/ros.rs',
]


def locks():
    try:
        out = subprocess.run(['git', 'ls-files', '-z', '--', '*Cargo.lock'], cwd=ROOT,
                             capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        pytest.skip('not a git checkout')
    return sorted(ROOT / p for p in out.split('\0') if p and not p.startswith('archive/'))


def patch(lock):
    """Return the rclrs patch beside a Cargo.lock: (git url, rev), or None."""
    manifest = tomllib.loads((lock.parent / 'Cargo.toml').read_text())
    rclrs = manifest.get('patch', {}).get('crates-io', {}).get('rclrs')
    return None if rclrs is None else (rclrs['git'], rclrs['rev'])


def rclrs_sources(lock):
    """Return each rclrs package in a Cargo.lock: (version, source)."""
    data = tomllib.loads(lock.read_text())
    return [(p['version'], p.get('source', '')) for p in data.get('package', [])
            if p['name'] == 'rclrs']


def users():
    """Return each Cargo.lock that builds rclrs, with its rclrs (version, source)."""
    return [(lock, found) for lock in locks() for found in rclrs_sources(lock)]


def test_every_workspace_that_builds_rclrs_has_the_same_patch():
    patches = {patch(lock) for lock, _ in users()}
    if patches == {None}:
        pytest.skip('no patch: test_every_workspace_builds_a_fixed_rclrs checks crates.io')
    assert len(patches) == 1, f'one rclrs for all, not {patches}'
    url, rev = patches.pop()
    assert url == FORK
    assert re.fullmatch(r'[0-9a-f]{40}', rev), 'a whole commit, so every lock agrees'


def test_every_workspace_builds_a_fixed_rclrs():
    found = users()
    assert found, 'no Cargo.lock builds rclrs?'
    for lock, (version, source) in found:
        where = lock.relative_to(ROOT)
        fork = patch(lock)
        if fork is not None:
            url, rev = fork
            assert source == f'git+{url}?rev={rev}#{rev}', (
                f'{where}: rclrs {version} from {source}, not the patch; run '
                '`cargo metadata` there to take it')
        else:
            assert source.startswith('registry+') and version in FIXED_RELEASES, (
                f'{where}: rclrs {version} has no fix for its early timeout (issue 741); '
                'add the [patch.crates-io] block its neighbours have')


def test_no_workspace_without_rclrs_carries_the_patch():
    # The firmware and the crates with no ROS stay as they are.
    for lock in locks():
        if not rclrs_sources(lock):
            assert patch(lock) is None, lock.relative_to(ROOT)
            assert 'patch.unused' not in lock.read_text(), lock.relative_to(ROOT)


def test_the_nodes_no_longer_spin_again_by_hand():
    # With the fix in rclrs, a spin ends only when it is halted or the context ends:
    # nothing to retry. This check keeps the two from drifting apart.
    for node in NODES:
        text = (ROOT / node).read_text()
        assert 'spinning again' not in text, node
        assert 'RclReturnCode::Timeout' not in text, node
