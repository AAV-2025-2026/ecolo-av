"""
aav_web's watch-only domains, in ROS itself (the screens in the browser, step 2, R8).

`aav_web --domains` joins other cars' domains with a watch-only plan (world-core's
`Plan::watch_only`). The binary's own unit test (`cars_ros::tests`, feature `ros`) opens
one such context with the real car's rules on this run's test domain, selects it (the
views' subscriptions and the tabs' listener start) and checks that its nodes have no
publisher, no service, no client and only best-effort subscriptions, and that a pose
published there reaches the car's frames within 2 s. `web-app` keeps no `[lib]`: this runs
`cargo test` on the binary, in colcon's own target folder.

Needs the workspace built and sourced: `colcon test` runs it.
"""

import os
import shutil
import subprocess

import pytest

try:
    import rclpy  # only to know ROS is sourced
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.dirname(HERE)


def env():
    """Return this run's own domain, on this computer only; the message libraries to link."""
    asked = os.environ.get('ROS_DOMAIN_ID')
    if asked in (None, '', '42'):
        asked = None
    domain = (os.environ.get('AAV_TEST_DOMAIN') or asked
              or str(170 + os.getpid() % 30))
    libs = [os.path.join(p, 'lib') for p in os.environ.get('AMENT_PREFIX_PATH', '').split(':')
            if p and os.path.isdir(os.path.join(p, 'lib'))]
    old = os.environ.get('LIBRARY_PATH')
    return dict(os.environ, ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                LIBRARY_PATH=':'.join(libs + ([old] if old else [])))


def test_watch_only_domains_write_nothing_and_a_pose_comes_within_2_s():
    cargo = os.environ.get('AAV_CARGO') or shutil.which('cargo')
    assert cargo, 'cargo not found'
    e = env()
    assert e['ROS_DOMAIN_ID'] != '42', 'never on the real car'
    done = subprocess.run(
        [cargo, 'test', '--release', '--locked', '--quiet', '-p', 'web-app', '--bin', 'aav_web',
         'watch_only_guard', '--', '--nocapture'],
        cwd=PACKAGE, env=e, capture_output=True, text=True, timeout=1500)
    out = done.stdout + done.stderr
    assert done.returncode == 0, out[-4000:]
    assert 'skipped' not in out, out[-2000:]
    assert '1 passed' in out, out[-2000:]
