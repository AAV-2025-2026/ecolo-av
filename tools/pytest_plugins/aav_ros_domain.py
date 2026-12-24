"""
A ROS domain of its own for each pytest run inside `pixi run test` (tools/colcon_test.sh).

colcon test runs several packages at once. Two packages' tests on one ROS domain hear each
other's nodes (25 Oct: the HUD's e-stop found a listener, the guard test saw street_router,
the spine bridge test another package's /vehicle/odom). At the start of each pytest run
this takes a domain no other process on this computer holds (domain_coordinator, ROS's
own: a port per domain, 1 to 100, held until pytest ends) and sets ROS_DOMAIN_ID, so
every node the tests start, in this process or as a child, is on it. AAV_TEST_DOMAIN says
the same to tests that otherwise choose their own domain: they take it instead.

domain_coordinator hands out the lowest free domain, so the next run often gets the domain
the last one just gave back. A `ros2` command line a test ran there (`ros2 topic pub` in a
launch file, `ros2 param get`) left ROS's daemon behind on it, a node that lives for two
hours: test_domains, finding it, said an empty domain was held (the io_mux flake, 18 Dec).
So the run stops any ros2 daemon on its domain when it takes it, and again when it ends.

Loaded by `-p aav_ros_domain` with this folder on PYTHONPATH; nothing else loads it, so
plain pytest and tools/test.sh are unchanged.
"""

import contextlib
import os

import domain_coordinator

_held = contextlib.ExitStack()


def _stop_ros2_daemon(domain):
    """Stop ROS's command-line daemon on `domain`, if one runs there."""
    try:
        from ros2cli.node.daemon import shutdown_daemon
    except ImportError:
        return
    before = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = str(domain)   # the daemon's port follows the domain
    try:
        shutdown_daemon(None, timeout=5.0)
    except Exception:   # a daemon that will not stop leaves the run as it was
        pass
    finally:
        if before is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = before


def pytest_configure(config):
    """Take a free domain for this run and put the run on it."""
    domain = _held.enter_context(domain_coordinator.domain_id())
    _stop_ros2_daemon(domain)
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['AAV_TEST_DOMAIN'] = str(domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'


def pytest_report_header(config):
    """Say which domain the run is on."""
    return f"ROS_DOMAIN_ID {os.environ.get('AAV_TEST_DOMAIN')} (aav_ros_domain)"


def pytest_unconfigure(config):
    """Stop a ros2 daemon the tests left on the domain, then give the domain back."""
    domain = os.environ.get('AAV_TEST_DOMAIN')
    if domain:
        _stop_ros2_daemon(int(domain))
    _held.close()
