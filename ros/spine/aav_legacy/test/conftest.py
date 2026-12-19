"""
The yardstick modules from source, and the chain tests' Rust nodes.

The Python modules in aav_legacy/ beside test/ are the Rust's yardstick (gen_vectors.py,
the frames these tests read and write) and tools/esp32_qemu.py's library: never installed,
so they are imported from the source tree. The chain tests run the built Rust nodes
(aav_legacy's bridge, aav_rc's rc_driver, aav_io_mux's muxes), each in its own process
group, on the test's ROS domain and this computer only, stopped by its process group; a
test is skipped where its packages aren't built.
"""

import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parents[1]
# The adaptive brake's tests (test_uart_relay.py) import aav_description from the source
# tree, so tools/test.sh runs them without a built workspace.
DESCRIPTION = HERE.parents[1] / 'bringup' / 'aav_description'
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
if str(DESCRIPTION) not in sys.path:
    sys.path.append(str(DESCRIPTION))

try:
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
except ImportError:
    get_package_prefix = None


def rust_binary(package, executable):
    """Return the installed Rust binary's path, or None if it isn't built here."""
    if get_package_prefix is None:
        return None
    try:
        path = os.path.join(get_package_prefix(package), 'lib', package, executable)
    except PackageNotFoundError:
        return None
    return path if os.path.exists(path) else None


class RustNode:
    """A Rust node in its own process group; destroy_node() stops it as rclpy's would."""

    def __init__(self, package, executable, args, domain):
        exe = rust_binary(package, executable)
        if exe is None:
            pytest.skip(f'{package} is not built here')
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain),
                   ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        self.process = subprocess.Popen([exe, *args], env=env, start_new_session=True,
                                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def destroy_node(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()


def ros_nodes(nodes):
    """Return the nodes that run in this process (to add to the executor)."""
    return [n for n in nodes if not isinstance(n, RustNode)]
