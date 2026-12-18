"""
The Rust bridge's yardstick: the Python modules legacy_uart_bridge was ported from.

Never installed, so no Python goes to the car with the bridge. gen_vectors.py runs them for
crates/legacy-bridge/tests/vectors.json; firmware/spine/crates/legacy-link/gen_vectors.py
for the firmware's frames; tools/esp32_qemu.py and the chain tests use them to read and
write frames. No ROS imports.
"""
