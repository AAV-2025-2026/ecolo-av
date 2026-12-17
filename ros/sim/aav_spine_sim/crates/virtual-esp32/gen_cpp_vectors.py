#!/usr/bin/env python3
"""
Write cpp_vectors.txt: what the Python stand-in for the 2025-26 C++ ESP32 drove, frame by frame.

Run once, from the repo root (it reads the Python from the tag; no ROS):

    python3 ros/sim/aav_spine_sim/crates/virtual-esp32/gen_cpp_vectors.py

The Python stand-in (aav_sim_models' esp32_firmware, until 17 Dec) is kept at tag
save/sim-esp32-py-2026-12-17. The courses passed with it. src/tests.rs
(it_drives_as_the_cpp_stand_in_did) feeds the same frames to the Rust stand-in and
checks that each hold ends on the same steering (rad, + left), brake, direction and
throttle (TODO 10a: the Rust one steered the other way).

The frames are the bridge's (legacy_protocol.to_legacy), for legacy.yaml's steering_sign
(-1) and vehicle.yaml's max_steering_angle (0.5), at its 50 frames a second.
"""

import pathlib
import struct
import subprocess
import types

TAG = 'save/sim-esp32-py-2026-12-17'
SOURCE = 'ros/sim/aav_sim_models/aav_sim_models/esp32_firmware.py'
STEERING_SIGN = -1.0
MAX_STEERING = 0.5
FULL_THROTTLE_SPEED = 3.0
NEGATIVE_STEERING_GAIN = 1550 / 1950


def firmware_module():
    text = subprocess.run(['git', 'show', f'{TAG}:{SOURCE}'], check=True,
                          capture_output=True, text=True).stdout
    module = types.ModuleType('esp32_firmware')
    exec(compile(text, SOURCE, 'exec'), module.__dict__)
    return module


def frame(angle, speed, accel=0.0):
    """Return the bridge's open mapping of the angle (rad, + left) and the speed (m/s)."""
    s = max(-1.0, min(1.0, STEERING_SIGN * angle / MAX_STEERING))
    s = s * NEGATIVE_STEERING_GAIN if s < 0 else s
    return [s, max(-1.0, min(1.0, speed / FULL_THROTTLE_SPEED)), accel]


# (what, the frame, how many frames it is held: 50 a second)
HOLDS = [
    ('stopped, braked (arms the Rust spine)', frame(0.0, 0.0, -1.0), 10),
    ('straight, 0.6 m/s', frame(0.0, 0.6), 100),
    ('left 0.1 rad', frame(0.1, 0.6), 50),
    ('left 0.3 rad', frame(0.3, 0.6), 50),
    ('left full lock', frame(0.5, 0.6), 50),
    ('right 0.1 rad', frame(-0.1, 0.6), 50),
    ('right 0.3 rad', frame(-0.3, 0.6), 50),
    ('right full lock', frame(-0.5, 0.6), 50),
    ('straight, 1.5 m/s', frame(0.0, 1.5), 100),
    ('idle: no speed, no brake', frame(0.0, 0.0), 100),
    ('hold brake (0.3)', frame(0.0, 0.0, -0.3), 25),
    ('back 0.3 m/s, left 0.2 rad', frame(0.2, -0.3), 100),
    ('full brake', frame(0.0, 0.0, -1.0), 25),
]


def main():
    fw = firmware_module().Esp32Firmware(MAX_STEERING, STEERING_SIGN)
    lines = [f'# Written by gen_cpp_vectors.py from {TAG}:{SOURCE}',
             f'# steering_sign {STEERING_SIGN}, max_steering_angle {MAX_STEERING}',
             '# frames steering speed accel | steering_rad brake reverse throttle | what']
    for what, values, n in HOLDS:
        packed = struct.pack('<fff', *values)
        raw = packed + bytes([sum(packed) & 0xFF])
        for _ in range(n):
            fw.feed(raw)
        out = fw.outputs()
        lines.append(' '.join([str(n), *(f'{v:.7g}' for v in struct.unpack('<fff', packed)),
                               '|', f'{out.steering:.6f}', f'{out.brake:.6f}',
                               str(int(out.reverse)), f'{out.throttle:.6f}', '|', what]))
    path = pathlib.Path(__file__).with_name('cpp_vectors.txt')
    path.write_text('\n'.join(lines) + '\n')
    print(f'wrote {path} ({len(HOLDS)} holds)')


if __name__ == '__main__':
    main()
