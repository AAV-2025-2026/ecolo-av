"""The body on springs fitted from a drive (tools/fit_springs.py): no ROS, synthetic drives."""
import math
import random

import fit_springs as fs

DT = 0.005                      # 200 Hz, the car's IMU
H = 0.55                        # m, the centre of mass's height
BODY = {'pitch': (1.8, 0.4, 0.6), 'roll': (2.2, 0.3, 0.4)}   # Hz, zeta, gyration
MAST = (8.0, 0.08, 0.3)         # Hz, zeta, length


def drive(seconds=40.0, noise=0.0, mast=True, seed=3):
    """
    Return a drive the model's own equations make (as car-model springs.rs).

    Two hard stops from 3 m/s and two step steers at 2 m/s, the IMU on a mast.
    """
    rnd = random.Random(seed)
    n = round(seconds / DT)
    t = [i * DT for i in range(n)]

    def speed_at(x):
        # 0-5 s up to 3 m/s, hold, stop hard at 10 s; again at 20 s; then 2 m/s.
        for start in (0.0, 12.0):
            if start <= x < start + 1.0:
                return 3.0 * (x - start)
            if start + 1.0 <= x < start + 8.0:
                return 3.0
            if start + 8.0 <= x < start + 9.0:
                return 3.0 - 3.0 * (x - start - 8.0)
        return 2.0 if x >= 25.0 else 0.0 if x < 24.0 else 2.0 * (x - 24.0)

    def yaw_at(x):
        return 0.6 if 28.0 <= x < 32.0 else -0.6 if 34.0 <= x < 37.0 else 0.0

    speed = [speed_at(x) for x in t]
    yaw = [yaw_at(x) for x in t]
    accel = fs.derivative(t, speed)
    state = {k: [0.0, 0.0, 0.0] for k in ('pitch', 'roll', 'mp', 'mr')}   # x, x', x''
    gx, gy = [], []
    m_w = 2 * math.pi * MAST[0]

    def step(s, w, z, force, h):
        for _ in range(5):
            s[2] = force - 2 * z * w * s[1] - w * w * s[0]
            s[1] += s[2] * h
            s[0] += s[1] * h

    for i in range(n):
        lat = speed[i] * yaw[i]
        for name, push in (('pitch', -accel[i]), ('roll', lat)):
            f, z, r = BODY[name]
            w = 2 * math.pi * f
            step(state[name], w, z, H / (r * r) * push, DT / 5)
        if mast:
            step(state['mp'], m_w, MAST[1], -state['pitch'][2] - accel[i] / MAST[2], DT / 5)
            step(state['mr'], m_w, MAST[1], -state['roll'][2] + lat / MAST[2], DT / 5)
        gy.append(state['pitch'][1] + state['mp'][1] + rnd.gauss(0.0, noise))
        gx.append(state['roll'][1] + state['mr'][1] + rnd.gauss(0.0, noise))
    return t, gx, gy, speed, yaw


def close(got, want, share):
    return abs(got - want) <= share * abs(want)


def test_a_body_without_a_mast_fits_exactly():
    found = fs.fit(*drive(mast=False), mast_smooth=0.0)
    for name, spring in (('pitch', found.pitch), ('roll', found.roll)):
        f, z, r = BODY[name]
        assert spring.steps >= 2, name
        assert close(spring.frequency, f, 0.02), (name, spring)
        assert abs(spring.damping - z) < 0.02, (name, spring)
        assert close(spring.gyration(H), r, 0.03), (name, spring)
    # No mast in the drive: none is made up.
    assert found.mast_pitch.frequency == 0.0 and 'no mast' in found.mast_pitch.why


def test_the_body_and_its_mast_from_a_noisy_imu():
    found = fs.fit(*drive(noise=0.002))
    for name, spring in (('pitch', found.pitch), ('roll', found.roll)):
        f, z, r = BODY[name]
        assert close(spring.frequency, f, 0.03), (name, spring)
        assert abs(spring.damping - z) < 0.03, (name, spring)
        assert close(spring.gyration(H), r, 0.05), (name, spring)
    for mast in (found.mast_pitch, found.mast_roll):
        assert close(mast.frequency, MAST[0], 0.05), mast
        assert abs(mast.damping - MAST[1]) < 0.03, mast
        assert close(1.0 / mast.gain, MAST[2], 0.1), mast
    lines = '\n'.join(fs.yaml_lines(found, H))
    assert 'imu_link:' in lines and 'length: 0.' in lines


def test_no_steps_no_fit():
    t = [i * DT for i in range(400)]
    flat = [0.0] * 400
    found = fs.fit(t, flat, flat, flat, flat)
    assert found.pitch is None and found.roll is None
    assert 'not fitted' in '\n'.join(fs.yaml_lines(found, H))


def test_vehicle_yaml_lines(tmp_path):
    t, gx, gy, speed, yaw = drive(mast=False)
    path = tmp_path / 'drive.csv'
    with open(path, 'w', encoding='utf-8') as f:
        f.write('t,gyro_x,gyro_y,gyro_z,speed\n')
        for row in zip(t, gx, gy, yaw, speed):
            f.write(','.join(f'{x:.9g}' for x in row) + '\n')
    found = fs.fit(*fs.read_csv(str(path), 1.561), mast_smooth=0.0)
    lines = fs.yaml_lines(found, H)
    assert lines[0] == 'body_springs:'
    assert any(line.strip().startswith('frequency: 1.8') for line in lines)
    assert fs.main([str(path), '--cg-height', str(H), '--wheelbase', '1.561']) == 0


def test_a_csv_without_its_columns_is_refused(tmp_path):
    path = tmp_path / 'bad.csv'
    path.write_text('t,speed\n0,0\n', encoding='utf-8')
    assert fs.main([str(path), '--cg-height', '0.55', '--wheelbase', '1.5']) == 2
