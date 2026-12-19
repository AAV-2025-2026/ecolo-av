#!/usr/bin/env python3
"""
The IMU's noise from a still recording: Allan deviation on six axes (T6.5, step 0).

    pixi run allan <bag>                          a bag folder (MCAP), /sensors/imu/data_raw
    pixi run allan <bag> --save-npz still.npz     also the samples, small, for another computer
    pixi run allan still.npz                      the same, from that file (no ROS needed)
    pixi run allan <bag> --start 60 --end 3660    only that stretch (s from the first sample)

Writes into --out (default: beside the input, <name>-allan/):
  allan.png           the six curves with their error bars, the fitted lines
  report.json         the recording's health (rate, stamps, gaps, repeats, zeros), each
                      axis's strongest spectral line (a periodic disturbance is reported,
                      not removed) and its white noise, bias instability and bias walk
  imu_yahboom.yaml    the measured keys, in the sensor model file's units, for a person to
                      copy into ros/bringup/aav_description/config/sensors/imu_yahboom.yaml

It never changes the sensor model file itself, and it never drops a repeated sample: the
Yahboom module sends each value about four times (T6.5), and a real reading may repeat
by quantization. Instead it reads the curve only above --tau-min (default: ten times the
time one value is held), and names the axes the module zeroes when still.

Reading a bag needs ROS (rosbag2_py, through tools/ros.sh, as pixi run does); an .npz
doesn't. The maths: allan_core.py (no ROS, tested in tools/tests/test_allan.py).
"""

import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
import allan_core as core  # noqa: E402, I100
import numpy as np  # noqa: E402


def read_bag(path, topic):
    """Stamps (s) and rows (gx, gy, gz, ax, ay, az) of one Imu topic."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    t, rows = [], []
    while reader.has_next():
        _, data, _ = reader.read_next()
        m = deserialize_message(data, Imu)
        t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        g, a = m.angular_velocity, m.linear_acceleration
        rows.append((g.x, g.y, g.z, a.x, a.y, a.z))
    if not t:
        sys.exit(f'{path}: no messages on {topic}')
    return np.array(t), np.array(rows)


TONE_SHARE = 0.1          # a line holding over 10 % of an axis's spread...
TONE_PROMINENCE = 1000.0  # ...and standing 1000 times over the spectrum's median


def model_text(src, model, intrinsic, fits, tones, strong, q):
    """Write the sensor model file's measured part, as YAML text for a person to copy in."""
    def axes(fs, key):
        return '{' + ', '.join(f'{n}: {fs[n][key]:.3g}' for n in core.AXES if n in fs) + '}'

    lines = [f'# Measured by tools/allan.py from {src.name}. Copy by hand into',
             '# ros/bringup/aav_description/config/sensors/imu_yahboom.yaml; keep its',
             '# bias_start and gm keys (an Allan curve does not give them).',
             f'source: "{model["source"]}"']
    for k in ('gyro_white', 'gyro_bias_walk', 'accel_white', 'accel_bias_walk'):
        if k in model:
            lines.append(f'{k}: {model[k]:.3g}')
    for k, v in model['notes'].items():
        lines.append(f'# {k}: {v}')
    lines += ['measured:',
              f'  seconds: {q["seconds"]:.0f}',
              f'  new_values_per_s: {q["new_rate"]:.1f}',
              f'  suppressed: [{", ".join(q["suppressed"])}]',
              '  intrinsic:' if strong else '  allan:',
              f'    noise_density: {axes(intrinsic, "white")}',
              f'    bias_instability: {axes(intrinsic, "instability")}',
              f'    bias_walk: {axes(intrinsic, "walk")}']
    if strong:
        lines += ['  operational:',
                  f'    noise_density: {axes(fits, "white")}',
                  f'    bias_instability: {axes(fits, "instability")}',
                  f'    bias_walk: {axes(fits, "walk")}',
                  '  tone:',
                  f'    freq: {max(strong.values(), key=lambda t: t["prominence"])["freq"]:.4f}',
                  '    amplitude: {' + ', '.join(
                      f'{n}: {tones[n]["amplitude"]:.3g}' for n in core.AXES if n in tones) + '}']
    return '\n'.join(lines) + '\n'


def plot(curves, fits, out, title, nulled=None):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib missing: no picture')
        return None
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    for ax, names, unit in ((axes[0], core.AXES[:3], 'rad/s'),
                            (axes[1], core.AXES[3:], 'm/s²')):
        for name in names:
            if name not in curves:
                continue
            tau, ad, err = curves[name]
            line = ax.errorbar(tau, ad, yerr=err, fmt='.-', ms=3, lw=1, label=name)[0]
            if nulled and name in nulled:
                tn, an, _ = nulled[name]
                ax.loglog(tn, an, 'o', mfc='none', ms=4, color=line.get_color(),
                          label=f'{name}, whole tone periods')
            f = fits.get(name)
            if f:
                ax.loglog(tau, f['white'] / np.sqrt(tau), ':', color=line.get_color(), lw=0.8)
                ax.loglog(tau, f['walk'] * np.sqrt(tau / 3.0), '--', color=line.get_color(),
                          lw=0.8)
        ax.set_xscale('log')
        ax.set_yscale('log')
        ax.set_xlabel('tau (s)')
        ax.set_ylabel(f'Allan deviation ({unit})')
        ax.grid(True, which='both', alpha=0.3)
        ax.legend()
    axes[0].set_title('gyro (dotted: white, dashed: walk; rings: whole tone periods)')
    axes[1].set_title('accelerometer')
    fig.suptitle(title)
    fig.tight_layout()
    path = out / 'allan.png'
    fig.savefig(path, dpi=120)
    return path


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    p.add_argument('input', help='a bag folder, or an .npz from --save-npz')
    p.add_argument('--topic', default='/sensors/imu/data_raw')
    p.add_argument('--out', help='output folder (default: <input>-allan beside it)')
    p.add_argument('--start', type=float, help='s from the first sample')
    p.add_argument('--end', type=float, help='s from the first sample')
    p.add_argument('--tau-min', type=float,
                   help='shortest tau to fit (default: 10 x the time one value is held)')
    p.add_argument('--save-npz', help='also save the stamps and samples here')
    p.add_argument('--source', help="the model file's source: line (default: the input's name)")
    a = p.parse_args()

    src = Path(a.input)
    if src.suffix == '.npz':
        z = np.load(src)
        t, rows = z['t'], z['rows']
    else:
        t, rows = read_bag(src, a.topic)
    if a.save_npz:
        np.savez_compressed(a.save_npz, t=t, rows=rows)
        print(f'saved {len(t)} samples to {a.save_npz}')
    keep = np.ones(len(t), dtype=bool)
    if a.start is not None:
        keep &= t - t[0] >= a.start
    if a.end is not None:
        keep &= t - t[0] <= a.end
    t, rows = t[keep], rows[keep]

    q = core.quality(t, rows)
    rate = q['rate']
    held = rate / q['new_rate'] if q['new_rate'] > 0 else 1.0
    tau_min = a.tau_min if a.tau_min is not None else 10.0 * held / rate
    curves, fits, tones = {}, {}, {}
    for i, name in enumerate(core.AXES):
        if name in q['suppressed']:
            continue
        tones[name] = core.tone(rows[:, i], rate, t=t)
        curves[name] = core.adev(rows[:, i], rate)
        fits[name] = core.fit(curves[name][0], curves[name][1], tau_min=tau_min)

    # A steady tone (17 Dec: 10 Hz on every axis) is not the sensor's noise. The curve
    # at whole multiples of its period shows the noise without it: "intrinsic". The plain
    # curve is what the car's filters really get: "operational". Nothing is subtracted.
    strong = {n: tn for n, tn in tones.items()
              if tn['share'] > TONE_SHARE and tn['prominence'] > TONE_PROMINENCE}
    nulled, intrinsic, period = {}, fits, None
    if strong:
        loudest = max(strong.values(), key=lambda tn: tn['prominence'])
        period = 1.0 / loudest['freq']
        intrinsic = {}
        for i, name in enumerate(core.AXES):
            if name in fits:
                nulled[name] = core.adev(rows[:, i], rate, period=period)
                intrinsic[name] = core.fit(nulled[name][0], nulled[name][1],
                                           tau_min=max(tau_min, period))
    roll, pitch, g = core.tilt([q['mean'][k] for k in ('ax', 'ay', 'az')])
    source = a.source or f'{src.name}, {q["seconds"] / 60:.0f} min still'
    model = core.model(intrinsic, q['suppressed'], source=source)

    out = Path(a.out) if a.out else src.parent / f'{src.stem}-allan'
    out.mkdir(parents=True, exist_ok=True)
    report = {'input': str(src), 'topic': a.topic, 'tau_min': tau_min, 'quality': q,
              'fits': fits, 'tones': tones, 'tone_period': period,
              'intrinsic': intrinsic if strong else None,
              'gravity': {'roll': roll, 'pitch': pitch, 'g': g}, 'model': model}
    (out / 'report.json').write_text(json.dumps(report, indent=1))
    (out / 'imu_yahboom.yaml').write_text(model_text(src, model, intrinsic, fits, tones,
                                                     strong, q))
    pic = plot(curves, fits, out, source, nulled)

    print(f'{q["samples"]} samples over {q["seconds"]:.0f} s at {rate:.2f} Hz; new values '
          f'{q["new_rate"]:.1f}/s{" (held)" if q["held"] else ""}; gaps {q["gaps"]}, '
          f'non-increasing {q["non_increasing"]}, not finite {q["not_finite"]}')
    if q['suppressed']:
        print(f'suppressed when still (not fitted): {", ".join(q["suppressed"])}')
    print(f'fitted from tau {tau_min:.3g} s; gravity {g:.4f} m/s², roll '
          f'{math.degrees(roll):+.2f}°, pitch {math.degrees(pitch):+.2f}°')

    def table(title, fs):
        print(title)
        print(f'  {"axis":5} {"white /√Hz":>12} {"instability":>12} {"at tau s":>9} '
              f'{"walk /√Hz·s":>12}')
        for name, f in fs.items():
            print(f'  {name:5} {f["white"]:12.3g} {f["instability"]:12.3g} '
                  f'{f["instability_tau"]:9.3g} {f["walk"]:12.3g}'
                  f'{"" if f["white_clean"] else "  white: no clean stretch"}'
                  f'{"" if f["instability_reached"] else "  instability: still falling"}'
                  f'{"" if f["walk_reached"] else "  walk: upper bound"}')
    table("operational (the plain curve: what the car's filters get)", fits)
    if strong:
        table(f'intrinsic (whole periods of the {1 / period:.3f} Hz tone: the sensor alone)',
              intrinsic)
        print('a periodic disturbance, not sensor noise (reported, never subtracted):')
        for n, tn in strong.items():
            print(f'  {n}: {tn["freq"]:.3f} Hz, amplitude {tn["amplitude"]:.3g}, '
                  f'{100 * tn["share"]:.0f} % of the spread')
    print(f'wrote {out / "report.json"}, {out / "imu_yahboom.yaml"}'
          + (f', {pic}' if pic else ''))


if __name__ == '__main__':
    main()
