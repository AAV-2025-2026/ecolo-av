"""
The EKF views' maths (proposal 9.4, T6.1): no ROS, no files; tested in tools/tests.

tools/ekf_views.py reads a recording and hands its messages here; tools/ekf_views.yaml is
the layout. A message is anything with the fields' attributes (a ROS message, or a
SimpleNamespace in the tests).

  wanted(views)            every topic and field the layout reads
  value(msg, field)        one field: a path (twist.twist.linear.x), |vector| (its xy
                           length), yaw(quaternion), sqrt(path[i]) (1 sigma from a
                           covariance entry)
  stamp(msg, log_ns)       the header stamp (s); None for a zero stamp; the log time
                           without a header
  Series                   the recording's series on one time axis: .series(topic, field)
                           also gives interval (time since the last message) and
                           dist_to(<topic>) (xy distance to another topic's position)
  run_checks(views, ...)   each view's checks: (check, verdict, text), verdict PASS, FAIL,
                           N/A or INFO
"""

import math

import numpy as np

# The frames each checked topic must carry (docs/interfaces.yaml).
EXPECT_FRAMES = {
    '/localization/odom/local': ('odom', 'base_link'),
    '/localization/odom/global': ('map', 'base_link'),
    '/localization/gps/odom': ('map', None),
    '/sensors/imu/data': ('imu_link', None),
    '/vehicle/odom': ('odom', 'base_link'),
    '/vehicle/wheels': ('base_link', None),
}
CHECK_TOPICS = {
    'local': ['/localization/odom/local', '/sensors/imu/data', '/vehicle/odom', '/vehicle/wheels'],
    'global': ['/localization/odom/global', '/localization/gps/odom', '/sensors/imu/data'],
}
EKF = {'local': '/localization/odom/local', 'global': '/localization/odom/global'}
# Agreement: an input drawn against the output, sign and units right.
MIN_R = 0.9
SLOPE = (0.9, 1.1)
MIN_POINTS = 50


def wanted(views):
    """Return {topic: {field, ...}}: what the layout reads from a recording."""
    want = {}
    for view in views.values():
        for panel in view['panels']:
            for s in panel['series']:
                fields = want.setdefault(s['topic'], set())
                if s['field'].startswith('dist_to('):
                    want.setdefault(s['field'][8:-1], set()).update(
                        ['pose.pose.position.x', 'pose.pose.position.y'])
                    fields.update(['pose.pose.position.x', 'pose.pose.position.y'])
                elif s['field'] != 'interval':
                    fields.add(s['field'])
        for s in view['map']['series']:
            want.setdefault(s['topic'], set()).update([s['x'], s['y']])
    return want


def dig(msg, path):
    """Return the attribute at a dotted path."""
    for part in path.split('.'):
        msg = getattr(msg, part)
    return msg


def yaw(q):
    """Return a quaternion's heading, in radians."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def value(msg, field):
    """Return one field of a message as a float (see the module docstring)."""
    if field.startswith('|') and field.endswith('|'):
        v = dig(msg, field[1:-1])
        return math.hypot(v.x, v.y)
    if field.startswith('yaw(') and field.endswith(')'):
        return yaw(dig(msg, field[4:-1]))
    if field.startswith('sqrt(') and field.endswith('])'):
        path, i = field[5:-2].split('[')
        v = float(dig(msg, path)[int(i)])
        return math.sqrt(v) if v >= 0 else float('nan')
    return float(dig(msg, field))


def stamp(msg, log_ns):
    """Return the header's time in seconds; None if zero; the log time without a header."""
    header = getattr(msg, 'header', None)
    if header is None:
        return log_ns * 1e-9
    if header.stamp.sec or header.stamp.nanosec:
        return header.stamp.sec + header.stamp.nanosec * 1e-9
    return None


class Series:
    """A recording's series: add() each message, then finish(); series() reads them."""

    def __init__(self, want):
        self.want = want
        self.raw = {t: {'t': [], **{f: [] for f in fs}} for t, fs in want.items()}
        self.frames = {}
        self.zero = {}
        self.data = {}
        self.t0 = 0.0

    def add(self, topic, msg, log_ns):
        """Take one message; a zero-stamped one is counted and left out."""
        ts = stamp(msg, log_ns)
        if ts is None:
            self.zero[topic] = self.zero.get(topic, 0) + 1
            return
        d = self.raw[topic]
        d['t'].append(ts)
        for f in self.want[topic]:
            d[f].append(value(msg, f))
        if topic not in self.frames:
            header = getattr(msg, 'header', None)
            self.frames[topic] = (header.frame_id if header else '',
                                  getattr(msg, 'child_frame_id', ''))

    def finish(self):
        """Sort each topic by time and set the common start; return self."""
        for t, d in self.raw.items():
            arr = {k: np.asarray(v, float) for k, v in d.items()}
            order = np.argsort(arr['t'], kind='stable')
            self.data[t] = {k: v[order] for k, v in arr.items()}
        present = [d['t'].min() for d in self.data.values() if len(d['t'])]
        self.t0 = min(present) if present else 0.0
        return self

    def has(self, topic):
        """Return True if the recording holds the topic."""
        d = self.data.get(topic)
        return bool(d) and len(d['t']) > 0

    def series(self, topic, field):
        """Return (t from the start, values), or None if absent."""
        if not self.has(topic):
            return None
        d = self.data[topic]
        if field == 'interval':
            if len(d['t']) < 2:
                return None
            return d['t'][1:] - self.t0, np.diff(d['t'])
        if field.startswith('dist_to('):
            other = field[8:-1]
            if not self.has(other):
                return None
            o = self.data[other]
            ex = np.interp(d['t'], o['t'], o['pose.pose.position.x'])
            ey = np.interp(d['t'], o['t'], o['pose.pose.position.y'])
            return d['t'] - self.t0, np.hypot(d['pose.pose.position.x'] - ex,
                                              d['pose.pose.position.y'] - ey)
        return d['t'] - self.t0, d[field]


def fit(x, y):
    """Return (slope, r, n) of y against x, or None with too few points or no spread."""
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    if len(x) < MIN_POINTS or np.std(x) < 1e-6 or np.std(y) < 1e-9:
        return None
    return float(np.polyfit(x, y, 1)[0]), float(np.corrcoef(x, y)[0, 1]), len(x)


def _agrees(r):
    return r[1] > MIN_R and SLOPE[0] <= r[0] <= SLOPE[1]


def check(name, view, rec):
    """Return [(check, verdict, text)] for one check of one view ('local' or 'global')."""
    out = []
    if name == 'rates':
        for t in CHECK_TOPICS[view]:
            if not rec.has(t):
                out.append(('rates', 'N/A', f'{t}: absent'))
                continue
            tt = rec.data[t]['t']
            hz = (len(tt) - 1) / (tt[-1] - tt[0]) if len(tt) > 1 and tt[-1] > tt[0] else 0.0
            gap = float(np.diff(tt).max()) if len(tt) > 1 else float('nan')
            out.append(('rates', 'INFO', f'{t}: {hz:.1f} Hz, longest gap {gap:.2f} s'))
    elif name == 'frames':
        for t in CHECK_TOPICS[view]:
            if t not in rec.frames:
                out.append(('frames', 'N/A', f'{t}: absent'))
                continue
            want, got = EXPECT_FRAMES[t], rec.frames[t]
            ok = got[0] == want[0] and (want[1] is None or got[1] == want[1])
            out.append(('frames', 'PASS' if ok else 'FAIL',
                        f'{t}: {got[0]} -> {got[1] or "-"} '
                        f'(expected {want[0]} -> {want[1] or "-"})'))
    elif name == 'yaw_rate_agrees':
        ekf = EKF[view]
        if not (rec.has(ekf) and rec.has('/sensors/imu/data')):
            return [('yaw rate', 'N/A', 'a topic is absent')]
        e, i = rec.data[ekf], rec.data['/sensors/imu/data']
        r = fit(np.interp(e['t'], i['t'], i['angular_velocity.z']), e['twist.twist.angular.z'])
        if r is None:
            return [('yaw rate', 'N/A', 'no turning')]
        out.append(('yaw rate', 'PASS' if _agrees(r) else 'FAIL',
                    f'EKF against IMU: slope {r[0]:.3f}, r {r[1]:.3f} (right if slope ~1, '
                    f'r > {MIN_R})'))
    elif name == 'speed_agrees':
        ekf = EKF[view]
        if not (rec.has(ekf) and rec.has('/vehicle/odom')):
            return [('speed', 'N/A', '/vehicle/odom absent (no wheel odometry)')]
        e, w = rec.data[ekf], rec.data['/vehicle/odom']
        r = fit(np.interp(e['t'], w['t'], w['twist.twist.linear.x']), e['twist.twist.linear.x'])
        if r is None:
            return [('speed', 'N/A', 'not moving')]
        out.append(('speed', 'PASS' if _agrees(r) else 'FAIL',
                    f'EKF against wheel odometry: slope {r[0]:.3f}, r {r[1]:.3f}'))
    elif name == 'wheels_agree':
        ekf = EKF[view]
        if not (rec.has(ekf) and rec.has('/vehicle/wheels')):
            return [('wheels', 'N/A', '/vehicle/wheels absent (no wheel speeds)')]
        e, w = rec.data[ekf], rec.data['/vehicle/wheels']
        for side in ('front_left', 'front_right'):
            r = fit(np.interp(e['t'], w['t'], w[side]), e['twist.twist.linear.x'])
            if r is None:
                out.append(('wheels', 'N/A', f'{side}: not moving or not measured'))
                continue
            ok = r[1] > MIN_R and r[0] > 0
            out.append(('wheels', 'PASS' if ok else 'FAIL',
                        f'{side} against the EKF speed: slope {r[0]:.3f}, r {r[1]:.3f} '
                        f'(arrives, sign right)'))
    elif name == 'fixes_near_estimate':
        got = rec.series('/localization/gps/odom', 'dist_to(/localization/odom/global)')
        if got is None:
            return [('GPS fixes', 'N/A', 'a topic is absent')]
        d = got[1]
        out.append(('GPS fixes', 'INFO',
                    f'|fix - estimate|: median {np.median(d):.2f}, p95 '
                    f'{np.percentile(d, 95):.2f}, max {d.max():.2f} m (n {len(d)})'))
    else:
        raise ValueError(f'unknown check {name!r}')
    return out


def run_checks(views, rec):
    """Return {view: [(check, verdict, text)]} for every view's checks."""
    return {name: [row for c in view['checks'] for row in check(c, name, rec)]
            for name, view in views.items()}
