"""
The nightly driving scores' numbers: one row a run, the CSV, the graph (`tools/nightly.py`).

No ROS here, so the tests run anywhere (tools/tests/test_nightly_scores.py).

Scores, not gates (Ben, 19 Nov): a run that fails is a row like any other, and nothing
here fails a build. One row a run:

| Column | Means |
|---|---|
| `date`, `commit` | when it ran (local time), and the commit it ran on (`+` if changed) |
| `test`, `run` | `s-course`, `s-course-walker` or `parked-car`; 1, 2, 3 that night |
| `passed` | `1`, `0`, or empty: no score (the run could not be made) |
| `gates` | a course's gates passed, `5/5`; the parked car's: `named`, `not named` |
| `time_s` | a course: start to the last gate (sim time); the parked car: empty |
| `closest_m` | a course: the car to the nearest cone; the parked car: our body to its body |
| `box_m` | the parked car: its box's longest side once named (a car long: 4.5) |
| `cpu_pct`, `mem_mb` | the run's programs (this workspace's): mean % of a core, peak MB |
| `load` | the computer's 1-minute load as the run began |
| `wall_s`, `note` | how long it took; why no score, or the run's own line |
"""

import csv
from dataclasses import asdict, dataclass, fields
import math
import re

TESTS = ('s-course', 's-course-walker', 'parked-car')


@dataclass
class Row:
    """One run's scores, as the CSV keeps them."""

    date: str
    commit: str
    test: str
    run: int
    passed: str = ''
    gates: str = ''
    time_s: str = ''
    closest_m: str = ''
    box_m: str = ''
    cpu_pct: str = ''
    mem_mb: str = ''
    load: str = ''
    wall_s: str = ''
    note: str = ''


COLUMNS = [f.name for f in fields(Row)]


def number(value, digits=2):
    """Return a float as CSV text; '' for None or not finite."""
    if value is None or not math.isfinite(value):
        return ''
    return f'{value:.{digits}f}'


def from_course(result):
    """
    Return (passed, gates, time_s, closest_m, note) from a course's result.yaml (a dict).

    `None` (no file: the run could not be made) gives no score.
    """
    if not result:
        return '', '', '', '', 'no score'
    gates = next((a['what'] for a in result.get('answers', [])
                  if a.get('question', '').startswith('Through every gate')), '')
    gates = gates.replace(' of ', '/')
    passed = '1' if result.get('passed') else '0'
    return (passed, gates, number(result.get('seconds'), 1),
            number(result.get('closest_m')), result.get('why') or '')


PARKED = re.compile(r'^(PASS|FAIL)\s+parked car: (.*)$', re.M)


def from_parked(output):
    """
    Return (passed, gates, closest_m, box_m, note) from `sim-check --parked-car-only`'s print.

    `gates` is `named` or `not named` (did the camera name it a vehicle); the note says
    how it went (round it, stopped before it). No result line: no score.
    """
    found = PARKED.findall(output or '')
    if not found:
        return '', '', '', '', 'no score'
    verdict, detail = found[-1]
    if detail.startswith('NOT RUN') or 'not driven' in detail:
        return '', '', '', '', detail[:120]
    named = 'not named' if 'never named a vehicle' in detail else 'named'
    closest = re.search(r'([\d.]+) m clear at the closest', detail)
    box = re.search(r'([\d.]+) m once named', detail)
    how = next((h for h in ('went round it and reached the goal', 'stopped before it',
                            'passed it but did not reach the goal') if h in detail), '')
    return ('1' if verdict == 'PASS' else '0', named,
            closest.group(1) if closest else '', box.group(1) if box else '', how)


def append(path, row):
    """Add one row to the CSV at `path`, its header first if the file is new."""
    new = not path.exists() or path.stat().st_size == 0
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('a', newline='') as f:
        out = csv.DictWriter(f, fieldnames=COLUMNS)
        if new:
            out.writeheader()
        out.writerow(asdict(row))


def read(path):
    """Every row of the CSV at `path` (dicts), oldest first; [] if there is none."""
    if not path.exists():
        return []
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def nights(rows, test):
    """
    One test's rows by night: [(date, passed, runs, [(time_s, closest_m, passed)...])].

    A night is the date's day (YYYY-MM-DD). `passed` counts the runs with a score that
    passed; `runs` every run, a run with no score too.
    """
    out = {}
    for r in rows:
        if r['test'] != test:
            continue
        day = r['date'][:10]
        passed, runs, points = out.get(day, (0, 0, []))
        point = (float(r['time_s']) if r['time_s'] else None,
                 float(r['closest_m']) if r['closest_m'] else None,
                 r['passed'] == '1')
        out[day] = (passed + (r['passed'] == '1'), runs + 1, points + [point])
    return [(day, *out[day]) for day in sorted(out)]


def summary(rows, date):
    """Lines for one night's rows (`date`'s day): each test's passes and its numbers."""
    day = [r for r in rows if r['date'][:10] == date[:10]]
    lines = []
    for test in TESTS:
        mine = [r for r in day if r['test'] == test]
        if not mine:
            continue
        passed = sum(r['passed'] == '1' for r in mine)
        each = '; '.join(
            ', '.join(x for x in (
                'PASS' if r['passed'] == '1' else 'FAIL' if r['passed'] == '0' else 'no score',
                r['gates'], f"{r['time_s']} s" if r['time_s'] else '',
                f"{r['closest_m']} m closest" if r['closest_m'] else '',
                f"box {r['box_m']} m" if r['box_m'] else '') if x)
            for r in mine)
        lines.append(f'{test}: {passed} of {len(mine)} passed ({each})')
    return lines


# The graph's colours: one series a panel (the dataviz skill's slot 1), text in greys.
INK, SOFT, MARK, GRID = '#191919', '#666666', '#257de0', '#e6e6e6'
PANELS = (('passed', 'passed, of the runs'),
          ('time_s', 'time to the end (s)'),
          ('closest_m', 'closest (m)'))


def draw(rows, path):
    """
    Draw the score over time into `path` (PNG): a row of panels a test.

    Columns: the runs passed each night (a bar, out of the runs), each run's time and its
    closest. A run that passed is a filled dot, one that failed a hollow one, so a pass
    is never told by colour alone. Returns the path, or None with no rows.
    """
    if not rows:
        return None
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    tests = [t for t in TESTS if any(r['test'] == t for r in rows)]
    days = sorted({r['date'][:10] for r in rows})
    where = {d: i for i, d in enumerate(days)}
    fig, axes = plt.subplots(len(tests), len(PANELS), squeeze=False,
                             figsize=(4.2 * len(PANELS), 2.6 * len(tests) + 0.6))
    for row, test in enumerate(tests):
        for col, (key, title) in enumerate(PANELS):
            ax = axes[row][col]
            for side in ('top', 'right'):
                ax.spines[side].set_visible(False)
            for side in ('left', 'bottom'):
                ax.spines[side].set_color(SOFT)
            ax.tick_params(colors=SOFT, labelsize=8)
            ax.grid(axis='y', color=GRID, linewidth=0.8)
            ax.set_axisbelow(True)
            ax.set_title(f'{test}: {title}' if col == 0 else title, fontsize=9,
                         color=INK, loc='left')
            for day, passed, runs, points in nights(rows, test):
                x = where[day]
                if key == 'passed':
                    ax.bar(x, passed, width=0.5, color=MARK)
                    ax.bar(x, runs, width=0.5, fill=False, edgecolor=SOFT, linewidth=0.8)
                    ax.text(x, runs, f'{passed}/{runs}', ha='center', va='bottom',
                            fontsize=8, color=INK)
                    continue
                at = 0 if key == 'time_s' else 1
                for n, point in enumerate(points):
                    value, ok = point[at], point[2]
                    if value is None:
                        continue
                    dx = (n - (len(points) - 1) / 2) * 0.08
                    ax.plot(x + dx, value, 'o', markersize=6, markeredgewidth=1.5,
                            color=MARK, markerfacecolor=MARK if ok else 'white')
            if key == 'passed':
                ax.set_ylim(0, max(int(r['run']) for r in rows) + 1)
                ax.yaxis.get_major_locator().set_params(integer=True)
            elif not ax.lines:
                ax.text(0.5, 0.5, 'not measured for this test', transform=ax.transAxes,
                        ha='center', va='center', fontsize=8, color=SOFT)
                ax.set_yticks([])
            ax.set_xticks(range(len(days)))
            ax.set_xticklabels([d[5:] for d in days], fontsize=8)
            ax.set_xlim(-0.6, len(days) - 0.4)
    fig.suptitle('Nightly driving scores (filled: passed, hollow: failed)', fontsize=11,
                 color=INK, x=0.01, ha='left')
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path
