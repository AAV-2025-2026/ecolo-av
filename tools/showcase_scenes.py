"""
The showcase's scenes: what each runs, and how its outcome becomes a caption. No ROS.

`tools/showcase.py` runs them; `tools/tests/test_showcase_scenes.py` tests this file.

| # | Scene | Runs | Judged by |
|---|---|---|---|
| 1 | in its lane | `controller_compare.py`, the lane layer | reached; `lane_score.keep_right` |
| 2 | round a box | `sim_check.py --pass-wait-case box` | its `pass or wait: box` line |
| 3 | behind a car that stops | `--pass-wait-case traffic` | `pass or wait: traffic` |
| 4 | cross traffic | `--movers-case 'cross traffic'` | `mover: cross traffic` |
| 5 | a person in the lane | `--pass-wait-case person` | `pass or wait: person` |
| 6 | parked cars, one coming | `--pass-wait-case long-blocked` | `pass or wait: long-blocked` |
| 7 | a hard stop | `hard_stop.py --runs 1` | its `summary.json` |
| 8 | RUN ALL | `run_all.py --tests steer` | its exit and hidden against found |
| 9 | the Lab | `lab_session.py --minutes 1`, the level body on | its checklist and fits |

Each scene's command is built for one ROS domain and one output folder (`Run`).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from typing import Callable, Dict, List, Optional, Sequence, Tuple

# A tool's result line: `PASS  name: detail` (sim_check's `result`).
RESULT = re.compile(r'^(PASS|FAIL|INFO)\s+(.+?): (.*)$')
# What reaches the terminal from a tool's output (the rest goes to its log).
ECHO = re.compile(r'^(PASS|FAIL)\s|^\w+ \(\d\d:\d\d:\d\d\): |^hard stop: |^ +\d+ of \d+ done')
# The Lab's page in the browser.
LAB_PORT = 8795
# The showcase's own page (with windows): one aav_web for the whole tour, on its domain, so
# the page never loses it between scenes.
SHOW_PORT = 8796


@dataclass(frozen=True)
class Run:
    """Where one showcase runs: its ROS domain, its folder, the repository."""

    domain: int
    out: Path
    root: Path
    python: str = 'python3'
    # With windows: the tools' own scenes get the chase camera (cameras:=chase), so the
    # developer window has a picture (Ben, 20 Dec: "no picture yet" in scenes 7 and 8).
    windows: bool = False

    def chase(self) -> List[str]:
        """Return the launch switch for the chase camera alone, with windows; none headless."""
        return ['cameras:=chase'] if self.windows else []

    def folder(self, scene: 'Scene') -> Path:
        return self.out / f'{scene.number}-{scene.key}'


@dataclass(frozen=True)
class Outcome:
    """A scene's verdict and its one line for the screen."""

    ok: bool
    words: str


@dataclass(frozen=True)
class Scene:
    """One scene: its number, short key, title, command and judge."""

    number: int
    key: str
    title: str
    command: Callable[[Run], List[str]]
    judge: Callable[[Run, str, int], Outcome]
    limit_s: float = 900.0
    # Opened in the browser with windows (the Lab's checklist page).
    page: Optional[str] = None

    def caption(self) -> str:
        return f'Scene {self.number} of {len(SCENES)}: {self.title}'


# A tool's progress line (`lab_sim (18:28:53): 8: STEERING STEPS, run 1 of 3`): its step.
STEP = re.compile(r'^\w+ \(\d\d:\d\d:\d\d\): (\S.*)$')


def step(line: str) -> Optional[str]:
    """Return a tool's progress line's words, for the scene's caption; None for any other."""
    m = STEP.match(line.strip())
    return m.group(1).strip() if m else None


def results(text: str) -> List[Tuple[str, Optional[bool], str]]:
    """Every `PASS|FAIL|INFO  name: detail` line, as (name, ok, detail)."""
    out = []
    for line in text.splitlines():
        m = RESULT.match(line.strip())
        if m:
            ok = None if m.group(1) == 'INFO' else m.group(1) == 'PASS'
            out.append((m.group(2), ok, m.group(3)))
    return out


def number(pattern: str, text: str) -> Optional[float]:
    """Return the first number `pattern` (one group) finds in `text`, or None."""
    m = re.search(pattern, text)
    return float(m.group(1)) if m else None


def first_fail(found) -> str:
    """Return the first failed line before the scene's own, short (start-up, the graph)."""
    for name, ok, detail in found:
        if ok is False:
            return f'{name} failed: {detail[:160]}'
    return 'no result line (see the log)'


def sim_check_judge(name: str, words: Callable[[str], str]) -> Callable[[Run, str, int], Outcome]:
    """Judge a sim_check scene by its line starting `name`, captioned by `words(detail)`."""
    # Its name holds ': ' itself (`pass or wait: box`), so it is matched whole.
    line = re.compile(rf'^(PASS|FAIL)\s+{re.escape(name)}: (.*)$', re.M)
    touch = re.compile(r'^FAIL\s+nothing touched(?: \(.*?\))?: (.*)$', re.M)

    def judge(run: Run, text: str, code: int) -> Outcome:
        mine = line.findall(text)
        if not mine:
            return Outcome(False, first_fail(results(text)))
        verdict, detail = mine[-1]
        # The bodies touched (Ravensim's contacts): a fail, whatever the scene's line says.
        hit = touch.findall(text)
        if hit:
            return Outcome(False, f'{hit[-1]}; {words(detail)}')
        return Outcome(verdict == 'PASS', words(detail))
    return judge


def sim_check(*flags: str) -> Callable[[Run], List[str]]:
    def command(run: Run) -> List[str]:
        return [run.python, 'tools/sim_check.py', *flags]
    return command


def reached(detail: str) -> str:
    return 'did not reach its goal' if 'did not reach' in detail else 'reached its goal'


def box_words(detail: str) -> str:
    out = number(r'([\d.]+) m out beside it', detail)
    waited = 'never waited' not in detail
    return (f'went round the box {out:.1f} m out, '
            f'{"but waited as if traffic" if waited else "never waiting"}; {reached(detail)}'
            if out is not None else detail)


def traffic_words(detail: str) -> str:
    stood = number(r'stood (\d+) s behind it', detail)
    gap = number(r'([\d.]+) m behind it', detail)
    held = 'waited as traffic' in detail and 'never waited' not in detail
    if stood is None:
        return detail
    return (f'waited {stood:.0f} s behind the stopped car ({gap:.1f} m back, '
            f'{"as traffic" if held else "not as traffic"}), then went: {reached(detail)}')


def cross_words(detail: str) -> str:
    stood = number(r'stood (\d+) s', detail)
    clear = number(r'([\d.]+) m clear', detail)
    held = 'never held' not in detail
    if stood is None:
        return detail
    return (f'{"held" if held else "never held"} for the crossing car ({stood:.0f} s standing '
            f'while it crossed, '
            f'{clear:.1f} m clear), then went: {reached(detail)}')


def person_words(detail: str) -> str:
    first = number(r'first out (\d+) s', detail)
    clear = number(r'([\d.]+) m clear', detail)
    speed = number(r'at most ([\d.]+) m/s beside', detail)
    if first is None or clear is None:
        return detail
    return (f'waited {first:.0f} s for the person, then passed slowly ({speed:.1f} m/s) '
            f'and wide ({clear:.2f} m clear): {reached(detail)}')


def blocked_words(detail: str) -> str:
    stood = number(r'stood (\d+) s', detail)
    out = number(r'at most ([\d.]+) m out while', detail)
    if stood is None or out is None:
        return detail
    zone = '; but the stop zone had to stop it' if 'the stop zone fired' in detail else ''
    return (f'waited {stood:.0f} s for the gap ({out:.1f} m out at most while it came), '
            f'then passed both parked cars: {reached(detail)}{zone}')


def lane_command(run: Run) -> List[str]:
    return [run.python, 'tools/controller_compare.py', '--trackers', 'mpc', '--tours',
            'university', '--legs', '2', '--domain', str(run.domain),
            '--out', str(run.folder(SCENES[0])), '--launch', 'path:=lane']


def lane_numbers(rows: Sequence[dict], lanes) -> Dict[str, float]:
    """Seconds on a road and the shares in the lane and over the centre line, all legs."""
    import lane_score
    road = inside = two_way = over = 0.0
    for row in rows:
        if not row.get('track'):
            continue
        k = lane_score.keep_right(lanes, row['track'])
        road += k.road_s
        inside += k.in_lane * k.road_s
        two_way += k.two_way_s
        over += k.over_centre * k.two_way_s
    return {'road_s': road, 'in_lane': inside / road if road else math.nan,
            'over_centre': over / two_way if two_way else 0.0}


def lane_judge(run: Run, text: str, code: int) -> Outcome:
    path = run.folder(SCENES[0]) / 'results.json'
    if not path.is_file():
        return Outcome(False, f'no results.json (exit {code}): see the log')
    rows = json.loads(path.read_text())
    legs = [r for r in rows if r.get('row')]
    got = sum(1 for r in legs if r['row'].get('reached'))
    metres = sum(r['row'].get('driven_m', 0.0) for r in legs)
    from aav_description import lane_map
    lanes = lane_map.load(str(run.root / 'maps' / 'campus' / 'lanes.yaml'))
    n = lane_numbers(rows, lanes)
    ok = code == 0 and got == len(legs) and legs != [] and n['in_lane'] >= 0.9
    return Outcome(ok, f'{got} of {len(legs)} legs reached, {metres:.0f} m from lot P4 down '
                       f'University Drive; in its lane {100 * n["in_lane"]:.0f} % of '
                       f'{n["road_s"]:.0f} s on the road')


def hard_stop_judge(run: Run, text: str, code: int) -> Outcome:
    path = run.folder(SCENES[6]) / 'summary.json'
    if not path.is_file():
        return Outcome(False, f'no summary.json (exit {code}): see the log')
    s = json.loads(path.read_text())
    mean = (s.get('bias_pct') or s.get('fresh_noise_pct') or {}).get('mean_pct')
    live = (s.get('live_pct') or {}).get('mean_pct')
    if mean is None:
        return Outcome(False, s.get('verdict', 'no verdict'))
    good = s.get('verdict') == 'good'
    return Outcome(good, f'stopped hard from 3 m/s on springs; the level body read '
                         f'{mean:+.0f} % off the true sway (mean of 64 replays; this stop '
                         f'{live:+.0f} %): {"good" if good else s.get("verdict")}')


def run_all_judge(run: Run, text: str, code: int) -> Outcome:
    planned = len(re.findall(r'^run_all \(.*?\): +\w+ run \d+: start ', text, re.M))
    starts = len(re.findall(r'^run_all \(.*?\): \w+ run \d+: driven to its start', text, re.M))
    area = re.search(r'the area (\d+ x \d+ m)', text)
    found = re.findall(r'(steer_lag|steer_dead_time): hidden ([\d.]+), found ([\d.]+)', text)
    ended = re.search(r'RUN ALL ENDED: (.*?)\. Nothing taken', text)
    if ended:
        return Outcome(False, f'RUN ALL ended: {ended.group(1)}')
    if not found:
        return Outcome(False, f'nothing found (exit {code}): see the log')
    pairs = ', '.join(f'{k.replace("steer_", "")} {f} s (hidden {h})' for k, h, f in found)
    lot = f'a {area.group(1)} lot' if area else 'the lot'
    return Outcome(code == 0, f'{planned} steering runs planned into {lot}, the car drove '
                              f'itself to {starts} starts; found {pairs}')


def lab_judge(run: Run, text: str, code: int) -> Outcome:
    done = re.search(r'^ +(\d+) of (\d+) done', text, re.M)
    lags = re.findall(r'lag ([\d.]+) s \(hidden ([\d.]+)\)', text)
    imu = re.search(r'^# verdict: (\w+)', text, re.M)
    if not done:
        return Outcome(False, f'no checklist (exit {code}): see the log')
    words = f'{done.group(1)} of {done.group(2)} checklist steps done'
    if lags:
        words += f'; steering lag found {lags[-1][0]} s (hidden {lags[-1][1]})'
    if imu:
        words += f"; the IMU's noise: {imu.group(1)} against Betsi's"
    # The walkers are left to a person: every step but one done is the session's end.
    return Outcome(code == 0 and int(done.group(1)) >= int(done.group(2)) - 1 and bool(lags),
                   words)


SCENES: Tuple[Scene, ...] = (
    Scene(1, 'lane', 'the car drives University Drive in its lane (the lane layer)',
          lane_command, lane_judge),
    Scene(2, 'box', 'a box in the lane: the car goes round it',
          sim_check('--pass-wait-only', '--pass-wait-case', 'box'),
          sim_check_judge('pass or wait: box', box_words)),
    Scene(3, 'traffic', 'a car ahead stops: the car waits behind it, then goes',
          sim_check('--pass-wait-only', '--pass-wait-case', 'traffic'),
          sim_check_judge('pass or wait: traffic', traffic_words)),
    Scene(4, 'cross-traffic', 'a car crosses the road ahead: the car waits for it',
          sim_check('--movers-only', '--movers-case', 'cross traffic'),
          sim_check_judge('mover: cross traffic', cross_words)),
    Scene(5, 'person', 'a person stands in the lane: the car waits, then passes slowly and wide',
          sim_check('--pass-wait-only', '--pass-wait-case', 'person'),
          sim_check_judge('pass or wait: person', person_words)),
    Scene(6, 'parked-cars', 'parked cars with one coming: the car waits for the gap, then passes',
          sim_check('--pass-wait-only', '--pass-wait-case', 'long-blocked'),
          sim_check_judge('pass or wait: long-blocked', blocked_words)),
    Scene(7, 'hard-stop', 'a hard stop: the body on springs, and the level body',
          lambda run: [run.python, 'tools/hard_stop.py', '--runs', '1',
                       '--domain', str(run.domain), '--out', str(run.folder(SCENES[6])),
                       *run.chase()],
          hard_stop_judge),
    Scene(8, 'run-all', 'RUN ALL: the tests laid into a lot, the car driving to each start',
          # With windows in the lot world (tools/lot_world.py): the lot to see.
          lambda run: [run.python, 'tools/run_all.py', '--tests', 'steer',
                       '--domain', str(run.domain),
                       *(['--world', 'lot', '--launch', *run.chase()] if run.windows else [])],
          run_all_judge, limit_s=1500.0),
    Scene(9, 'lab', 'the Lab: the checklist on the web page, the car on stands',
          lambda run: [run.python, 'tools/lab_session.py', '--minutes', '1',
                       '--domain', str(run.domain), '--port', str(LAB_PORT),
                       # Watch's IMU noise and body lines (Ben, 20 Dec: "No level body").
                       '--launch', 'level_body:=true', 'body_springs:=true', *run.chase()],
          lab_judge, limit_s=1500.0, page=f'http://127.0.0.1:{LAB_PORT}/#places'),
)


def web_command(root: Path, port: int = SHOW_PORT) -> List[str]:
    """Return the showcase's own page: aav_web on `port`, its Views tab when built."""
    cmd = ['ros2', 'launch', 'aav_hud', 'web.launch.py', f'port:={port}', 'profile:=sim',
           'cameras:=false', f'places:={root}']
    dist = root / 'ros' / 'view' / 'aav_web_views' / 'dist'
    if (dist / 'manifest.json').is_file():
        cmd += [f'views:={dist}', f'views_assets:={root / "maps" / "campus"}',
                f'maps:={root / "maps"}']
    return cmd


def pick(start: int = 1, only: Optional[Sequence[int]] = None) -> List[Scene]:
    """Return the scenes to play: from `start` on, or only `only`'s. ValueError if none."""
    numbers = {s.number for s in SCENES}
    asked = set(only or ()) | {start}
    if not asked <= numbers:
        raise ValueError(f'no scene {sorted(asked - numbers)}: 1 to {len(SCENES)}')
    if only:
        return [s for s in SCENES if s.number in set(only)]
    return [s for s in SCENES if s.number >= start]


def listing() -> str:
    """Return the scenes, one a line."""
    return '\n'.join(f'{s.number}  {s.key:<14} {s.title}' for s in SCENES)


def groups_under(table: str, root_pid: int, own_pgid: int) -> List[int]:
    """
    Return the groups of `root_pid` and all under it, from `ps -A -o pid=,ppid=,pgid=`.

    The showcase's own group is never among them (it must not stop itself).
    """
    children: Dict[int, List[int]] = {}
    pgid: Dict[int, int] = {}
    for line in table.splitlines():
        parts = line.split()
        if len(parts) != 3 or not all(p.isdigit() for p in parts):
            continue
        pid, ppid, group = (int(p) for p in parts)
        children.setdefault(ppid, []).append(pid)
        pgid[pid] = group
    seen, todo, out = set(), [root_pid], []
    while todo:
        pid = todo.pop()
        if pid in seen:
            continue
        seen.add(pid)
        group = pgid.get(pid)
        if group is not None and group != own_pgid and group not in out:
            out.append(group)
        todo.extend(children.get(pid, ()))
    return out


def summary(rows: Sequence[Tuple[Scene, str, float, str]]) -> str:
    """Return the end table: scene, PASS/FAIL/SKIPPED, minutes, the caption."""
    lines = ['| # | Scene | Result | Time | What it showed |', '|---|---|---|---|---|']
    for scene, verdict, seconds, words in rows:
        lines.append(f'| {scene.number} | {scene.key} | {verdict} | {seconds / 60:.1f} min | '
                     f'{words} |')
    total = sum(r[2] for r in rows)
    lines.append(f'\nTotal {total / 60:.1f} min; '
                 f'{sum(1 for r in rows if r[1] == "PASS")} of {len(rows)} passed.')
    return '\n'.join(lines)
