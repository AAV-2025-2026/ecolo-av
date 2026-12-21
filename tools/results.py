"""
The one store of every test run's results (TODO 0.9 row 1).

The design: docs/designs/2026-12-21_results-website.md.

No ROS here, so the tests run anywhere (tools/tests/test_results.py).

One JSON Lines file a computer, `~/aav-tests/results/<machine>.jsonl` (`AAV_RESULTS_DIR`
moves the folder, `AAV_MACHINE` names the computer), a line a run, only ever added to:

| Field | Means |
|---|---|
| `v` | the record's version (1) |
| `id` | unique: time, tool, test, computer; `add` skips an `id` already there |
| `tool`, `test` | the tool (`benchmark`, `profile`...) and what it ran (`s-course`, `ndt-core`) |
| `time` | when it began, local time with its offset (ISO 8601) |
| `commit`, `dirty` | the commit checked out (9 characters); changes not committed |
| `machine`, `load` | the computer; its 1-minute load as the run began |
| `wall_s`, `passed` | how long it took; `True`, `False` or `None` (a measurement) |
| `numbers` | each a `name` (a `/` path), `value`, `unit`, `better` (`lower`, `higher`, `none`) |
| `files`, `note` | the run's own reports; a line of words |

Scores, not gates (Ben, 19 Nov): writing a record never fails a run. `add` says why it
couldn't and goes on.
"""

from dataclasses import asdict, dataclass, field
import datetime
import json
import math
import os
from pathlib import Path
import re
import socket
import subprocess
import sys

VERSION = 1
ROOT = Path(__file__).resolve().parent.parent
BETTER = ('lower', 'higher', 'none')


def folder():
    """Return where the store is: AAV_RESULTS_DIR, or ~/aav-tests/results."""
    return Path(os.environ.get('AAV_RESULTS_DIR')
                or Path.home() / 'aav-tests' / 'results').expanduser()


def machine():
    """Return this computer's name: AAV_MACHINE, or its host name up to the first dot."""
    name = os.environ.get('AAV_MACHINE') or socket.gethostname().split('.')[0]
    return re.sub(r'[^A-Za-z0-9_-]', '-', name).lower() or 'unknown'


def commit(root=ROOT):
    """Return (the commit checked out, 9 characters, and whether there are changes)."""
    def git(*args):
        try:
            return subprocess.run(['git', '-C', str(root), *args], capture_output=True,
                                  text=True, timeout=10).stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return ''
    head = git('rev-parse', '--short=9', 'HEAD') or 'unknown'
    return head, bool(git('status', '--porcelain', '--untracked-files=no'))


def load():
    """Return the computer's 1-minute load, or None where there is none."""
    try:
        return round(os.getloadavg()[0], 2)
    except (AttributeError, OSError):
        return None


def now():
    """Return the time now, local, with its offset, to the second."""
    return datetime.datetime.now().astimezone().replace(microsecond=0)


@dataclass
class Number:
    """One measured number of a run."""

    name: str
    value: float
    unit: str = ''
    better: str = 'none'

    def __post_init__(self):
        if self.better not in BETTER:
            raise ValueError(f'better: {self.better!r}, not one of {BETTER}')
        if not self.name or self.name.startswith('/') or self.name.endswith('/'):
            raise ValueError(f'a number needs a name, a path without an outer /: {self.name!r}')
        self.value = float(self.value)


@dataclass
class Record:
    """One run, as the store keeps it."""

    tool: str
    test: str
    time: str
    commit: str
    dirty: bool
    machine: str
    load: object = None
    wall_s: object = None
    passed: object = None
    numbers: list = field(default_factory=list)
    files: list = field(default_factory=list)
    note: str = ''
    run_id: str = ''    # the store's `id`
    v: int = VERSION

    def __post_init__(self):
        if not self.run_id:
            stamp = re.sub(r'[^0-9T]', '', self.time[:19])
            self.run_id = '-'.join([stamp, self.tool, slug(self.test), self.machine])

    def as_dict(self):
        """Return the record as one JSON object's dict, its numbers finite only."""
        out = asdict(self)
        out['id'] = out.pop('run_id')
        out['numbers'] = [asdict(n) for n in self.numbers if math.isfinite(n.value)]
        return out


def slug(text):
    """Return text as a short part of an id: letters, digits and dashes."""
    return re.sub(r'[^A-Za-z0-9]+', '-', str(text)).strip('-').lower() or 'run'


def record(tool, test, numbers=(), passed=None, files=(), note='', wall_s=None,
           when=None, at=None, root=ROOT, busy=None):
    """
    Return a Record for a run made on this computer now (or `when`, a datetime).

    `at`: (commit, dirty), if the run's own is known (a backfill); otherwise this checkout's.
    `busy`: the load as the run began; otherwise the load now.
    """
    head, dirty = at if at is not None else commit(root)
    when = when or now()
    return Record(tool=tool, test=test, time=when.isoformat(), commit=head, dirty=dirty,
                  machine=machine(), load=busy if busy is not None else load(),
                  wall_s=None if wall_s is None else round(float(wall_s), 2),
                  passed=passed, numbers=list(numbers),
                  files=[str(f) for f in files], note=note)


def path(name=None):
    """Return the store's file for a computer (this one by default)."""
    return folder() / f'{name or machine()}.jsonl'


def ids(file):
    """Return the ids already in a store's file."""
    try:
        with open(file) as f:
            return {json.loads(line).get('id') for line in f if line.strip()}
    except (OSError, ValueError):
        return set()


def write(records, file=None):
    """Add records to the store, skipping any whose id is there; return how many went in."""
    file = Path(file) if file else path()
    file.parent.mkdir(parents=True, exist_ok=True)
    have, added = ids(file), 0
    with open(file, 'a') as f:
        for r in records:
            if r.run_id in have:
                continue
            f.write(json.dumps(r.as_dict(), separators=(',', ':')) + '\n')
            have.add(r.run_id)
            added += 1
    return added


def add(*args, **kwargs):
    """
    Make a record (as `record`) and add it to the store; return it, or None if it couldn't.

    Never raises: the store must not break a test run. Why it failed goes to stderr.
    """
    try:
        r = record(*args, **kwargs)
        write([r])
        return r
    except TROUBLE as e:
        print(f'results: not stored: {e}', file=sys.stderr)
        return None


# What a store or a tool's files can raise; any of them is said, and the run goes on.
TROUBLE = (OSError, TypeError, ValueError, KeyError, IndexError, AttributeError)


def keep(make, *args, **kwargs):
    """
    Add a record to the store; return it, or None. Never raises (as `add`).

    `make`: a Record, or a function that makes one (or None) from `args`: made here, so a
    tool's file read wrong can't stop the tool either.
    """
    try:
        record = make(*args, **kwargs) if callable(make) else make
        if record is not None:
            write([record])
        return record
    except TROUBLE as e:
        print(f'results: not stored: {e}', file=sys.stderr)
        return None


def read(where=None):
    """Return every record (dicts) of every computer's file, oldest first; bad lines skipped."""
    where = Path(where) if where else folder()
    files = [where] if where.is_file() else sorted(where.glob('*.jsonl'))
    out = []
    for file in files:
        with open(file) as f:
            for line in f:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if isinstance(r, dict) and r.get('v') == VERSION:
                    out.append(r)
    return sorted(out, key=lambda r: r.get('time', ''))
