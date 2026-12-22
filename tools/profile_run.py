#!/usr/bin/env python3
"""
Profile the whole stack on a fixed drive: which programs are overdoing it (0.7, P1).

    pixi run profile                  # the s-course once; the table, the top 3 printed
    pixi run profile s-course-walker  # another course of tools/courses
    pixi run profile --every 0.5      # a sample every half second (1 s)
    pixi run profile --launch watch:=true   # a sim.launch.py switch for the run (watching
                                            # ROS itself on: step 5 runs it on and off)

It drives a course in the simulator as `pixi run course` does (`tools/course_run.py`,
`tools/ros.sh --local`: this computer only, a free ROS domain of its own, its own process
group, stopped by that group if it overruns 20 min), and once a second looks at every
program of this workspace (psutil): the CPU seconds it has used and its memory. Each
program's CPU % is from those seconds (100 % = one core whole), so it is the same on a
Mac and on Linux. The numbers: `profile_usage.py` (no ROS, tested).

Run it on a quiet computer, one at a time: two runs side by side measure each other.

Into `--out` (~/aav-tests/profile/<time>-<course>/):
`profile.md` (the table, the heaviest first, the commit and the course's result),
`samples.csv` (seconds, program, CPU %, MB: a row a program a sample), `print.log`
(the course's own print) and the course's folder (`course/`).
Ends 0 whatever the drive did (the score is beside the table); 2: it could not start.
"""

import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import profile_usage as usage_maths
import results
import results_import

ROOT = Path(__file__).resolve().parent.parent
OUT = Path.home() / 'aav-tests' / 'profile'
OVERRUN = 20 * 60           # s: a run longer than this is stopped
TOP = 3


def say(what):
    """Print one line, with the time."""
    print(f'profile ({time.strftime("%H:%M:%S")}): {what}', flush=True)


def commit():
    """Return the commit checked out (short), `+` if the tree has changes."""
    def git(*args):
        return subprocess.run(['git', '-C', str(ROOT), *args], capture_output=True,
                              text=True).stdout.strip()
    head = git('rev-parse', '--short', 'HEAD') or 'unknown'
    return head + ('+' if git('status', '--porcelain', '--untracked-files=no') else '')


def look(psutil, skip):
    """
    Return [(pid, name, cpu seconds, MB)] for this workspace's programs.

    `skip`: pids left out: this profiler and what started it (the shell, pixi, ros.sh),
    whose command lines name this folder too.
    """
    seen = []
    root = str(ROOT)
    for proc in psutil.process_iter(['pid', 'cmdline']):
        try:
            cmdline = proc.info['cmdline'] or []
            if proc.info['pid'] in skip or not any(root in word for word in cmdline):
                continue
            name = usage_maths.program_name(cmdline)
            if not name or name in ('ros.sh', 'course_run', '_local_setup_util_sh'):
                continue
            with proc.oneshot():
                times = proc.cpu_times()
                mb = proc.memory_info().rss / (1024 * 1024)
            seen.append((proc.pid, name, times.user + times.system, mb))
        except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
            continue
    return seen


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().split('\n\n')[0])
    parser.add_argument('course', nargs='?', default='s-course',
                        help='a course of tools/courses (s-course)')
    parser.add_argument('--every', type=float, default=1.0, help='s between samples (1)')
    parser.add_argument('--out', type=Path, default=OUT, help=f'the folder ({OUT})')
    parser.add_argument('--launch', action='append', default=[], metavar='NAME:=VALUE',
                        help='a sim.launch.py switch for the run, again for more '
                             '(watch:=true: every Rust node watching itself)')
    args = parser.parse_args(argv)
    try:
        import psutil
    except ImportError:
        print('profile: needs psutil (inside pixi: pixi run profile)', file=sys.stderr)
        return 2
    if not (ROOT / 'tools' / 'courses' / f'{args.course}.yaml').exists():
        print(f'profile: no course {args.course} in tools/courses', file=sys.stderr)
        return 2

    switches = ''.join(f'-{s.replace(":=", "-")}' for s in args.launch)
    folder = args.out / f'{time.strftime("%Y-%m-%d-%H%M%S")}-{args.course}{switches}'
    folder.mkdir(parents=True, exist_ok=True)
    say(f'{args.course} on {commit()}, a sample every {args.every:g} s, into {folder}')
    command = [str(ROOT / 'tools/ros.sh'), '--local', 'python3',
               str(ROOT / 'tools/course_run.py'), args.course, '--out', str(folder / 'course'),
               *[word for switch in args.launch for word in ('--launch', switch)]]
    usage = usage_maths.Usage()
    me = psutil.Process()
    skip = {me.pid} | {parent.pid for parent in me.parents()}
    began = time.monotonic()
    busy = results.load()
    note = ''
    with (folder / 'print.log').open('w') as log, \
            (folder / 'samples.csv').open('w', newline='') as samples:
        rows = csv.writer(samples)
        rows.writerow(['s', 'program', 'cpu_pct', 'mb'])
        proc = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            while proc.poll() is None:
                if time.monotonic() - began > OVERRUN:
                    note = f'overran {OVERRUN // 60} min: stopped'
                    break
                now = time.monotonic()
                t = f'{now - began:.1f}'
                for name, (cpu, mb) in sorted(usage.add(now, look(psutil, skip)).items()):
                    if cpu is not None:
                        rows.writerow([t, name, f'{cpu:.1f}', f'{mb:.0f}'])
                time.sleep(max(0.0, args.every - (time.monotonic() - now)))
        except KeyboardInterrupt:
            note = 'stopped by Ctrl-C'
        finally:
            # Its own process group only: never another run's programs.
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()

    wall = time.monotonic() - began
    if not usage.programs:
        # The course never started (no campus world, a build missing): say its own words.
        tail = (folder / 'print.log').read_text(errors='replace').strip().splitlines()[-5:]
        print('profile: the course started no program; its last lines:', *tail,
              sep='\n  ', file=sys.stderr)
        return 2
    result = folder / 'course' / 'result.yaml'
    verdict = 'no score'
    if result.exists():
        import yaml
        found = yaml.safe_load(result.read_text()) or {}
        verdict = 'PASS' if found.get('passed') else f'FAIL ({found.get("why", "")})'
    lines = [f'# Profile: {args.course}', '',
             f'{time.strftime("%Y-%m-%d %H:%M")}, commit {commit()}, {wall:.0f} s, '
             f'{usage.samples} samples, the course: {verdict}' + (f'; {note}' if note else '')
             + (f'; with {" ".join(args.launch)}' if args.launch else ''),
             '', usage_maths.table(usage), '']
    (folder / 'profile.md').write_text('\n'.join(lines))
    # The one store (0.9): the same record a backfill makes, with this run's load and time.
    results.keep(results_import.profile_folder, folder, busy=busy, wall_s=wall)
    say(f'the course: {verdict}, {wall:.0f} s{"; " + note if note else ""}')
    print(usage_maths.table(usage, top=TOP))
    say(f'every program: {folder / "profile.md"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
