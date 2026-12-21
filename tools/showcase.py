#!/usr/bin/env python3
"""
The showcase: one command, a guided tour of what 0.8 can do, scene by scene, in Ravensim.

    pixi run showcase                 every scene, with the developer window (and the web page
                                      for the Lab); Enter = the next scene, p = pause, Ctrl-C
                                      stops everything
    pixi run showcase --list          the scenes
    pixi run showcase --scene 5       from scene 5 on
    pixi run showcase --only 2 3      only those
    pixi run showcase --headless      no windows: PASS or FAIL a scene, a table at the end

| # | Scene |
|---|---|
| 1 | the car drives University Drive in its lane (the lane layer) |
| 2 | a box in the lane: it goes round |
| 3 | a car ahead stops: it waits behind, then goes |
| 4 | cross traffic: it waits |
| 5 | a person in the lane: it waits, then passes slowly and wide |
| 6 | parked cars with one coming: it waits for the gap |
| 7 | a hard stop: the body on springs, the level body |
| 8 | RUN ALL: tests laid into a lot, the car driving itself to each start |
| 9 | the Lab: its checklist on the web page, the car on stands |

Each scene is a tool we already have (`showcase_scenes.py` says which), run as it is, so
each scene really checks what it shows: its caption says what happened ("waited 40 s
behind the stopped car, then went"). Scenes take 2-8 minutes each, most of it Ravensim
starting.

The captions: printed here, the developer window's title, its console (`/rosout`), and
every web page the scenes start (a file, `caption`, its name in `AAV_SHOWCASE`: aav_web's
`/api/about`). Between scenes those pages say "between scenes", not the red NO NEWS alarm.
With windows the developer window opens on each scene's Ravensim once it answers, the
showcase's own page (aav_web on port 8796 for the whole tour, its Views tab when
`pixi run web-views` has built them) opens once in the browser, and the Lab's page with
scene 9.

Every scene runs on one ROS domain (`--domain`, 173), this computer only (run through
`tools/ros.sh --local`); each tool and window in its own process group, stopped by its
groups (never by name). Pausing stops those groups (SIGSTOP): a long pause can run a
scene past its own wall-clock limits. The logs and each scene's files go to
`~/aav-tests/showcase/<time>/`.

Publishes /rosout (rcl_interfaces/Log): the captions, with windows only.
"""

import argparse
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.request

from _source_tree import ROOT
import showcase_scenes as scenes

DOMAIN = 173            # its ROS domain: at most 232, never the car's 42
SHOW_RESULT_S = 8.0     # s each result stays on screen with windows (Enter skips)
BOLD, PLAIN = ('\033[1m', '\033[0m') if sys.stdout.isatty() else ('', '')


def say(text, bold=False):
    print(f'{BOLD if bold else ""}showcase ({time.strftime("%H:%M:%S")}): {text}'
          f'{PLAIN if bold else ""}', flush=True)


class Keys:
    """One key at a time from the terminal (cbreak: Ctrl-C still stops), if there is one."""

    def __init__(self):
        self.saved = None
        if sys.stdin.isatty():
            import termios
            import tty
            self.saved = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())

    def poll(self, wait):
        if self.saved is None:
            time.sleep(wait)
            return None
        ready, _, _ = select.select([sys.stdin], [], [], wait)
        return sys.stdin.read(1) if ready else None

    def close(self):
        if self.saved is not None:
            import termios
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.saved)


class Captions:
    """The captions on /rosout, for the developer window's console (windows only)."""

    def __init__(self, on):
        self.node = None
        if not on:
            return
        try:
            import rclpy
            # The terminal prints its own captions: these go to /rosout only.
            rclpy.init(args=['--ros-args', '--disable-stdout-logs'])
            self.node = rclpy.create_node('showcase')
        except (ImportError, RuntimeError) as e:   # no ROS here: the terminal has them
            say(f'captions in the terminal only ({e})')

    def show(self, text):
        if self.node is not None:
            self.node.get_logger().info(text)

    def close(self):
        if self.node is not None:
            import rclpy
            self.node.destroy_node()
            rclpy.try_shutdown()


def process_table():
    return subprocess.run(['ps', '-A', '-o', 'pid=,ppid=,pgid='], capture_output=True,
                          text=True).stdout


def alive(group):
    try:
        os.killpg(group, 0)
        return True
    except (ProcessLookupError, PermissionError):
        return False


def signal_groups(groups, sig):
    for g in groups:
        try:
            os.killpg(g, sig)
        except (ProcessLookupError, PermissionError):
            pass


class Group:
    """A process started in its own group, and every group started under it."""

    def __init__(self, cmd, env, log=None, pipe=False):
        self.proc = subprocess.Popen(
            cmd, cwd=ROOT, env=env, start_new_session=True,
            stdout=subprocess.PIPE if pipe else (log or subprocess.DEVNULL),
            stderr=subprocess.STDOUT, text=pipe, bufsize=1 if pipe else -1)
        self.groups = [self.proc.pid]

    def look(self):
        """Note every group now under it (they may outlive their parent)."""
        for g in scenes.groups_under(process_table(), self.proc.pid, os.getpgid(0)):
            if g not in self.groups:
                self.groups.append(g)

    def pause(self, on):
        self.look()
        signal_groups(self.groups, signal.SIGSTOP if on else signal.SIGCONT)

    def stop(self, wait=30.0):
        """SIGINT each group, then SIGKILL what is left after `wait` s."""
        if self.proc.poll() is None:
            self.look()
        signal_groups(self.groups, signal.SIGCONT)
        signal_groups(self.groups, signal.SIGINT)
        end = time.monotonic() + wait
        while time.monotonic() < end and any(alive(g) for g in self.groups):
            time.sleep(0.5)
        signal_groups([g for g in self.groups if alive(g)], signal.SIGKILL)
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            pass


class Windows:
    """The developer window on a scene's Ravensim, and the Lab's page in the browser."""

    def __init__(self, env, folder):
        self.env, self.folder = env, folder
        self.window = None
        self.stopped = threading.Event()
        # Set once, at the end: the showcase's page stops waiting to open.
        self.stopped_all = threading.Event()
        self.thread = None

    def start(self, scene):
        self.stopped.clear()
        self.thread = threading.Thread(target=self.watch, args=(scene,), daemon=True)
        self.thread.start()

    def world(self):
        """Return the world the scene's Ravensim runs, once it answers; None until then."""
        got = subprocess.run(['ros2', 'param', 'get', '/simulator', 'world'], env=self.env,
                             capture_output=True, text=True, timeout=30)
        text = got.stdout.strip()
        if got.returncode != 0 or not text.startswith('String value is: '):
            return None
        return Path(text.split(': ', 1)[1]).stem

    def watch(self, scene):
        while not self.stopped.is_set():
            try:
                world = self.world()
            except subprocess.TimeoutExpired:
                world = None
            if world:
                break
            self.stopped.wait(5.0)
        if self.stopped.is_set():
            return
        log = open(self.folder / 'window.log', 'w')
        self.window = Group(['tools/dev_window.sh', '--live', '--title', scene.caption()],
                            dict(self.env, AAV_WORLD=world), log=log)
        say(f'the developer window opens on the {world} world')
        if scene.page:
            self.open_page(scene.page)

    def open_page(self, url):
        while not self.stopped.is_set():
            try:
                with urllib.request.urlopen(url.split('#')[0], timeout=3):
                    break
            except OSError:
                self.stopped.wait(3.0)
        opener = shutil.which('open') or shutil.which('xdg-open')
        if opener and not self.stopped.is_set():
            subprocess.run([opener, url])
            say(f'the page: {url}')

    def stop(self):
        self.stopped.set()
        if self.window is not None:
            self.window.stop(10.0)
            self.window = None


class Caption:
    """The caption file every scene's web page reads (`AAV_SHOWCASE`)."""

    def __init__(self, folder):
        self.path = folder / 'caption'

    def write(self, text):
        self.path.write_text(text + '\n')


class Page:
    """The showcase's own web page: one aav_web for the whole tour (windows only)."""

    def __init__(self, env, folder):
        self.group = Group(scenes.web_command(ROOT), env, log=open(folder / 'web.log', 'w'))
        self.url = f'http://127.0.0.1:{scenes.SHOW_PORT}/#views'
        say(f"the showcase's page: {self.url}")

    def show_when_up(self, stopped):
        """Open it in the browser once it answers (a thread: Ravensim starts meanwhile)."""
        def wait_open():
            for _ in range(60):
                if stopped.is_set():
                    return
                try:
                    with urllib.request.urlopen(self.url.split('#')[0], timeout=3):
                        break
                except OSError:
                    stopped.wait(2.0)
            opener = shutil.which('open') or shutil.which('xdg-open')
            if opener and not stopped.is_set():
                subprocess.run([opener, self.url])
        threading.Thread(target=wait_open, daemon=True).start()

    def stop(self):
        self.group.stop(10.0)


def build_window(env):
    """Build the developer window first, so it opens as soon as each scene's Ravensim runs."""
    say('building the developer window, if it changed (the first time: 2-5 min)...')
    # Through ros.sh: it gives our launch-only packages the lib/ rclrs links against.
    built = subprocess.run(['tools/ros.sh', '--local', 'cargo', 'build', '--release',
                            '--features', 'ros', '--manifest-path',
                            'ros/view/aav_dev_window/Cargo.toml'],
                           cwd=ROOT, env=env)
    if built.returncode != 0:
        say('the developer window did not build: the captions stay in the terminal')


def play(scene, run, env, keys, windows, captions, verbose, caption=None):
    """Run one scene; return (verdict, seconds, words)."""
    folder = run.folder(scene)
    folder.mkdir(parents=True, exist_ok=True)
    env = dict(env, AAV_SIM_LOG=str(folder / 'sim.log'))
    print()
    say('━' * 8 + f' {scene.caption()} ' + '━' * 8, bold=True)
    captions.show(scene.caption())
    if caption is not None:
        caption.write(scene.caption())
    if windows:
        windows.start(scene)
    t0 = time.monotonic()
    paused_s, paused_at = 0.0, None
    lines = []
    log = open(folder / 'scene.log', 'w')
    group = Group(scene.command(run), env, pipe=True)

    def read():
        for line in group.proc.stdout:
            log.write(line)
            lines.append(line)
            if verbose or scenes.ECHO.search(line):
                print('   ' + line.rstrip(), flush=True)
            # Each step on screen too: the console and the pages (Ben, 20 Dec: the Lab's
            # "steering steps 2 of 3", "IMU standing still 3:20 left").
            now = scenes.step(line)
            if now:
                captions.show(f'{scene.caption()}: {now}')
                if caption is not None:
                    caption.write(f'{scene.caption()}: {now}')
    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    verdict = None
    last_look = 0.0
    try:
        while group.proc.poll() is None:
            key = keys.poll(0.2)
            if key in ('\n', '\r'):
                say('Enter: on to the next scene')
                verdict = 'SKIPPED'
                break
            if key in ('p', 'P'):
                if paused_at is None:
                    paused_at = time.monotonic()
                    group.pause(True)
                    say('paused: p again to go on')
                else:
                    paused_s += time.monotonic() - paused_at
                    paused_at = None
                    group.pause(False)
                    say('on again')
            if paused_at is None and time.monotonic() - t0 - paused_s > scene.limit_s:
                verdict = 'FAIL'
                break
            if time.monotonic() - last_look > 5.0:
                group.look()
                last_look = time.monotonic()
    finally:
        group.stop()
        reader.join(10)
        log.close()
    seconds = time.monotonic() - t0
    text = ''.join(lines)
    if verdict == 'SKIPPED':
        words = 'skipped'
    elif verdict == 'FAIL':
        words = f'took over {scene.limit_s / 60:.0f} min: stopped'
    else:
        try:
            outcome = scene.judge(run, text, group.proc.returncode)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
            # A judge's error is a failed scene, not a crash.
            outcome = scenes.Outcome(False, f'could not judge it: {e}')
        verdict, words = ('PASS' if outcome.ok else 'FAIL'), outcome.words
    say(f'{verdict}  Scene {scene.number}: {words}', bold=True)
    captions.show(f'{verdict}: {words}')
    if caption is not None:
        caption.write(f'between scenes: Scene {scene.number} {verdict}: {words}')
    if windows and verdict != 'SKIPPED':
        end = time.monotonic() + SHOW_RESULT_S
        while time.monotonic() < end and keys.poll(0.2) not in ('\n', '\r'):
            pass
    if windows:
        windows.stop()
    return verdict, seconds, words


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--list', action='store_true', help='the scenes, then stop')
    ap.add_argument('--scene', type=int, default=1, help='start at this scene')
    ap.add_argument('--only', type=int, nargs='+', help='only these scenes')
    ap.add_argument('--headless', action='store_true',
                    help='no windows: PASS or FAIL each scene (the exit code: any FAIL)')
    ap.add_argument('--domain', type=int, default=DOMAIN, help=f'its ROS domain ({DOMAIN})')
    ap.add_argument('--verbose', action='store_true', help="every line of each tool's output")
    args = ap.parse_args(argv)
    if args.list:
        print(scenes.listing())
        return 0
    if not 0 < args.domain <= 232 or args.domain == 42:
        ap.error("--domain: 1 to 232, never the car's 42")
    try:
        chosen = scenes.pick(args.scene, args.only)
    except ValueError as e:
        ap.error(str(e))
    out = Path.home() / 'aav-tests' / 'showcase' / time.strftime('%Y-%m-%d_%H%M%S')
    out.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    caption = Caption(out)
    caption.write('starting')
    # Every aav_web a scene starts reads the caption (its /api/about): a planned restart
    # between scenes is a calm note on the page, not the red alarm.
    env = dict(os.environ, AAV_SIM_DOMAIN=str(args.domain), PYTHONUNBUFFERED='1',
               AAV_SHOWCASE=str(caption.path))
    run = scenes.Run(args.domain, out, ROOT, sys.executable, windows=not args.headless)
    say(f'{len(chosen)} scenes on ROS domain {args.domain} (this computer only); '
        f'{"no windows" if args.headless else "Enter = next scene, p = pause"}; '
        f'Ctrl-C stops everything. Files: {out}')
    if not args.headless:
        build_window(env)
    keys = Keys()
    captions = Captions(not args.headless)
    windows = None if args.headless else Windows(env, out)
    page = None if args.headless else Page(env, out)
    if page:
        page.show_when_up(windows.stopped_all)
    rows = []
    try:
        for scene in chosen:
            rows.append((scene, *play(scene, run, env, keys, windows, captions, args.verbose,
                                      caption)))
    except KeyboardInterrupt:
        print()
        say('Ctrl-C: everything stopped')
    finally:
        keys.close()
        caption.write('the showcase ended')
        if windows:
            windows.stopped_all.set()
            windows.stop()
        if page:
            page.stop()
        captions.close()
    table = scenes.summary(rows)
    print('\n' + table)
    (out / 'summary.md').write_text(table + '\n')
    return 0 if rows and all(r[1] == 'PASS' for r in rows) else 1


if __name__ == '__main__':
    sys.exit(main())
