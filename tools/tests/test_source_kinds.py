"""
Every file that handles the source kind REPLAY also handles STANDS (the digital twin, step 6).

aav_interfaces/SensorSource has STANDS = 4: the real car on its stands, fed a pose on the
campus. A reader of source kinds that knows REPLAY but not STANDS would show it as
UNKNOWN, or worse, fall into another kind's branch. So: a file in ros/ or tools/ that
names REPLAY (as a word, or an enum's `::Replay`) must name STANDS too (`STANDS`,
`::Stands`), and say there how it treats it: shown as STANDS, never as REAL.
"""

import os
import re
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SUFFIXES = ('.py', '.rs', '.html', '.js', '.msg')
REPLAY = re.compile(r'\bREPLAY\b|::Replay\b')
STANDS = re.compile(r'\bSTANDS\b|::Stands\b')
# Files that say REPLAY but not about a source kind, each with why.
NOT_A_SOURCE_KIND = {
    # The map's driver card: "replay" is twist_mux's slot (replay_commands.sh), a driver.
    'ros/hud/aav_hud/crates/map-core/src/debug.rs',
}


def files():
    out = subprocess.run(['git', 'ls-files', 'ros', 'tools'], cwd=ROOT, check=True,
                         capture_output=True, text=True).stdout.split()
    return [f for f in out if f.endswith(SUFFIXES)]


def test_every_file_that_handles_replay_handles_stands():
    missing = []
    for name in files():
        if name in NOT_A_SOURCE_KIND:
            continue
        try:
            with open(os.path.join(ROOT, name), encoding='utf-8') as f:
                text = f.read()
        except (FileNotFoundError, UnicodeDecodeError):
            continue
        if REPLAY.search(text) and not STANDS.search(text):
            missing.append(name)
    assert not missing, ('these handle REPLAY but not STANDS (the real car on its stands, '
                         'SensorSource 4): ' + ', '.join(missing))


def test_the_exceptions_still_say_replay():
    for name in NOT_A_SOURCE_KIND:
        with open(os.path.join(ROOT, name), encoding='utf-8') as f:
            assert REPLAY.search(f.read()), f'{name}: no longer an exception, drop it'


def test_the_message_has_stands_four():
    path = os.path.join(ROOT, 'ros/ecolo_msgs/aav_interfaces/msg/SensorSource.msg')
    with open(path, encoding='utf-8') as f:
        assert re.search(r'^uint8 STANDS=4\b', f.read(), re.M)
