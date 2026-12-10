"""The Tests tab's Run is a laptop's: nothing that starts the car may turn it on."""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_no_launch_file_turns_run_on():
    """`aav_web --ladder-run` starts simulator tests: never from a launch file."""
    launches = [p for p in (ROOT / 'ros').glob('**/launch/*.launch.py')
                if not {'target', 'install', 'build'} & set(p.parts)]
    assert len(launches) > 10
    passes = [p.name for p in launches
              if "'--ladder-run'" in p.read_text() or '"--ladder-run"' in p.read_text()]
    assert passes == []


def test_only_the_tests_page_task_turns_run_on():
    """One task has it, on this computer only and not as the car."""
    lines = [line for line in (ROOT / 'pixi.toml').read_text().splitlines()
             if '--ladder-run' in line]
    assert [line.split(' = ')[0] for line in lines] == ['tests-page']
    assert 'tools/ros.sh --local ' in lines[0] and '--profile sim' in lines[0]
