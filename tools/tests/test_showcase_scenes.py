"""The showcase's scenes: the list, the commands, the judges and captions, the process tree."""

import json
from pathlib import Path

import pytest
import showcase_scenes as sc

RUN = sc.Run(173, Path('/tmp/showcase-test'), Path('/repo'), 'python3')


def by_key(key):
    return next(s for s in sc.SCENES if s.key == key)


def test_nine_scenes_in_order():
    assert [s.number for s in sc.SCENES] == list(range(1, 10))
    assert [s.key for s in sc.SCENES] == [
        'lane', 'box', 'traffic', 'cross-traffic', 'person', 'parked-cars', 'hard-stop',
        'run-all', 'lab']
    assert sc.SCENES[1].caption() == 'Scene 2 of 9: a box in the lane: the car goes round it'
    assert len(sc.listing().splitlines()) == 9


def test_pick():
    assert [s.number for s in sc.pick(5)] == [5, 6, 7, 8, 9]
    assert [s.number for s in sc.pick(1, [3, 2])] == [2, 3]
    with pytest.raises(ValueError):
        sc.pick(10)
    with pytest.raises(ValueError):
        sc.pick(1, [0])


def test_every_command_on_the_run_domain():
    for scene in sc.SCENES:
        cmd = scene.command(RUN)
        assert cmd[0] == 'python3' and cmd[1].startswith('tools/')
        assert (Path(__file__).resolve().parents[2] / cmd[1]).is_file(), cmd[1]
        if 'sim_check' not in cmd[1]:
            assert cmd[cmd.index('--domain') + 1] == '173'
    assert by_key('cross-traffic').command(RUN)[-2:] == ['--movers-case', 'cross traffic']
    assert '--out' in by_key('hard-stop').command(RUN)


def test_the_lab_and_the_hard_stop_have_the_level_body():
    # Watch's IMU noise and body lines (Ben, 20 Dec: "No level body" in the showcase).
    lab = by_key('lab').command(RUN)
    assert lab[lab.index('--launch') + 1:] == ['level_body:=true', 'body_springs:=true']
    import hard_stop
    assert {'level_body:=true', 'body_springs:=true'} <= set(hard_stop.LAUNCH)


def test_with_windows_the_tools_scenes_have_the_chase_camera():
    # Ben, 20 Dec: "no picture yet" in scenes 7 and 8. Headless, the tools as they are.
    shown = sc.Run(173, Path('/tmp/showcase-test'), Path('/repo'), 'python3', windows=True)
    for key in ('hard-stop', 'lab'):
        assert 'cameras:=chase' in by_key(key).command(shown)
        assert 'cameras:=chase' not in by_key(key).command(RUN)
    run_all = by_key('run-all').command(shown)
    assert run_all[run_all.index('--world') + 1] == 'lot'
    assert run_all[run_all.index('--launch') + 1:] == ['cameras:=chase']
    assert '--world' not in by_key('run-all').command(RUN)


def test_a_tools_step_is_a_caption():
    assert sc.step('lab_sim (18:29:08): 8: STEERING STEPS, run 2 of 3 (held 21 s)\n') == \
        '8: STEERING STEPS, run 2 of 3 (held 21 s)'
    assert sc.step('lab_sim (18:30:00): 9: IMU STANDING STILL, 3:20 left') == \
        '9: IMU STANDING STILL, 3:20 left'
    assert sc.step('PASS  pass or wait: box: reached') is None


def test_the_showcases_page(tmp_path):
    cmd = sc.web_command(tmp_path)
    assert cmd[:4] == ['ros2', 'launch', 'aav_hud', 'web.launch.py']
    assert f'port:={sc.SHOW_PORT}' in cmd and sc.SHOW_PORT != sc.LAB_PORT
    assert not any(a.startswith('views:=') for a in cmd), 'not built: no views'
    dist = tmp_path / 'ros' / 'view' / 'aav_web_views' / 'dist'
    dist.mkdir(parents=True)
    (dist / 'manifest.json').write_text('{}')
    assert f'views:={dist}' in sc.web_command(tmp_path)
    # Read only but for the page's own Places tools: never the Drive tab.
    assert not any(a.startswith('drive:=') for a in cmd)


def test_movers_case_names_exist():
    text = (Path(__file__).resolve().parents[1] / 'sim_check.py').read_text()
    assert "('cross traffic', OBSTACLE" in text


def test_results_lines():
    text = ('Starting...\nPASS  start-up (x): fine\nFAIL  contract (x): a topic: missing\n'
            'INFO  note: words\nnoise')
    assert sc.results(text) == [('start-up (x)', True, 'fine'),
                                ('contract (x)', False, 'a topic: missing'),
                                ('note', None, 'words')]


def judge(key, line, code=0):
    return by_key(key).judge(RUN, f'PASS  start-up: ok\n{line}\n', code)


def test_box_caption():
    o = judge('box', 'PASS  pass or wait: box: reached the goal; 1.62 m out beside it; '
                     'never waited; states DRIVE')
    assert o.ok and o.words == 'went round the box 1.6 m out, never waiting; reached its goal'


def test_traffic_caption():
    o = judge('traffic', 'PASS  pass or wait: traffic: reached the goal after it drove off; '
                         'stood 38 s behind it; while it stood: 0.02 m out at most, 3.10 m '
                         'behind it, standing at the end; waited as traffic; states X')
    assert o.ok
    assert o.words.startswith('waited 38 s behind the stopped car (3.1 m back, as traffic)')


def test_a_touch_fails_the_scene():
    line = ('PASS  pass or wait: traffic: reached the goal after it drove off; stood 38 s '
            'behind it; while it stood: 0.02 m out at most, 3.10 m behind it, standing at '
            'the end; waited as traffic; states X\n')
    clean = 'PASS  nothing touched (pass or wait: traffic, run 1): nothing touched\n'
    hit = ('FAIL  nothing touched (pass or wait: traffic, run 1): touched lead (a wall) '
           'at 0.30 m/s\n')
    assert judge('traffic', line + clean).ok
    o = judge('traffic', line + hit)
    assert not o.ok and o.words.startswith('touched lead (a wall) at 0.30 m/s; waited 38 s')


def test_cross_caption_fail_kept():
    o = judge('cross-traffic', 'FAIL  mover: cross traffic: did not reach the goal; held for '
                               'it, stood 12 s while it came; 1.20 m clear ahead of the '
                               'moving car; states X')
    assert not o.ok
    assert 'the crossing car (12 s standing while it crossed, 1.2 m clear)' in o.words
    assert o.words.endswith('did not reach its goal')


def test_person_caption():
    o = judge('person', 'PASS  pass or wait: person: reached the goal; waited (standing), '
                        'first out 31 s after the goal; 0.95 m clear, at most 0.55 m/s beside '
                        'them (along 20.0 m); states X')
    assert o.words == ('waited 31 s for the person, then passed slowly (0.6 m/s) and wide '
                       '(0.95 m clear): reached its goal')


def test_blocked_caption():
    o = judge('parked-cars', 'PASS  pass or wait: long-blocked: reached the goal; stood 9 s; '
                             'at most 0.30 m out while it was ahead; no stop zone; waited for '
                             'the gap; states X')
    assert o.ok and o.words.startswith('waited 9 s for the gap (0.3 m out at most')
    o = judge('parked-cars', 'FAIL  pass or wait: long-blocked: reached the goal; stood 23 s; '
                             'at most 0.45 m out while it was ahead; the stop zone fired; '
                             'waited for the gap; states X')
    assert not o.ok and o.words.endswith('reached its goal; but the stop zone had to stop it')


def test_no_line_says_what_failed_first():
    o = by_key('box').judge(RUN, 'FAIL  start-up: nothing from: truth, in 120 s\n', 1)
    assert not o.ok and o.words.startswith('start-up failed: nothing from')


def test_hard_stop(tmp_path):
    run = sc.Run(173, tmp_path, tmp_path)
    scene = by_key('hard-stop')
    assert not scene.judge(run, '', 1).ok
    run.folder(scene).mkdir()
    (run.folder(scene) / 'summary.json').write_text(json.dumps({
        'verdict': 'good', 'fresh_noise_pct': {'mean_pct': 4.2}, 'live_pct': {'mean_pct': -12}}))
    o = scene.judge(run, '', 0)
    assert o.ok and '+4 % off the true sway' in o.words and 'this stop -12 %' in o.words


def test_run_all():
    text = ('run_all (14:00:00): the area 60 x 36 m, 1 m kept\n'
            'run_all (14:00:00):   steer run 1: start (8.3, 18.0) facing -15 deg\n'
            'run_all (14:00:00):   steer run 2: start (29.5, 23.2) facing -30 deg\n'
            'run_all (14:01:00): steer run 2: driven to its start (29.5, 23.2, -30)\n'
            'run_all (14:09:00): steer_lag: hidden 0.300, found 0.304 (+0.004, +1 %)\n'
            'run_all (14:09:00): steer_dead_time: hidden 0.060, found 0.070 (+0.010)\n')
    o = by_key('run-all').judge(RUN, text, 0)
    assert o.ok
    assert o.words == ('2 steering runs planned into a 60 x 36 m lot, the car drove itself to '
                       '1 starts; found lag 0.304 s (hidden 0.300), dead_time 0.070 s '
                       '(hidden 0.060)')
    ended = by_key('run-all').judge(
        RUN, 'run_all (1): RUN ALL ENDED: the watchdog: STUCK. Nothing taken; x', 1)
    assert not ended.ok and 'STUCK' in ended.words


def test_lab():
    text = (' 11 ☐ walkers: -, \n 10 of 11 done; saved in x\n\n'
            "== The IMU standing still, against Betsi's ==\ngyro_white: 6.86e-5\n"
            "# verdict: same: the same as Betsi's: the simulator's measured noise stands\n\n"
            ' a: lag 0.25 s (hidden 0.25), dead time 0.04 s (hidden 0.04)\n')
    o = by_key('lab').judge(RUN, text, 0)
    assert o.ok
    assert o.words == ('10 of 11 checklist steps done; steering lag found 0.25 s (hidden '
                       "0.25); the IMU's noise: same against Betsi's")
    assert not by_key('lab').judge(RUN, '', 1).ok


def test_lane_judge(tmp_path, monkeypatch):
    import lane_score
    run = sc.Run(173, tmp_path, tmp_path)
    scene = by_key('lane')
    assert not scene.judge(run, '', 1).ok
    run.folder(scene).mkdir()
    rows = [{'row': {'reached': True, 'driven_m': 80.0}, 'track': [[0, 0, 0, 0]]},
            {'row': {'reached': True, 'driven_m': 120.0}, 'track': [[0, 0, 0, 0]]}]
    (run.folder(scene) / 'results.json').write_text(json.dumps(rows))
    keep = lane_score.KeepRight.__new__(lane_score.KeepRight)
    for k, v in {'road_s': 50.0, 'in_lane': 0.96, 'two_way_s': 50.0, 'over_centre': 0.02}.items():
        object.__setattr__(keep, k, v)
    monkeypatch.setattr(lane_score, 'keep_right', lambda lanes, track: keep)
    from aav_description import lane_map
    monkeypatch.setattr(lane_map, 'load', lambda path: None)
    o = scene.judge(run, '', 0)
    assert o.ok
    assert o.words == ('2 of 2 legs reached, 200 m from lot P4 down University Drive; in its '
                       'lane 96 % of 100 s on the road')


def test_groups_under():
    table = """  1     0     1
  100   1   100
  200 100   200
  201 200   200
  300 201   300
  400   1   400
  bad line
"""
    assert sorted(sc.groups_under(table, 100, own_pgid=999)) == [100, 200, 300]
    # The showcase's own group is never stopped.
    assert sorted(sc.groups_under(table, 100, own_pgid=200)) == [100, 300]
    assert sc.groups_under(table, 12345, own_pgid=1) == []


def test_summary():
    rows = [(sc.SCENES[1], 'PASS', 120.0, 'went round'), (sc.SCENES[2], 'FAIL', 60.0, 'no')]
    text = sc.summary(rows)
    assert '| 2 | box | PASS | 2.0 min | went round |' in text
    assert text.endswith('Total 3.0 min; 1 of 2 passed.')
