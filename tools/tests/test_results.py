"""The one store of results: the record, adding without doubles, reading every computer's."""

import datetime
import json

import pytest
import results

WHEN = datetime.datetime(2026, 12, 21, 17, 18, 11,
                         tzinfo=datetime.timezone(datetime.timedelta(hours=-5)))


@pytest.fixture(autouse=True)
def store(tmp_path, monkeypatch):
    monkeypatch.setenv('AAV_RESULTS_DIR', str(tmp_path / 'results'))
    monkeypatch.setenv('AAV_MACHINE', 'Bens-MBP.local')
    return tmp_path / 'results'


def one(**kw):
    args = {'numbers': [results.Number('person/named', 0.93, 'share', 'higher')],
            'passed': True, 'when': WHEN, 'at': ('117eb7255', False), 'busy': 1.4}
    args.update(kw)
    return results.record('perception', 'perception', **args)


def test_the_machine_is_the_host_name_up_to_the_dot_in_plain_letters():
    assert results.machine() == 'bens-mbp-local'


def test_a_record_has_its_id_time_commit_and_numbers():
    r = one().as_dict()
    assert r['id'] == '20261221T171811-perception-perception-bens-mbp-local'
    assert r['time'] == '2026-12-21T17:18:11-05:00'
    assert (r['commit'], r['dirty'], r['load'], r['v']) == ('117eb7255', False, 1.4, 1)
    assert r['numbers'] == [{'name': 'person/named', 'value': 0.93, 'unit': 'share',
                             'better': 'higher'}]


def test_a_number_not_finite_is_left_out():
    r = one(numbers=[results.Number('a', float('nan')), results.Number('b', 1)])
    assert [n['name'] for n in r.as_dict()['numbers']] == ['b']


def test_a_number_needs_a_known_better_and_a_name():
    with pytest.raises(ValueError):
        results.Number('a', 1, better='up')
    with pytest.raises(ValueError):
        results.Number('/a', 1)


def test_write_adds_once_and_read_gives_it_back(store):
    assert results.write([one(), one()]) == 1
    assert results.write([one()]) == 0
    assert (store / 'bens-mbp-local.jsonl').exists()
    got = results.read()
    assert len(got) == 1 and got[0]['passed'] is True


def test_read_takes_every_computer_oldest_first_and_skips_bad_lines(store):
    results.write([one()])
    other = one(when=WHEN - datetime.timedelta(days=1)).as_dict()
    other['machine'], other['id'] = 'aav-orin', 'x'
    (store / 'aav-orin.jsonl').write_text(json.dumps(other) + '\nnot json\n{"v": 99}\n')
    assert [r['machine'] for r in results.read()] == ['aav-orin', 'bens-mbp-local']


def test_add_never_raises(monkeypatch, capsys, tmp_path):
    blocker = tmp_path / 'file'
    blocker.write_text('')
    monkeypatch.setenv('AAV_RESULTS_DIR', str(blocker / 'below'))
    assert results.add('nightly', 's-course', at=('abc', False)) is None
    assert 'not stored' in capsys.readouterr().err


def test_commit_reads_this_checkout():
    head, dirty = results.commit()
    assert len(head) >= 7 and isinstance(dirty, bool)


def test_keep_makes_the_record_itself_so_a_bad_file_never_stops_a_run(capsys):
    def broken():
        raise KeyError('rung')
    assert results.keep(broken) is None
    assert 'not stored' in capsys.readouterr().err
    assert results.keep(lambda: None) is None
    assert results.keep(one).test == 'perception'
    assert len(results.read()) == 1
