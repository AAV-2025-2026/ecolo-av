"""The launch's one switch for watching ROS itself: watch:= and trace:= (aav_watch)."""

from aav_description import watching
import pytest


def test_watch_on_and_trace_off_by_default():
    assert watching.from_configurations({}) == ['watch']
    assert watching.from_configurations({'watch': 'false'}) == []


def test_each_switch_on_by_itself_and_both_in_order():
    assert watching.from_configurations({'watch': 'true'}) == ['watch']
    assert watching.from_configurations({'watch': 'false', 'trace': 'True'}) == ['trace']
    assert watching.from_configurations({'trace': 'true', 'watch': ' TRUE '}) == [
        'watch', 'trace']


@pytest.mark.parametrize('text', ['yes', '1', '', 'on'])
def test_anything_but_true_or_false_is_refused(text):
    with pytest.raises(ValueError, match='watch:='):
        watching.from_configurations({'watch': text})


def test_a_process_gets_the_switches_on_as_ros_args():
    assert watching.ros_args([]) == []
    assert watching.ros_args(['watch', 'trace']) == [
        '-p', 'watch:=true', '-p', 'trace:=true']


def test_a_parameters_file_gets_them_as_booleans():
    assert watching.node_parameters(['watch']) == {'watch': True}
    assert watching.node_parameters([]) == {}


def test_the_keeper_passes_them_to_every_part_it_holds():
    assert watching.keeper_entries(['gps', 'follower'], ['watch']) == [
        'gps watch:=true', 'gps trace:=false', 'follower watch:=true', 'follower trace:=false']
    # Off ones in words too: a part alone would take watch's default, on.
    assert watching.keeper_entries(['gps'], []) == ['gps watch:=false', 'gps trace:=false']
