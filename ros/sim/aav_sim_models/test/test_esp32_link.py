"""The stand-in ESP32's TCP line (esp32_link): the newest connection wins."""

import socket
import time

from aav_sim_models.esp32_link import BridgeLink
import pytest


@pytest.fixture
def link():
    said = []
    lk = BridgeLink(0, say=said.append, warn=said.append)
    lk.said = said
    yield lk
    lk.close()


def connect(lk):
    return socket.create_connection(('127.0.0.1', lk.port), timeout=1.0)


def poll_until(lk, want, seconds=2.0):
    got = b''
    end = time.monotonic() + seconds
    while time.monotonic() < end and len(got) < len(want):
        got += lk.poll()
        time.sleep(0.005)
    return got


def test_reads_the_bridges_bytes(link):
    c = connect(link)
    c.sendall(b'frame-1')
    assert poll_until(link, b'frame-1') == b'frame-1'
    assert link.said[0] == 'legacy_uart_bridge connected'
    c.close()


def test_a_newer_connection_wins_over_a_silent_old_one(link):
    # 6 Dec: the bridge reopened while the stand-in still held an old connection that never
    # said it closed; the new one waited in the backlog and the car never moved.
    old = connect(link)
    assert poll_until(link, b'', 0.1) == b''
    new = connect(link)
    new.sendall(b'frame-2')
    assert poll_until(link, b'frame-2') == b'frame-2'
    assert link.connections == 2
    assert any('newer connection wins' in s for s in link.said)
    old.close()
    new.close()


def test_a_burst_of_reconnects_keeps_the_last(link):
    # Three opens before the stand-in looks, as the bridge did at start-up (open, fail,
    # open, fail, open): the kernel holds all three, the last one is heard.
    first, second, last = connect(link), connect(link), connect(link)
    last.sendall(b'frame-3')
    assert poll_until(link, b'frame-3') == b'frame-3'
    for c in (first, second, last):
        c.close()


def test_a_closed_bridge_is_let_go_and_the_next_taken(link):
    c = connect(link)
    c.sendall(b'a')
    assert poll_until(link, b'a') == b'a'
    c.close()
    end = time.monotonic() + 2.0
    while link.client is not None and time.monotonic() < end:
        link.poll()
        time.sleep(0.005)
    assert link.client is None
    again = connect(link)
    again.sendall(b'b')
    assert poll_until(link, b'b') == b'b'
    again.close()
