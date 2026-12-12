"""
The stand-in ESP32's end of legacy_uart_bridge's TCP line (sim_esp32): no ROS here.

A serial line has one writer, and the board hears whoever writes now. Over TCP the bridge
can drop a connection and open another (a write failed: it reopens), and the stand-in may
still hold the old one with no word that it closed (half-open; seen on macOS, 6 Dec: the
car never moved, its new connection left waiting in the backlog). So the newest
connection wins: each poll takes any waiting connection first and drops the one before.
"""

import socket
from typing import Callable, Optional

# Connections the kernel may hold for us before we take them; a few, so a reconnect in a
# burst is never refused.
BACKLOG = 4


class BridgeLink:
    """A listening TCP socket that reads the newest connection's bytes, without waiting."""

    def __init__(self, port: int, host: str = '127.0.0.1',
                 say: Callable[[str], None] = lambda _: None,
                 warn: Callable[[str], None] = lambda _: None):
        self.say = say
        self.warn = warn
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind((host, port))
        self.server.listen(BACKLOG)
        self.server.setblocking(False)
        self.port = self.server.getsockname()[1]
        self.client: Optional[socket.socket] = None
        self.connections = 0

    def _take_newest(self):
        """Take every waiting connection; the last one taken is kept."""
        while True:
            try:
                newer, _ = self.server.accept()
            except (BlockingIOError, InterruptedError):
                return
            newer.setblocking(False)
            self.connections += 1
            if self.client is not None:
                self.client.close()
                self.warn('legacy_uart_bridge connected again: the newer connection wins, '
                          'the old one dropped')
            else:
                self.say('legacy_uart_bridge connected')
            self.client = newer

    def poll(self) -> bytes:
        """Return the bytes waiting from the newest connection (b'' if none)."""
        self._take_newest()
        if self.client is None:
            return b''
        try:
            data = self.client.recv(4096)
        except (BlockingIOError, InterruptedError):
            return b''
        except OSError:
            data = b''
        if not data:
            self.warn('legacy_uart_bridge disconnected; the outputs stay as they were '
                      '(the C++ has no command timeout)')
            self.client.close()
            self.client = None
        return data

    def close(self):
        for s in (self.client, self.server):
            if s is not None:
                s.close()
        self.client = None
