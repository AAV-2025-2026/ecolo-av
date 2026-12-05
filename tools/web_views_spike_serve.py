"""
Serve step 0's spike (tools/web_views_spike.sh --serve): dist-spike/ on this computer only.

  /webgpu/, /webgl2/          the two builds (each its own page, spike.html)
  /<build>/assets/<path>      the campus model's files, from a map folder (maps/campus)
  POST /log                   the page's console and numbers (?log), one line each, to a file

localhost is a secure context, so a browser offers WebGPU here over plain HTTP. Binds
127.0.0.1 only: nothing leaves this computer.

usage: web_views_spike_serve.py DIST MAPDIR PORT LOGFILE
"""

import functools
import http.server
import os
import sys


class Handler(http.server.SimpleHTTPRequestHandler):
    """Static files, the map folder under assets/, and /log."""

    extensions_map = {
        **http.server.SimpleHTTPRequestHandler.extensions_map,
        '.wasm': 'application/wasm',
        '.js': 'text/javascript',
    }

    def translate_path(self, path):
        """Send <build>/assets/<path> to the map folder."""
        parts = path.split('?', 1)[0].split('#', 1)[0].lstrip('/').split('/', 2)
        if len(parts) == 3 and parts[1] == 'assets':
            inner = os.path.normpath(parts[2])
            if inner.startswith('..') or os.path.isabs(inner):
                return os.path.join(self.server.mapdir, '__refused__')
            return os.path.join(self.server.mapdir, inner)
        return super().translate_path(path)

    def end_headers(self):
        """No caching: each rebuild is seen."""
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def do_POST(self):
        """One line of the page's log."""
        if self.path != '/log':
            self.send_error(404)
            return
        n = int(self.headers.get('Content-Length', 0))
        body = self.rfile.read(min(n, 65536)).decode('utf-8', 'replace')
        agent = self.headers.get('User-Agent', '')
        browser = 'Chrome' if 'Chrome' in agent else 'WebKit'
        page = self.headers.get('Referer', '').split('/')[3:4]
        with open(self.server.logfile, 'a', encoding='utf-8') as f:
            f.write(f'{browser} {"/".join(page)} | {body}\n')
        self.send_response(204)
        self.end_headers()

    def log_message(self, *args):
        """Quiet."""


def main():
    """Serve until stopped."""
    dist, mapdir, port, logfile = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
    server = http.server.ThreadingHTTPServer(
        ('127.0.0.1', port), functools.partial(Handler, directory=dist))
    server.mapdir = os.path.abspath(mapdir)
    server.logfile = logfile
    print(f'step 0 spike: http://localhost:{port}/webgpu/ and /webgl2/ (Ctrl-C stops)', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
