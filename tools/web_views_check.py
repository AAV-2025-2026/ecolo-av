"""
The views in a browser, checked in headless Chromium (Playwright).

Opens /views/ as a person would: the loader picks a build (WebGPU when the browser offers
an adapter, else WebGL2), the app calls aavStarted, then the check reads which build runs,
its sky and its frame rate from the page, and every console error. PASS or FAIL; the exit
code is 1 on a FAIL (docs/designs/2026-12-05_screens-in-the-browser.md, step 1).

  pixi run web-views-check --serve                       dist/ on localhost (a secure page)
  pixi run web-views-check --url http://127.0.0.1:8780/views/
  pixi run web-views-check --url https://localhost:8781/views/ --insecure   (a test certificate)
  pixi run web-views-check --serve --no-webgpu --expect webgl2   a browser without WebGPU
  pixi run web-views-check --serve --broken-webgpu --expect webgl2   the loader's fallback
  pixi run web-views-check --serve --gl webgl2 --angle swiftshader   CI: no GPU
  pixi run web-views-check --serve --assets maps/campus --hash 'orbit=30' --screenshot a.png
  pixi run web-views-check --serve --assets maps/campus --only-serve --port 8790   for Safari
  pixi run web-views-check --url http://127.0.0.1:8790/views/ --switch-car   (twin-demo running)
  pixi run web-views-check --serve --assets maps/campus --panel debug   (one window)
  pixi run web-views-check --serve --assets maps/campus --browser webkit --click-attach

--expect webgpu|webgl2: FAIL unless the loader picked that one. --gl forces a build
(?gl=). --seconds N: how long to watch after it starts (default 15; 40 for the app's own
30 s mean). --min-fps N: FAIL below it (default 0: only reported). --screenshot FILE: the
page, never the desktop. --angle metal (a Mac, the default there) or swiftshader (no GPU).
--panel world|debug|map|all: one window (the screens in the browser, step 5: ?panel=); FAIL
unless the app draws that one. --switch-car (a page with two cars or more, `twin-demo`): the
views opened alone pick another car themselves (the view panel's Ride with, by its
message); FAIL unless they then follow it (Ben, 5 Dec: "We lost the ability to actually
switch cars"). --browser chromium|webkit: Chromium (the default) or WebKit, Safari's
engine. --click-attach: once the loading has gone, nothing on the page covers the ATTACH
panel and a click on its SHOW VOXEL MAP box turns it on (window.aavAttachPanel); FAIL
unless it does (17 Dec: the loading card, gone but not hidden, took Safari's clicks).

Console errors are FAILs, except the ones a page with no car feed gives (the WebSocket,
the campus model's files): listed as expected. Warnings are counted, not failed.

Playwright comes from pixi's webviews environment; its Chromium, once per computer:
pixi run -e webviews playwright install chromium (on CI with --with-deps); WebKit's,
pixi run -e webviews playwright install webkit.
"""

import argparse
import functools
import http.server
import json
from pathlib import Path
import platform
import re
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
DIST = ROOT / 'ros' / 'view' / 'aav_web_views' / 'dist'

# What a page with no car and no campus model says: not a fault of the views.
EXPECTED = re.compile(
    r'WebSocket|ewebsock|/ws/car|/api/cars|ERR_CONNECTION_REFUSED|Failed to load resource|'
    r'file\(s\) not read|assets/|Failed to fetch', re.IGNORECASE)


def chrome_args(angle, webgpu):
    """Chromium's switches for this computer's GPU, or none."""
    args = []
    if angle == 'metal':
        args += ['--use-angle=metal']
    elif angle == 'swiftshader':
        args += ['--use-angle=swiftshader', '--enable-unsafe-swiftshader']
    if webgpu:
        args += ['--enable-unsafe-webgpu']
    return args


# A browser without WebGPU, as the page sees it: no navigator.gpu. (Chromium's switches
# don't take it away from the headless shell: tried 5 Dec.)
NO_WEBGPU = "Object.defineProperty(Navigator.prototype, 'gpu', {get: () => undefined});"
# A browser whose WebGPU offers an adapter that then fails: the loader must fall back.
BROKEN_WEBGPU = ('if (navigator.gpu) navigator.gpu.requestAdapter = async () => '
                 "({requestDevice: async () => { throw new Error('broken on purpose'); }, "
                 'features: new Set(), limits: {}, info: {}});')


def verdict(result, expect, min_fps, panel=None):
    """Return the fails in one run's result, in plain words (no browser: tested)."""
    fails = []
    if not result.get('started'):
        fails.append(f'never started: {result.get("status", "")}')
        return fails
    if panel and result.get('panel') != panel:
        fails.append(f'the app draws panel {result.get("panel")}, not {panel}')
    if expect and result.get('gl') != expect:
        fails.append(f'the loader picked {result.get("gl")}, not {expect}')
    if result.get('unexpected'):
        fails.append(f'{len(result["unexpected"])} console error(s)')
    if min_fps and result.get('fps', 0.0) < min_fps:
        fails.append(f'{result.get("fps", 0.0):.1f} fps, under {min_fps}')
    click = result.get('click')
    if click is not None:
        if click.get('covered'):
            fails.append(f'the ATTACH panel is under {click["covered"]}: clicks never reach it')
        elif not click.get('toggled'):
            fails.append('a click on the ATTACH panel did nothing')
    switch = result.get('switch')
    if switch is not None:
        if len(switch.get('cars') or []) < 2:
            fails.append(f'the views list {len(switch.get("cars") or [])} car(s), not two or more')
        elif not switch.get('followed'):
            fails.append(f'picked car {switch.get("to")}: the views never followed it')
    return fails


def other_car(cars, now):
    """Return the first listed car (`/api/cars`) that isn't the one followed now, or None."""
    return next((c for c in cars if str(c.get('id')) != str(now)), None)


def switch_car(page, seconds=30.0):
    """Pick another car from inside the views, as the view panel does: was it followed."""
    out = {'cars': [], 'to': None, 'followed': False}
    end = time.monotonic() + seconds
    while time.monotonic() < end and len(out['cars']) < 2:
        listed = read_page(page, 'window.aavCars || null')
        out['cars'] = json.loads(listed) if isinstance(listed, str) else (listed or [])
        time.sleep(0.5)
    if len(out['cars']) < 2:
        return out
    cars = read_page(page, "fetch('/api/cars').then(r => r.json())") or []
    now = read_page(page, "new URLSearchParams(location.search).get('car')")
    car = other_car(cars, now)
    if car is None:
        return out
    out['to'] = car['id']
    page.evaluate('id => window.postMessage({ride: id}, location.origin)', str(car['id']))
    want = f"{car.get('name')} ({car.get('domain')})"
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if want in (read_page(page, 'document.getElementById("status").textContent') or ''):
            out['followed'] = True
            break
        time.sleep(0.5)
    return out


def serve(directory, assets=None, port=0):
    """dist/ on 127.0.0.1, a free port, until the program ends: (server, its address)."""
    # With `assets` (maps/campus): its files under /assets/, as aav_web's /views/assets/.
    class Handler(http.server.SimpleHTTPRequestHandler):
        extensions_map = {
            **http.server.SimpleHTTPRequestHandler.extensions_map,
            '.wasm': 'application/wasm', '.js': 'text/javascript',
        }

        def translate_path(self, path):
            """/assets/... from `assets`; the rest from dist/."""
            if assets and path.startswith('/assets/'):
                inside = path[len('/assets/'):].split('?')[0].split('#')[0]
                parts = [p for p in inside.split('/') if p not in ('', '.', '..')]
                return str(Path(assets).joinpath(*parts))
            return super().translate_path(path)

        def log_message(self, *args):
            """Quiet."""

    server = http.server.ThreadingHTTPServer(
        ('127.0.0.1', port), functools.partial(Handler, directory=str(directory)))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f'http://localhost:{server.server_address[1]}/'


# Where the ATTACH panel sits: its last row (SHOW VOXEL MAP, before attaching) this many
# CSS pixels above the canvas's bottom (main.rs attach_panel: anchored 104 px up with every
# window, 32 px alone), and a row's half height.
ATTACH_UP = {'all': 104, None: 104}
ATTACH_UP_ALONE = 32
ROW = 10


def click_attach(page, panel):
    """Click the ATTACH panel's SHOW VOXEL MAP box; return what was on top and what changed."""
    box = page.evaluate('(() => { const r = document.getElementById("views")'
                        '.getBoundingClientRect(); return [r.x, r.y, r.width, r.height]; })()')
    up = ATTACH_UP.get(panel, ATTACH_UP_ALONE)
    x, y = box[0] + 40, box[1] + box[3] - up - ROW
    top = page.evaluate(f'(() => {{ const e = document.elementFromPoint({x}, {y}); '
                        'return e ? (e.id || e.className || e.tagName) : null; })()')
    before = json.loads(read_page(page, 'window.aavAttachPanel || "{}"') or '{}')
    page.mouse.click(x, y)
    time.sleep(1.0)
    after = json.loads(read_page(page, 'window.aavAttachPanel || "{}"') or '{}')
    return {'at': [x, y], 'covered': None if top == 'views' else top,
            'before': before, 'after': after,
            'toggled': before.get('voxel_map') is not None
            and before.get('voxel_map') != after.get('voxel_map')}


def read_page(page, key):
    """One value from the page, or None while it reloads."""
    try:
        return page.evaluate(key)
    except Exception:  # a page in the middle of its fallback reload
        return None


def run(args):
    """Open the page, watch it, return what was seen."""
    from playwright.sync_api import sync_playwright

    url = args.url
    if args.panel:
        url += ('&' if '?' in url else '?') + 'panel=' + args.panel
    if args.gl:
        url += ('&' if '?' in url else '?') + 'gl=' + args.gl
    if args.hash:
        url += '#' + args.hash.lstrip('#')
    errors, warnings = [], []
    result = {'url': url, 'started': False}
    with sync_playwright() as p:
        if args.browser == 'webkit':
            browser = p.webkit.launch(headless=True)
        else:
            browser = p.chromium.launch(headless=True,
                                        args=chrome_args(args.angle, not args.no_webgpu))
        context = browser.new_context(viewport={'width': 1440, 'height': 900},
                                      ignore_https_errors=args.insecure)
        if args.no_webgpu:
            context.add_init_script(NO_WEBGPU)
        elif args.broken_webgpu:
            context.add_init_script(BROKEN_WEBGPU)
        page = context.new_page()

        def on_console(message):
            if message.type == 'error':
                errors.append(message.text)
            elif message.type == 'warning':
                warnings.append(message.text)

        # With --broken-webgpu the first page's errors are the break itself: only those
        # after the fallback's reload count.
        loads = []
        page.on('load', lambda _page: loads.append(len(errors)))
        page.on('console', on_console)
        page.on('pageerror', lambda e: errors.append(f'page error: {e}'))
        page.goto(url)
        result['secure'] = read_page(page, 'window.isSecureContext')
        result['navigator_gpu'] = read_page(page, '!!navigator.gpu')
        deadline = time.monotonic() + args.start_timeout
        while time.monotonic() < deadline:
            gl = read_page(page, 'window.aavRunning || null')
            if gl:
                result.update(started=True, gl=gl)
                break
            status = read_page(page, 'document.getElementById("status").textContent') or ''
            if status.startswith('THE VIEWS STOPPED'):
                break
            time.sleep(0.25)
        result['status'] = read_page(page, 'document.getElementById("status").textContent')
        result['why'] = read_page(page, 'window.aavWhy || ""')
        result['panel'] = read_page(page, 'window.aavPanel || null')
        samples = []
        if result['started']:
            end = time.monotonic() + args.seconds
            while time.monotonic() < end:
                time.sleep(0.5)
                text = read_page(page, 'document.getElementById("measure").textContent')
                try:
                    samples.append(json.loads(text))
                except (TypeError, ValueError):
                    pass
            result['status'] = read_page(page, 'document.getElementById("status").textContent')
            if args.click_attach:
                # After the loading screen has gone (its card held the clicks before).
                deadline = time.monotonic() + 60
                while time.monotonic() < deadline and 'gone' not in (read_page(
                        page, 'document.getElementById("loading").className') or ''):
                    time.sleep(0.5)
                time.sleep(1.0)
                result['click'] = click_attach(page, args.panel)
            if args.switch_car:
                result['switch'] = switch_car(page)
                result['status'] = read_page(
                    page, 'document.getElementById("status").textContent')
        if args.screenshot and args.shots > 1:
            # A series, for frame diffs (a flicker shows with the camera still: orbit=).
            stem = Path(args.screenshot)
            for k in range(args.shots):
                page.screenshot(path=str(stem.with_name(f'{stem.stem}-{k:02d}{stem.suffix}')))
                time.sleep(args.shot_gap)
        elif args.screenshot:
            page.screenshot(path=args.screenshot)
        browser.close()
    # The frame rate: the app's own 30 s mean when it has one, else the mean of the
    # half-second rates after the first 3 s.
    last = samples[-1] if samples else {}
    result['sky'] = last.get('sky')
    if last.get('done'):
        result['fps'] = last.get('mean_fps', 0.0)
        result['p95_ms'] = last.get('p95_ms')
    else:
        rates = [s['fps_now'] for s in samples if s.get('t', 0) >= 3 and 'fps_now' in s]
        result['fps'] = sum(rates) / len(rates) if rates else 0.0
    if args.broken_webgpu and len(loads) > 1:
        result['broken_on_purpose'] = errors[:loads[-1]]
        errors = errors[loads[-1]:]
    result['expected_errors'] = [e for e in errors if EXPECTED.search(e)]
    result['unexpected'] = [e for e in errors if not EXPECTED.search(e)]
    result['warnings'] = len(warnings)
    return result


def main():
    """Parse, run, print, exit 0 on PASS."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    where = parser.add_mutually_exclusive_group(required=True)
    where.add_argument('--url', help='a running aav_web: http(s)://HOST:PORT/views/')
    where.add_argument('--serve', nargs='?', const=str(DIST), metavar='DIR',
                       help='serve DIR (dist/) on localhost for the check')
    parser.add_argument('--assets', metavar='DIR',
                        help='with --serve: the campus model (maps/campus) under assets/')
    parser.add_argument('--hash', default='',
                        help='after the address: #sun=2026-06-21T12:00&orbit=30&season=none')
    parser.add_argument('--gl', choices=('webgpu', 'webgl2'), help='force a build (?gl=)')
    parser.add_argument('--panel', choices=('world', 'debug', 'map', 'all'),
                        help='one window (?panel=); FAIL unless the app draws it')
    parser.add_argument('--expect', choices=('webgpu', 'webgl2'))
    parser.add_argument('--no-webgpu', action='store_true', help='a browser without WebGPU')
    parser.add_argument('--broken-webgpu', action='store_true',
                        help="WebGPU offered, then failing: the loader's fallback")
    parser.add_argument('--angle', choices=('metal', 'swiftshader', 'default'),
                        default='metal' if platform.system() == 'Darwin' else 'swiftshader')
    parser.add_argument('--insecure', action='store_true',
                        help="accept a test certificate the browser doesn't trust")
    parser.add_argument('--seconds', type=float, default=15.0)
    parser.add_argument('--start-timeout', type=float, default=90.0)
    parser.add_argument('--min-fps', type=float, default=0.0)
    parser.add_argument('--screenshot')
    parser.add_argument('--shots', type=int, default=1,
                        help='with --screenshot: this many, FILE-00.png on (frame diffs)')
    parser.add_argument('--shot-gap', type=float, default=0.05, help='seconds between shots')
    parser.add_argument('--switch-car', action='store_true',
                        help='pick another car from inside the views; FAIL unless followed')
    parser.add_argument('--browser', choices=('chromium', 'webkit'), default='chromium',
                        help="the engine: Chromium, or WebKit (Safari's)")
    parser.add_argument('--click-attach', action='store_true',
                        help='FAIL unless a click reaches the ATTACH panel')
    parser.add_argument('--json', action='store_true')
    parser.add_argument('--only-serve', action='store_true',
                        help='with --serve: no check, serve until Ctrl-C (open it in Safari)')
    parser.add_argument('--port', type=int, default=0, help='with --serve: this port')
    args = parser.parse_args()
    if args.serve:
        if not (Path(args.serve) / 'manifest.json').is_file():
            sys.exit(f'web-views-check: no {args.serve}/manifest.json: pixi run web-views')
        _server, args.url = serve(args.serve, args.assets, args.port)
        if args.only_serve:
            print(f'web-views-check: serving {args.serve} on {args.url} (Ctrl-C stops it)',
                  flush=True)
            try:
                while True:
                    time.sleep(1)
            except KeyboardInterrupt:
                return
    result = run(args)
    fails = verdict(result, args.expect, args.min_fps, args.panel)
    if args.json:
        print(json.dumps({**result, 'fails': fails}, indent=1))
    else:
        print(f'web-views-check: {result["url"]}')
        print(f'  secure page {result.get("secure")}, navigator.gpu {result.get("navigator_gpu")}')
        if args.panel:
            print(f'  panel {result.get("panel")}')
        print(f'  build {result.get("gl") or "-"}, sky {result.get("sky") or "-"}, '
              f'{result.get("fps", 0.0):.1f} fps'
              + (f', p95 {result["p95_ms"]:.1f} ms' if result.get('p95_ms') else ''))
        if result.get('why'):
            print(f'  why WebGL2: {result["why"]}')
        print(f'  status line: {result.get("status")}')
        if result.get('click') is not None:
            c = result['click']
            print(f'  ATTACH panel at {c["at"]}: on top {c["covered"] or "the canvas"}, '
                  f'SHOW VOXEL MAP {c["before"].get("voxel_map")} -> '
                  f'{c["after"].get("voxel_map")}')
        print(f'  console: {len(result["unexpected"])} error(s), '
              f'{len(result["expected_errors"])} expected (no car feed), '
              f'{result["warnings"]} warning(s)')
        for e in result['unexpected'][:10]:
            print(f'    ERROR {e[:300]}')
        print('PASS' if not fails else 'FAIL: ' + '; '.join(fails))
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
