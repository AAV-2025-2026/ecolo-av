"""
The views in a browser: two builds, one loader (docs/designs/2026-12-05_screens-in-the-browser.md).

`pixi run web-views` builds ros/hud/aav_web_views/dist/ (not in git): the loader
(index.html), manifest.json and a folder per build named by its hash, a .br and a .gz
beside every file, as aav_web --views sends them. With no dist/ here (CI's main job, a
fresh clone) the build's checks are skipped; the page and the scripts are checked always.

The size only warns (DQ2: no hard limit, the first load is cached): above 15 MB brotli a
build, a warning in the test log, never a failure.
"""

import json
from pathlib import Path
import re
import sys
import warnings

import pytest

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / 'ros' / 'hud' / 'aav_web_views'
DIST = APP / 'dist'
WARN_BYTES = 15 * 1000 * 1000

sys.path.insert(0, str(ROOT / 'tools'))
import web_views_check  # noqa: E402


def built():
    if not (DIST / 'manifest.json').is_file():
        pytest.skip('no dist/: pixi run web-views builds it')
    return json.loads((DIST / 'manifest.json').read_text())


def test_the_manifest_names_each_builds_files_in_a_hashed_folder():
    manifest = built()
    assert manifest['version'] == 1
    assert 'webgl2' in manifest['builds'], 'the fallback is always built'
    for gl, build in manifest['builds'].items():
        assert gl in ('webgpu', 'webgl2')
        for kind in ('js', 'wasm'):
            folder, name = build[kind].split('/')
            assert re.fullmatch(gl + r'-[0-9a-f]{12}', folder), folder
            assert (DIST / folder / name).is_file(), build[kind]
        assert build['wasm_bytes'] == (DIST / build['wasm']).stat().st_size


def test_every_file_has_its_brotli_and_gzip_beside_it():
    built()
    files = [f for f in DIST.rglob('*') if f.is_file() and f.suffix not in ('.br', '.gz')]
    for kind in ('.br', '.gz'):
        missing = [str(f.relative_to(DIST)) for f in files
                   if not f.with_name(f.name + kind).is_file()]
        assert not missing, f'no {kind} beside: {missing} (tools/web_views.sh makes them)'


def test_a_build_over_15_mb_brotli_only_warns():
    manifest = built()
    for gl, build in manifest['builds'].items():
        size = sum((DIST / (build[k] + '.br')).stat().st_size for k in ('js', 'wasm'))
        if size > WARN_BYTES:
            warnings.warn(f'{gl}: {size / 1e6:.1f} MB brotli, over 15 MB (DQ2: a warning)')


def test_the_loader_reads_the_manifest_and_falls_back():
    page = (APP / 'index.html').read_text()
    assert page.count('<canvas') == 1 and 'id="views"' in page
    assert 'http://' not in page and 'https://' not in page, 'nothing from the internet'
    # No build's file name is fixed: the manifest names them.
    assert 'manifest.json' in page and 'aav_web_views.js' not in page
    assert 'navigator.gpu' in page and 'requestAdapter' in page
    for name in ('window.aavStarted', 'window.aavFailed', 'sessionStorage', 'START_LIMIT_S',
                 'module_or_path', 'Using exceptions for control flow'):
        assert name in page, name


def test_the_loading_screen_says_what_happens():
    page = (APP / 'index.html').read_text()
    # From the first byte, before the app: the card, its three steps and a bar.
    for part in ('id="loading"', 'id="s-app"', 'id="s-start"', 'id="s-campus"',
                 'id="loading-step"', 'id="bar"', 'id="loading-next"', 'id="loading-error"'):
        assert part in page, part
    # The app's progress, the first frame's watch only while the tab is seen, Safari's
    # WebGPU checked before it is picked, and plain words when the page isn't answering.
    for part in ('window.aavProgress', 'visibilityState', 'getCompilationInfo',
                 "The car's page isn't answering", 'content-length'):
        assert part in page, part


def test_the_app_calls_the_loader():
    overlay = (APP / 'src' / 'overlay.rs').read_text()
    assert '"aavStarted"' in overlay and '"aavFailed"' in overlay
    assert 'set_hook' in overlay, 'a panic hands the loader aavFailed'
    assert 'RenderErrorHandler' in overlay, 'a GPU error hands the loader aavFailed'
    scene = (APP / 'src' / 'scene.rs').read_text()
    assert '"aavProgress"' in scene, 'the campus load goes to the loading screen'


def test_the_build_never_runs_on_the_car():
    script = (ROOT / 'tools' / 'web_views.sh').read_text()
    assert 'wasm32-unknown-unknown' in script and '--locked' in script
    assert 'webgl2' in script and 'webgpu' in script and 'manifest.json' in script
    assert 'brotli -q 11' in script and 'gzip -9' in script
    assert '--to-orin' in script and 'scp' in script
    # The colcon build never sees it: no package.xml, so the car never compiles Bevy.
    assert not (APP / 'package.xml').exists()


def test_the_tls_files_stay_out_of_git():
    script = (ROOT / 'tools' / 'tls.sh').read_text()
    assert '.config/aav/tls' in script and 'mkcert' in script
    ignored = (ROOT / '.gitignore').read_text()
    assert '*.pem' in ignored


def test_the_browser_checks_verdict():
    ok = {'started': True, 'gl': 'webgpu', 'unexpected': [], 'fps': 60.0}
    assert web_views_check.verdict(ok, 'webgpu', 30) == []
    assert web_views_check.verdict(ok, 'webgl2', 0) == ['the loader picked webgpu, not webgl2']
    assert web_views_check.verdict({**ok, 'fps': 12.0}, None, 30)
    assert web_views_check.verdict({**ok, 'unexpected': ['boom']}, None, 0)
    assert 'never started' in web_views_check.verdict({'status': 'x'}, None, 0)[0]
    # A page with no car feed says so in its console: expected, not a fault.
    assert web_views_check.EXPECTED.search('ewebsock: WebSocket connection to ws://x failed')
    assert not web_views_check.EXPECTED.search('panicked at src/main.rs')
    assert '--enable-unsafe-webgpu' not in web_views_check.chrome_args('default', False)
    assert 'gpu' in web_views_check.NO_WEBGPU
    assert '--enable-unsafe-webgpu' in web_views_check.chrome_args('metal', True)
