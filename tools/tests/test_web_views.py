"""
The views in a browser (the digital twin, step 8): the built bundle stays small.

`pixi run web-views` builds ros/hud/aav_web_views/dist/ (not in git), gzipped beside each
file, as aav_web --views sends it. The car's WiFi carries it once: the design's budget is
10 MB gzipped. With no dist/ here (CI, a fresh clone), the size test is skipped; the
page and the script are checked always.
"""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / 'ros' / 'hud' / 'aav_web_views'
DIST = APP / 'dist'
BUDGET = 10 * 1000 * 1000


def test_the_built_views_are_under_10_mb_gzipped():
    if not (DIST / 'index.html').is_file():
        pytest.skip('no dist/: pixi run web-views builds it')
    files = [f for f in DIST.iterdir() if f.suffix != '.gz']
    missing = [f.name for f in files if not f.with_name(f.name + '.gz').is_file()]
    assert not missing, f'not gzipped beside: {missing} (tools/web_views.sh does it)'
    total = sum(f.with_name(f.name + '.gz').stat().st_size for f in files)
    assert total < BUDGET, f'{total / 1e6:.1f} MB gzipped: over the 10 MB budget'
    assert any(f.suffix == '.wasm' for f in files)


def test_the_page_has_one_canvas_and_nothing_from_the_internet():
    page = (APP / 'index.html').read_text()
    assert page.count('<canvas') == 1 and 'id="views"' in page
    assert 'http://' not in page and 'https://' not in page
    assert './aav_web_views.js' in page


def test_the_build_never_runs_on_the_car():
    script = (ROOT / 'tools' / 'web_views.sh').read_text()
    assert 'wasm32-unknown-unknown' in script and '--locked' in script
    assert '--to-orin' in script and 'scp' in script
    # The colcon build never sees it: no package.xml, so the car never compiles Bevy.
    assert not (APP / 'package.xml').exists()
