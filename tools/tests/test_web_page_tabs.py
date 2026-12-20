"""
The Orin's web page (aav_web) in a real browser: every tab and sub-tab clicked.

Exactly one of each shows as picked, and it is the one open (Ben, 20 Dec: ROS lit Tests,
Hops lit Places, Drive and Car, and three sub-tabs were red at once).

Headless Chromium through Playwright (pixi's webviews environment):

    pixi run -e webviews python -m pytest tools/tests/test_web_page_tabs.py

Skipped where Playwright or its Chromium isn't installed. The page is served as aav_web
serves it (the shared look put in), with no aav_web behind it: every /api/ call fails, as
when aav_web is gone.
"""

import json
from pathlib import Path

import pytest

try:
    from playwright.sync_api import Error as BrowserError, sync_playwright
except ImportError:   # the default environment: no browser
    sync_playwright = None

ROOT = Path(__file__).resolve().parents[2]
WEB = ROOT / 'ros' / 'hud' / 'aav_hud' / 'crates' / 'web-app' / 'web' / 'index.html'
LOOK = ROOT / 'firmware' / 'spine' / 'boards' / 'esp32-umod' / 'web'
SYSTEM = ['nodes', 'ros', 'hops', 'parts', 'views']

pytestmark = pytest.mark.skipif(sync_playwright is None, reason='no Playwright here')


def page_html():
    """Return the page as aav_web's `page()` serves it."""
    return (WEB.read_text()
            .replace('/*AAV_CSS*/', (LOOK / 'aav.css').read_text(), 1)
            .replace('<!--AAV_RAVEN-->', (LOOK / 'raven.svg').read_text().rstrip(), 1)
            .replace('/*AAV_JS*/', (LOOK / 'aav.js').read_text(), 1))


@pytest.fixture(scope='module')
def browser():
    with sync_playwright() as p:
        try:
            b = p.chromium.launch()
        except BrowserError as e:   # no Chromium downloaded here
            pytest.skip(f'no headless Chromium: {e}')
        yield b
        b.close()


def open_page(browser, hash_='', about=None):
    """Open the page; `about`: what /api/about answers (else it fails, as every /api/)."""
    page = browser.new_page()
    errors = []
    page.on('pageerror', lambda e: errors.append(str(e)))
    html = page_html()

    def serve(route):
        url = route.request.url.split('#')[0]
        if url.rstrip('/') == 'http://aav.test':
            route.fulfill(status=200, content_type='text/html', body=html)
        elif url.endswith('/api/about') and about is not None:
            route.fulfill(status=200, content_type='application/json', body=json.dumps(about))
        else:
            route.fulfill(status=503, body='')
    page.route('**/*', serve)
    page.goto('http://aav.test/' + hash_)
    return page, errors


def picked(page):
    """Return what shows as picked: the side's top items, its sub-items, the System bar."""
    return page.evaluate("""() => {
      const on = sel => [...document.querySelectorAll(sel)]
        .filter(b => b.classList.contains("on") && b.offsetParent !== null)
        .map(b => b.dataset.top || b.dataset.tab || b.dataset.place || b.dataset.tgroup);
      return {top: on(".side > button"), sub: on(".side .sub button"),
              bar: on("#system-bar button"),
              open: [...document.querySelectorAll("section.on")].map(s => s.id)};
    }""")


def test_every_tab_and_sub_tab_picks_exactly_one(browser):
    page, errors = open_page(browser)
    assert picked(page) == {'top': ['places'], 'sub': ['lab'], 'bar': [], 'open': ['places']}
    # No headings left that look like buttons.
    assert page.locator('.side .grp').count() == 0
    assert page.locator('.side > button').all_inner_texts() == [
        'Places', 'Drive', 'Car', 'Tests', 'System']
    for top in ['drive', 'car', 'tests', 'system', 'places']:
        page.click(f'.side > button[data-top="{top}"]')
        p = picked(page)
        assert p['top'] == [top], p
        if top == 'system':
            assert p['sub'] == p['bar'] and len(p['bar']) == 1, p
        elif top in ('places', 'tests'):
            assert len(p['sub']) == 1 and p['bar'] == [], p
        else:
            assert p['sub'] == [] and p['bar'] == [], p
    # Each System tab from the bar at the top, then from the side's sub-items.
    for where in ('#system-bar', '.side .sub'):
        for t in SYSTEM:
            page.click('.side > button[data-top="system"]')
            page.click(f'{where} [data-tab="{t}"]')
            p = picked(page)
            assert p == {'top': ['system'], 'sub': [t], 'bar': [t], 'open': [t]}, (where, p)
    # The last System tab is remembered.
    page.click('.side > button[data-top="car"]')
    page.click('.side > button[data-top="system"]')
    assert picked(page)['open'] == ['views']
    # The places and the test groups from the side, from another tab.
    for place in ['hall', 'lot', 'campus', 'lab']:
        page.click('.side > button[data-top="drive"]')
        page.click('.side > button[data-top="places"]')
        page.click(f'.side .sub [data-place="{place}"]')
        p = picked(page)
        assert p == {'top': ['places'], 'sub': [place], 'bar': [], 'open': ['places']}, p
        # The Places tab's own buttons agree.
        assert page.locator('#places .places button.on').all_inner_texts() == [
            page.locator(f'#places [data-place="{place}"]').inner_text()]
    for group in ['hall', 'lot', 'bench']:
        page.click('.side > button[data-top="tests"]')
        page.click(f'.side .sub [data-tgroup="{group}"]')
        p = picked(page)
        assert p == {'top': ['tests'], 'sub': [group], 'bar': [], 'open': ['tests']}, p
    assert errors == []
    page.close()


@pytest.mark.parametrize('hash_,open_', [('#inside', 'nodes'), ('#system', 'nodes'),
                                         ('#hops', 'hops'), ('#tests', 'tests')])
def test_addresses_open_their_tab(browser, hash_, open_):
    # /#inside, the old name, still opens System.
    page, errors = open_page(browser, hash_)
    p = picked(page)
    assert p['open'] == [open_]
    assert p['top'] == ['system' if open_ in SYSTEM else open_]
    assert errors == []
    page.close()


ABOUT = {'host': 'bens-mac', 'os': 'macos', 'views': False, 'showcase': None}


def test_a_lost_aav_web_is_red_but_calm_between_the_showcases_scenes(browser):
    # The car: aav_web gone is the red alarm.
    page, errors = open_page(browser, about=ABOUT)
    page.wait_for_function('document.getElementById("gone").style.display === "block"')
    gone = page.locator('#gone')
    assert 'NO NEWS FROM aav_web' in gone.inner_text()
    assert 'calm' not in (gone.get_attribute('class') or '')
    page.close()
    # The showcase restarting its simulator: a calm note with its caption.
    page, errors = open_page(browser, about={**ABOUT, 'showcase': 'Scene 2 of 9: a box'})
    page.wait_for_function('document.getElementById("gone").classList.contains("calm")')
    calm = page.locator('#gone').inner_text()
    assert 'Between scenes' in calm and 'Scene 2 of 9' in calm
    assert errors == []
    page.close()


def test_the_views_tab_says_when_it_has_no_views(browser):
    page, errors = open_page(browser, '#views', about=ABOUT)
    page.wait_for_selector('#views-off', state='visible')
    assert 'pixi run web-views' in page.locator('#views-off').inner_text()
    # No black windows: none shown, none loading.
    shown = page.evaluate('[...document.querySelectorAll("#vgrid .slot")]'
                          '.filter(s => !s.hidden).map(s => s.id)')
    assert shown == ['slot-graph']
    assert page.evaluate('[...document.querySelectorAll("iframe.vframe")]'
                         '.every(f => !f.getAttribute("src") || f.src === "about:blank")')
    # The top bar says where the page runs once it knows the source: here, nothing heard.
    assert page.locator('#h-where').inner_text() == 'this Mac'
    assert errors == []
    page.close()
