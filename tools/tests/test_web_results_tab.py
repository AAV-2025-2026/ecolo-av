"""
The Tests tab's results sub-tabs (results.js) in a real browser, on made-up answers.

Headless Chromium through Playwright (pixi's webviews environment):

    pixi run -e webviews python -m pytest tools/tests/test_web_results_tab.py

Each /api/results/* answer is the shape aav_web's results.rs gives; the page must draw it,
ask only when a sub-tab opens (no polling), and open a number's history on a click.
"""

import json
from urllib.parse import urlparse

import pytest
import test_web_page_tabs as tabs

pytestmark = pytest.mark.skipif(tabs.sync_playwright is None, reason='no Playwright here')


@pytest.fixture(scope='module')
def browser():
    with tabs.sync_playwright() as p:
        try:
            b = p.chromium.launch()
        except tabs.BrowserError as e:   # no Chromium downloaded here
            pytest.skip(f'no headless Chromium: {e}')
        yield b
        b.close()


LAST = {'id': 'b', 'time': '2026-12-21T10:00:00-05:00', 'commit': '117eb7255', 'passed': True}
ANSWERS = {
    'tests': {'skipped': 0, 'tests': [
        {'tool': 'nightly', 'test': 's-course', 'machine': 'mac', 'runs': 3,
         'last': dict(LAST, names=['time_s', 'closest_m'])},
        {'tool': 'profile', 'test': 's-course', 'machine': 'mac', 'runs': 2,
         'last': dict(LAST, names=['cpu/ego', 'cpu/ndt'])},
        {'tool': 'benchmark', 'test': 'ndt-core', 'machine': 'mac', 'runs': 4,
         'last': dict(LAST, names=['ndt-core/align/ndt match'])}]},
    'series': {'name': 'time_s', 'points': [
        {'id': 'a', 'time': '2026-12-20T02:00:00-05:00', 'commit': 'aaa', 'dirty': False,
         'value': 110.0, 'flag': 'steady'},
        {'id': 'b', 'time': '2026-12-21T02:00:00-05:00', 'commit': 'bbb', 'dirty': True,
         'value': 140.0, 'flag': 'worse'}]},
    'stacked': {'bands': ['ego', 'ndt'], 'runs': [
        {'id': 'a', 'time': 't1', 'commit': 'aaa', 'values': [5.0, 0.0]},
        {'id': 'b', 'time': 't2', 'commit': 'bbb', 'values': [6.0, 20.0]}]},
    'runs': {'runs': [{'id': 'b', 'tool': 'profile', 'test': 's-course', 'machine': 'mac'},
                      {'id': 'a', 'tool': 'profile', 'test': 's-course', 'machine': 'mac'}]},
    'changed': {'from_commit': 'aaa', 'to_commit': 'bbb', 'new': ['cpu/ndt'], 'gone': [],
                'commits': ['bbb a change'],
                'moves': [{'name': 'cpu/ego', 'from': 5.0, 'to': 6.0, 'share': 0.2,
                           'better': 'lower'}]},
    'tree': {'name': 'benchmark', 'children': [{'name': 'ndt-core', 'children': [
        {'name': 'align', 'children': [{'name': 'ndt match', 'last': 2.5e6, 'flag': 'worse',
                                        'children': []}]}]}]},
}


def test_the_sub_tabs_draw_the_store_and_ask_only_when_opened(browser):
    page, asked, errors = browser.new_page(), [], []
    page.on('pageerror', lambda e: errors.append(str(e)))
    html = tabs.page_html()

    def serve(route):
        url = urlparse(route.request.url)
        if url.path == '/':
            return route.fulfill(status=200, content_type='text/html', body=html)
        if url.path.startswith('/api/results/'):
            what = url.path.rsplit('/', 1)[1]
            asked.append(what)
            return route.fulfill(status=200, content_type='application/json',
                                 body=json.dumps(ANSWERS[what]))
        return route.fulfill(status=503, body='')
    page.route('**/*', serve)
    page.goto('http://aav.test/#tests')
    page.wait_for_timeout(300)
    assert asked == []
    page.click('.side .sub [data-tgroup="scores"]')
    page.wait_for_selector('#tg-results .card h2')
    assert 'nightly: s-course' in page.inner_text('#tg-results')
    assert page.is_hidden('#tg-bench')
    page.click('#tg-results details summary')       # time_s's history
    page.wait_for_selector('#tg-results svg circle')
    assert page.locator('#tg-results svg circle').count() == 2
    page.click('.side .sub [data-tgroup="performance"]')
    page.wait_for_selector('#tg-results svg rect')
    text = page.inner_text('#tg-results')
    assert 'CPU by program' in text and 'bbb a change' in text and 'New: cpu/ndt' in text
    assert 'ndt match: 2.50 ms' in text
    before = len(asked)
    page.wait_for_timeout(1500)
    assert len(asked) == before, 'the results are polled'
    page.click('.side .sub [data-tgroup="bench"]')
    assert page.is_hidden('#tg-results')
    assert errors == []
    page.close()
