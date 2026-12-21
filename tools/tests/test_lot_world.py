"""The lot world (tools/lot_world.py): current in git, RUN ALL's area clear, nothing solid near."""

import lot_world as lw
import run_all_plan


def test_the_world_in_git_is_what_the_tool_makes():
    assert lw.differences(lw.everything()) == [], 'run: pixi run python3 tools/lot_world.py'


def test_the_tarmac_holds_run_alls_area():
    # run_all.py's default area at its default corner (0, 0, 0).
    area = run_all_plan.Area.parse('60x36', '0,0,0')
    corners = [area.to_map(x, y)[:2] for x in (0.0, 60.0) for y in (0.0, 36.0)]
    x0, x1, y0, y1 = lw.TARMAC_XY
    assert all(x0 < x < x1 and y0 < y < y1 for x, y in corners)


def test_nothing_solid_within_twelve_metres_of_the_tarmac():
    _, _, solids = lw.build()
    assert solids, 'trees and buildings'
    x0, x1, y0, y1 = lw.TARMAC_XY
    for name, x, y, hx, hy in solids:
        dx = max(x0 - (x + hx), (x - hx) - x1, 0.0)
        dy = max(y0 - (y + hy), (y - hy) - y1, 0.0)
        assert max(dx, dy) >= lw.TREES_OFF, (name, x, y)


def test_it_renders_the_sensors():
    sdf, _, _ = lw.build()
    assert 'ravensim::sensors' in sdf and '<world name="aav">' in sdf
