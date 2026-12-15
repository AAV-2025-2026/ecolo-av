"""The Campus page's areas and their coverage (tools/campus_areas.py): no ROS, no files."""

import campus_areas as ca


def test_roads_are_cut_at_their_junctions():
    a = [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)]
    b = [(50.0, 0.0), (50.0, 60.0)]
    pieces = ca.split_at_junctions([a, b])
    assert sorted(map(tuple, pieces)) == sorted([((0.0, 0.0), (50.0, 0.0)),
                                                 ((50.0, 0.0), (100.0, 0.0)),
                                                 ((50.0, 0.0), (50.0, 60.0))])


def test_an_area_is_mapped_once_a_drive_passed_most_of_it():
    roads = [('Library Road', [(0.0, 0.0), (100.0, 0.0)])]
    lots = {'P5': [[0.0, 20.0], [30.0, 20.0], [30.0, 40.0], [0.0, 40.0]]}
    found = ca.areas(roads, lots)
    assert [a['id'] for a in found] == ['road:Library Road:1', 'lot:P5']
    store = {}
    # A drive down the first 80 m of the road: the road mapped, the lot (20-40 m off) partly.
    path = [(x, 0.0) for x in range(0, 81, 2)]
    seen = ca.coverage(found, ['drive-1'], lambda d: path, store)
    page = {a['id']: a for a in ca.page_of(found, seen)['areas']}
    assert page['road:Library Road:1']['mapped']
    assert not page['lot:P5']['mapped']
    # The same drive again is not read twice; a second along the lot maps it.
    seen = ca.coverage(found, ['drive-1', 'drive-2'],
                       lambda d: [(x, 30.0) for x in range(0, 31, 2)], store)
    assert store['drives'] == ['drive-1', 'drive-2']
    page = {a['id']: a for a in ca.page_of(found, seen)['areas']}
    assert page['lot:P5']['mapped'] and page['lot:P5']['seen'] == 1.0
