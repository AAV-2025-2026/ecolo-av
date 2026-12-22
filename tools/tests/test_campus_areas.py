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


def lot_and_road():
    roads = [('Library Road', [(0.0, 0.0), (100.0, 0.0)])]
    lots = {'P5': [[0.0, 20.0], [30.0, 20.0], [30.0, 40.0], [0.0, 40.0]]}
    return ca.areas(roads, lots)


def test_each_area_counts_its_drives_and_gets_its_mark():
    found = lot_and_road()
    store = {}
    seen = ca.coverage(found, ['d1', 'd2'], lambda d: [(x, 30.0) for x in range(0, 31, 2)],
                       store)
    by_area = {k: set(v) for k, v in store['by_area'].items()}
    page = {a['id']: a for a in ca.page_of(found, seen, by_area)['areas']}
    assert (page['lot:P5']['drives'], page['lot:P5']['mark']) == (2, '◐')
    assert page['lot:P5']['bake'], 'two drives: BAKE may run'
    assert (page['road:Library Road:1']['state'], page['road:Library Road:1']['mark']) == (
        'none', '✗')
    joins = {'lot:P5': 'waiting'}
    lot = {a['id']: a for a in ca.page_of(found, seen, by_area, joins)['areas']}['lot:P5']
    assert (lot['mark'], lot['bake']) == ('⏳', False), 'baked: waiting for Approve'
    whole = ca.page_of(found, seen, by_area, {'lot:P5': 'joined'})
    assert whole['joined'] == 1 and whole['areas'][1]['mark'] == '✓'
    # An old store (no drives by area) is read again whole.
    old = {'drives': ['d1'], 'seen': {}}
    ca.coverage(found, ['d1'], lambda d: [(5.0, 30.0)], old)
    assert old['by_area'] == {'lot:P5': ['d1']}


def tiles(folder, areas=(), approved=False):
    from aav_description import tiles_link
    folder.mkdir(parents=True)
    joined = ''.join(f'- {{area: "{a}", from: x}}\n' for a in areas)
    (folder / 'chunks.yaml').write_text('version: 3\nlayers: {}\n'
                                        + (f'joined:\n{joined}' if areas else ''))
    if approved:
        tiles_link.write_approval(folder, 'Ben')


def test_the_marks_come_from_the_linked_folder_and_the_newer_ones(tmp_path):
    import os
    campus = tmp_path / 'campus'
    tiles(campus / 'chunks-1', ['lot:P4'], approved=True)
    tiles(campus / 'chunks-2', ['lot:P4', 'lot:P5'])
    tiles(campus / 'chunks-0', approved=True)
    os.symlink('chunks-1', campus / 'chunks')
    assert ca.join_states(campus) == {'lot:P4': 'joined', 'lot:P5': 'waiting'}
    # Undo to chunks-0: P4 is no longer joined; both newer folders wait.
    os.remove(campus / 'chunks')
    os.symlink('chunks-0', campus / 'chunks')
    assert ca.join_states(campus) == {'lot:P4': 'waiting', 'lot:P5': 'waiting'}
    assert ca.join_states(tmp_path / 'nowhere') == {}


def test_a_footprint_for_tile_join():
    lot, road = lot_and_road()[1], lot_and_road()[0]
    text = ca.footprint_of(lot)
    assert 'area: "lot:P5"' in text and 'ring: [[0.00, 20.00]' in text
    assert 'line: [[0.00, 0.00], [100.00, 0.00]]' in ca.footprint_of(road)
    assert 'half_width_m: 3.5' in ca.footprint_of(road)


def test_the_bake_needs_two_drives_and_writes_a_new_folder(tmp_path):
    import os
    from aav_description import tiles_link
    import pytest
    campus = tmp_path / 'campus'
    tiles(campus / 'chunks-0', approved=True)
    os.symlink('chunks-0', campus / 'chunks')
    lot = lot_and_road()[1]
    with pytest.raises(ValueError, match='2 at least'):
        ca.bake_commands(lot, ['d1'], campus, tmp_path / 'areas')
    folder, out, (area_map, join, kerbs) = ca.bake_commands(lot, ['d1', 'd2'], campus,
                                                            tmp_path / 'areas')
    assert folder == tmp_path / 'areas' / 'lot_P5' and out == campus / 'chunks-1'
    assert area_map[1].endswith('map_area.py') and area_map[-2:] == ['--out', str(folder)]
    assert join[join.index('--tiles') + 1] == str(campus / tiles_link.LINK)
    assert join[-2:] == ['--out', str(out)]
    # The joiner's step 9: the kerbs into the new folder, placed by this area's join.
    assert 'kerb-bake' in kerbs and kerbs[kerbs.index('--features') + 1] == 'bag'
    assert kerbs[kerbs.index('--') + 1] == str(folder)
    assert kerbs[kerbs.index('--tiles') + 1] == str(out)
    assert kerbs[kerbs.index('--area') + 1] == 'lot:P5'
    # Run with stand-ins: map-area, tile-join (prints its cells line), map_cells, kerb-bake.
    ran = []

    class Done:
        stdout = 'tile-join: ...\n  python3 tools/map_cells.py x --out y --chunks 1_0,2_0\n'

    def run(command, **kw):
        ran.append(command)
        return Done()

    assert ca.bake(lot, ['d1', 'd2'], campus, run=run,
                   out_root=tmp_path / 'areas') == campus / 'chunks-1'
    assert 'lot:P5' in (tmp_path / 'areas' / 'lot_P5' / 'footprint.yaml').read_text()
    assert ran[2][-2:] == ['--chunks', '1_0,2_0'] and ran[2][-4:-2] == ['--out', str(out)]
    assert 'kerb-bake' in ran[3]
