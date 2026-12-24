"""
The campus tiles' link (the map joiner, §6): the first move, pointing, approval, pruning.

Each test builds a small maps/campus of its own in a temp folder: never the real one.
"""

import os

from aav_description import tiles_link
import pytest


def tiles(folder, joined=None, edits_from=None, approved=None):
    """Make a small tiles folder: a manifest, one NDT file; a join record or lane edits."""
    folder.mkdir(parents=True)
    (folder / 'ndt').mkdir()
    (folder / 'ndt' / '0_0.pcd').write_text('points')
    text = 'version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {ndt: 1}\n'
    if joined:
        text += 'joined:\n' + ''.join(f'- {{area: "{a}", from: {f}}}\n' for a, f in joined)
    (folder / 'chunks.yaml').write_text(text)
    if edits_from:
        (folder / 'edits.yaml').write_text(f'from: {edits_from}\nedits: []\n')
    if approved:
        tiles_link.write_approval(folder, approved, at='2026-12-21T15:02Z')
    return folder


def test_the_first_move_makes_the_link_and_approves_what_was_in_use(tmp_path):
    tiles(tmp_path / 'chunks')
    assert tiles_link.linked(tmp_path) == (tmp_path / 'chunks').resolve()
    assert not tiles_link.is_link(tmp_path)
    assert tiles_link.is_approved(tmp_path / 'chunks'), 'a real chunks/ is in use: fine'
    assert tiles_link.adopt(tmp_path)
    assert tiles_link.is_link(tmp_path)
    assert os.readlink(tmp_path / 'chunks') == 'chunks-0', 'relative: the folder can move'
    assert (tmp_path / 'chunks' / 'ndt' / '0_0.pcd').read_text() == 'points'
    assert tiles_link.approval(tmp_path / 'chunks-0')['approved_by'] == tiles_link.IN_USE_BEFORE
    assert not tiles_link.adopt(tmp_path), 'once only'


def test_the_first_move_refuses_a_chunks_0_already_there(tmp_path):
    tiles(tmp_path / 'chunks')
    tiles(tmp_path / 'chunks-0')
    with pytest.raises(tiles_link.LinkError, match='there already'):
        tiles_link.adopt(tmp_path)
    assert not tiles_link.is_link(tmp_path)


def test_point_only_at_an_approved_folder_and_undo(tmp_path):
    tiles(tmp_path / 'chunks')
    tiles(tmp_path / 'chunks-1', joined=[('lot:P4', 'chunks')])
    with pytest.raises(tiles_link.LinkError, match='not approved'):
        tiles_link.point(tmp_path, 'chunks-1')
    assert not tiles_link.is_link(tmp_path), 'a refusal changes nothing'
    tiles_link.write_approval(tmp_path / 'chunks-1', 'Ben')
    tiles_link.point(tmp_path, 'chunks-1')
    assert tiles_link.linked(tmp_path).name == 'chunks-1'
    # CUJ 3, undo: back to the folder before the join.
    tiles_link.point(tmp_path, 'chunks-0')
    assert tiles_link.linked(tmp_path).name == 'chunks-0'
    with pytest.raises(tiles_link.LinkError, match='not a chunks'):
        tiles_link.point(tmp_path, 'elsewhere')
    with pytest.raises(tiles_link.LinkError, match='no such'):
        tiles_link.point(tmp_path, 'chunks-9')


def test_made_from_reads_the_newest_writer(tmp_path):
    tiles(tmp_path / 'chunks-1', joined=[('lot:P4', 'chunks')])
    tiles(tmp_path / 'chunks-2', joined=[('lot:P4', 'chunks'), ('lot:P5', 'chunks-1')])
    tiles(tmp_path / 'chunks-3', joined=[('lot:P4', 'chunks')], edits_from='chunks-2')
    assert tiles_link.made_from(tmp_path / 'chunks-1') == 'chunks-0', 'chunks, before the move'
    assert tiles_link.made_from(tmp_path / 'chunks-2') == 'chunks-1'
    assert tiles_link.made_from(tmp_path / 'chunks-3') == 'chunks-2', 'a lane save'
    tiles(tmp_path / 'chunks-4')
    assert tiles_link.made_from(tmp_path / 'chunks-4') is None


def test_prune_never_removes_the_linked_folder(tmp_path):
    tiles(tmp_path / 'chunks')
    for n in range(1, 6):
        tiles(tmp_path / f'chunks-{n}', approved='Ben')
    tiles_link.point(tmp_path, 'chunks-2')
    gone = tiles_link.prune(tmp_path, 2)
    assert gone == ['chunks-0', 'chunks-1', 'chunks-3']
    assert sorted(p.name for _, p in tiles_link.folders(tmp_path)) == [
        'chunks-2', 'chunks-4', 'chunks-5']
    assert tiles_link.linked(tmp_path).name == 'chunks-2'
    # Even keeping 1, the linked one stays.
    assert tiles_link.prune(tmp_path, 1) == ['chunks-4']
    with pytest.raises(tiles_link.LinkError, match='the link names it'):
        tiles_link.remove(tmp_path, 'chunks-2')
    with pytest.raises(tiles_link.LinkError, match='at least 1'):
        tiles_link.prune(tmp_path, 0)


def test_readers_resolve_the_link_once_and_refuse_an_unapproved_folder(tmp_path):
    tiles(tmp_path / 'chunks')
    assert tiles_link.resolve_for_readers(tmp_path / 'chunks') == (tmp_path / 'chunks').resolve()
    tiles_link.adopt(tmp_path)
    assert tiles_link.resolve_for_readers(tmp_path / 'chunks').name == 'chunks-0'
    tiles(tmp_path / 'chunks-1', joined=[('lot:P4', 'chunks-0')])
    with pytest.raises(tiles_link.LinkError, match='not approved'):
        tiles_link.resolve_for_readers(tmp_path / 'chunks-1')
    # The link moved by hand to a join nobody approved: refused too.
    os.remove(tmp_path / 'chunks')
    os.symlink('chunks-1', tmp_path / 'chunks')
    with pytest.raises(tiles_link.LinkError, match='Approve'):
        tiles_link.resolve_for_readers(tmp_path / 'chunks')
    # Another map (a drive's, a scene's) is no concern of the link's.
    other = tmp_path / 'drive' / 'chunks-x'
    other.mkdir(parents=True)
    assert tiles_link.resolve_for_readers(other) == other.resolve()


def test_a_second_approval_is_refused(tmp_path):
    folder = tiles(tmp_path / 'chunks-1', approved='Ben')
    with pytest.raises(tiles_link.LinkError, match='approved already'):
        tiles_link.write_approval(folder, 'Arsh')
    with pytest.raises(tiles_link.LinkError, match='a name'):
        tiles_link.write_approval(tiles(tmp_path / 'chunks-2'), ' ')


def test_a_layer_folder_resolves_through_the_link(tmp_path):
    tiles(tmp_path / 'chunks')
    assert tiles_link.resolve_tiles_path(tmp_path / 'chunks' / 'ndt') == (
        tmp_path / 'chunks' / 'ndt').resolve()
    tiles_link.adopt(tmp_path)
    assert tiles_link.resolve_tiles_path(tmp_path / 'chunks' / 'ndt') == (
        tmp_path / 'chunks-0' / 'ndt').resolve()
    tiles(tmp_path / 'chunks-1', joined=[('lot:P4', 'chunks-0')])
    with pytest.raises(tiles_link.LinkError):
        tiles_link.resolve_tiles_path(tmp_path / 'chunks-1' / 'ndt')
    # Not strict (the lane layer's folder named by hand): passes; the link, never.
    assert tiles_link.resolve_tiles_path(tmp_path / 'chunks-1', strict=False).name == 'chunks-1'
    os.remove(tmp_path / 'chunks')
    os.symlink('chunks-1', tmp_path / 'chunks')
    with pytest.raises(tiles_link.LinkError):
        tiles_link.resolve_tiles_path(tmp_path / 'chunks', strict=False)
    assert tiles_link.next_folder(tmp_path).name == 'chunks-2'


def test_a_writers_record_says_where_it_came_from(tmp_path):
    folder = tiles(tmp_path / 'chunks-3')
    tiles_link.write_made_from(folder, 'chunks-2', 'pixi run campus')
    assert tiles_link.made_from(folder) == 'chunks-2'


def test_the_launch_helpers_resolve_the_link_once(tmp_path):
    from aav_description import lane_map, vehicle
    tiles(tmp_path / 'chunks')
    (tmp_path / 'chunks' / 'chunks.yaml').write_text(
        'version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {ndt: 1, lanemap: 1}\n')
    tiles_link.adopt(tmp_path)
    real = str((tmp_path / 'chunks-0').resolve())
    # The costmap's chunks, NDT's on the car, the lane layer: each the real folder.
    assert vehicle.costmap_chunks_block(str(tmp_path / 'chunks'))['dir'] == real
    assert vehicle.car_ndt_chunks('', tiles=str(tmp_path / 'chunks')) == real + '/ndt'
    assert vehicle.car_ndt_chunks('', ndt_map='lot.pcd', tiles=str(tmp_path / 'chunks')) == ''
    assert vehicle.car_ndt_chunks('off', tiles=str(tmp_path / 'chunks')) == ''
    assert lane_map.lanemap_folder(str(tmp_path / 'chunks')) == real
    # The link moved by hand to a folder nobody approved: every one refuses.
    tiles(tmp_path / 'chunks-1', joined=[('lot:P4', 'chunks-0')])
    (tmp_path / 'chunks-1' / 'chunks.yaml').write_text(
        'version: 3\norigin: [0.0, 0.0]\nsize: 64.0\nlayers: {ndt: 1, lanemap: 1}\n')
    os.remove(tmp_path / 'chunks')
    os.symlink('chunks-1', tmp_path / 'chunks')
    for call in (lambda: vehicle.costmap_chunks_block(str(tmp_path / 'chunks')),
                 lambda: vehicle.car_ndt_chunks('', tiles=str(tmp_path / 'chunks')),
                 lambda: lane_map.lanemap_folder(str(tmp_path / 'chunks'))):
        with pytest.raises(ValueError, match='not approved'):
            call()
