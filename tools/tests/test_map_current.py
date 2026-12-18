"""`pixi run map-current`: list, point, prune, on a copy of a campus in a temp folder."""

from aav_description import tiles_link
import map_current


def campus(root):
    """Make a maps/campus with a real chunks/ and one approved join beside it."""
    for name in ('chunks', 'chunks-1'):
        (root / name).mkdir(parents=True)
        (root / name / 'chunks.yaml').write_text('version: 3\nlayers: {}\n')
    (root / 'chunks-1' / 'chunks.yaml').write_text(
        'version: 3\nlayers: {}\njoined:\n- {area: "lot:P4", from: chunks}\n')
    tiles_link.write_approval(root / 'chunks-1', 'Ben', at='2026-12-21T15:02Z')
    return root


def test_list_point_and_prune(tmp_path, capsys):
    root = campus(tmp_path / 'campus')
    assert map_current.main(['--map', str(root)]) == 0
    out = capsys.readouterr().out
    assert 'a real folder' in out and 'chunks-1' in out and 'joined: lot:P4' in out
    assert map_current.main(['--map', str(root), 'chunks-1']) == 0
    out = capsys.readouterr().out
    assert '-> chunks-1' in out
    assert '* chunks-1' in out and 'from chunks-0' in out
    assert '  chunks-0' in out and tiles_link.IN_USE_BEFORE in out
    # The linked one is never removed.
    assert map_current.main(['--map', str(root), '--remove', 'chunks-1']) == 1
    assert 'the link names it' in capsys.readouterr().err
    assert map_current.main(['--map', str(root), '--prune', '1']) == 0
    assert 'pruned: chunks-0' in capsys.readouterr().out
    assert (root / 'chunks-1').is_dir() and not (root / 'chunks-0').exists()


def test_an_unapproved_folder_is_refused(tmp_path, capsys):
    root = campus(tmp_path / 'campus')
    (root / 'chunks-2').mkdir()
    assert map_current.main(['--map', str(root), 'chunks-2']) == 1
    assert 'not approved' in capsys.readouterr().err
    assert not tiles_link.is_link(root), 'nothing moved'
