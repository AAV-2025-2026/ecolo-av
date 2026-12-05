"""tools/views_assets.py: the campus files gzipped once, beside themselves."""

import gzip
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import views_assets  # noqa: E402


def campus(tmp_path):
    """Return a small campus: a world file, a big mesh, a small one, a picture."""
    (tmp_path / 'meshes').mkdir()
    (tmp_path / 'textures').mkdir()
    (tmp_path / 'campus.sdf').write_text('<sdf/>\n' * 10_000)
    (tmp_path / 'meshes' / 'road.obj').write_text('v 0 0 0\n' * 20_000)
    (tmp_path / 'meshes' / 'tiny.obj').write_text('v 0 0 0\n')
    (tmp_path / 'textures' / 'road.png').write_bytes(os.urandom(100_000))
    return tmp_path


def test_big_text_files_are_gzipped_and_pictures_left(tmp_path):
    root = campus(tmp_path)
    assert views_assets.main([str(root)]) == 0
    gz = root / 'meshes' / 'road.obj.gz'
    assert gzip.decompress(gz.read_bytes()) == (root / 'meshes' / 'road.obj').read_bytes()
    assert (root / 'campus.sdf.gz').exists()
    assert not (root / 'meshes' / 'tiny.obj.gz').exists()
    assert not (root / 'textures' / 'road.png.gz').exists()


def test_only_missing_or_old_ones_are_made_again(tmp_path):
    root = campus(tmp_path)
    views_assets.main([str(root)])
    mesh = root / 'meshes' / 'road.obj'
    assert not views_assets.stale(mesh)
    later = mesh.stat().st_mtime + 10
    os.utime(mesh, (later, later))
    assert views_assets.stale(mesh)
    assert [p.name for p in views_assets.candidates(root) if views_assets.stale(p)] == ['road.obj']


def test_a_file_gzip_cannot_shrink_keeps_no_gz(tmp_path):
    root = campus(tmp_path)
    noise = root / 'meshes' / 'noise.obj'
    noise.write_bytes(os.urandom(64 * 1024))
    assert views_assets.pack(noise) == (64 * 1024, 64 * 1024)
    assert not noise.with_name('noise.obj.gz').exists()


def test_no_campus_is_said(tmp_path, capsys):
    assert views_assets.main([str(tmp_path)]) == 1
    assert 'pixi run campus' in capsys.readouterr().err
