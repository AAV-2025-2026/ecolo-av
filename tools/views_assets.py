"""
The campus files the browser's views fetch, gzipped once beside themselves.

aav_web (--views-assets) sends a file's .gz as it is when there is one, so the car's
computer never compresses the 160 MB of meshes for each browser, and the views'
loading screen knows each file's size on the wire (/views/assets/sizes.json) before it
comes: "Loading the campus (9.8 of 25.6 MB)". Without them aav_web gzips each file as it
goes, and the loading screen counts files.

  python3 tools/views_assets.py maps/campus          # the .gz files that are missing or old
  python3 tools/views_assets.py maps/campus --check  # say what would be made, make nothing

What: the folder's own files and those in meshes/ (the same as sizes.json lists), each
over 32 KB that gzip makes at least a tenth smaller (not the pictures: PNG is packed
already). A .gz is made again when its file is newer. tools/campus_world.py runs this
after it builds the campus; tools/twin_demo.sh before it serves the views.
"""

import argparse
import gzip
from pathlib import Path
import sys

# Smaller files aren't worth it; a .gz must save this share or it isn't kept.
MIN_BYTES = 32 * 1024
MIN_SAVING = 0.10
# What sizes.json lists (aav_web's SIZED_FOLDERS): the folder itself, then these.
FOLDERS = ('', 'meshes')
# Already packed: never gzipped.
PACKED = {'.png', '.jpg', '.jpeg', '.gz', '.br', '.ktx2', '.zip'}


def candidates(root: Path):
    """Return the files to gzip under `root`, in a fixed order."""
    found = []
    for folder in FOLDERS:
        here = root / folder
        if not here.is_dir():
            continue
        for path in sorted(here.iterdir()):
            if (path.is_file() and not path.name.startswith('.')
                    and path.suffix.lower() not in PACKED
                    and path.stat().st_size >= MIN_BYTES):
                found.append(path)
    return found


def stale(path: Path) -> bool:
    """Return whether `path`'s .gz is missing or older than it."""
    gz = path.with_name(path.name + '.gz')
    return not gz.exists() or gz.stat().st_mtime < path.stat().st_mtime


def pack(path: Path) -> tuple[int, int]:
    """Gzip `path` beside itself, unless that saves too little. Return (raw, on the wire)."""
    raw = path.read_bytes()
    packed = gzip.compress(raw, compresslevel=6, mtime=0)
    gz = path.with_name(path.name + '.gz')
    if len(packed) > len(raw) * (1 - MIN_SAVING):
        gz.unlink(missing_ok=True)
        return len(raw), len(raw)
    tmp = gz.with_name(gz.name + '.tmp')
    tmp.write_bytes(packed)
    tmp.replace(gz)
    return len(raw), len(packed)


def main(argv=None):
    """Gzip what is missing or old; print what was done."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('folder', type=Path, help='the campus model (maps/campus)')
    parser.add_argument('--check', action='store_true', help='say what would be made, only')
    args = parser.parse_args(argv)
    if not (args.folder / 'campus.sdf').is_file():
        print(f'views-assets: no {args.folder}/campus.sdf (pixi run campus)', file=sys.stderr)
        return 1
    todo = [p for p in candidates(args.folder) if stale(p)]
    if args.check or not todo:
        state = 'to make' if todo else 'all up to date'
        print(f'views-assets: {len(todo)} .gz {state} in {args.folder}')
        return 0
    raw_total = wire_total = 0
    for path in todo:
        raw, wire = pack(path)
        raw_total += raw
        wire_total += wire
    print(f'views-assets: {len(todo)} file(s) gzipped in {args.folder}: '
          f'{raw_total / 1e6:.1f} MB to {wire_total / 1e6:.1f} MB')
    return 0


if __name__ == '__main__':
    sys.exit(main())
