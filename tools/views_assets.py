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

The chunks too (the screens in the browser, step 3: aav_web --maps sends them as they are,
never compressing on the Orin): every file in chunks/<layer>/ gets a .gz, whatever its
size, and a .br (brotli -q 9) when the brotli program is on the PATH (pixi's webviews
environment has it; without it the .gz is sent).
"""

import argparse
import gzip
import os
from pathlib import Path
import shutil
import subprocess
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


def chunk_files(root: Path):
    """Return every chunk file under `root`/chunks/<layer>/, in a fixed order."""
    chunks = root / 'chunks'
    if not chunks.is_dir():
        return []
    return [path for layer in sorted(chunks.iterdir()) if layer.is_dir()
            for path in sorted(layer.iterdir())
            if path.is_file() and not path.name.startswith('.')
            and path.suffix.lower() not in PACKED and not path.name.endswith('.tmp')]


def stale(path: Path, suffix: str = '.gz') -> bool:
    """Return whether `path`'s .gz (or other `suffix`) is missing or older than it."""
    packed = path.with_name(path.name + suffix)
    return not packed.exists() or packed.stat().st_mtime < path.stat().st_mtime


def brotli_beside(paths, program=None) -> int:
    """
    Write a .br beside each of `paths` with the brotli program (-q 9), in batches.

    Return how many; 0 when the program isn't on the PATH.
    """
    if program is None:
        program = shutil.which('brotli')
    if not program or not paths:
        return 0
    paths = [str(p) for p in paths]
    for start in range(0, len(paths), 400):
        subprocess.run([program, '-q', '9', '-k', '-f', '--', *paths[start:start + 400]],
                       check=True)
    # brotli gives the .br its source's time to the second, older than the source's own
    # (nanoseconds): made now, so the next run doesn't take it for stale.
    for path in paths:
        os.utime(path + '.br')
    return len(paths)


def pack(path: Path, min_saving: float | None = MIN_SAVING) -> tuple[int, int]:
    """
    Gzip `path` beside itself, unless that saves too little. Return (raw, on the wire).

    `min_saving=None` keeps the .gz whatever its size: a chunk of a few bytes that gzip
    makes bigger still gets one, or it would count as missing, and be made again, on
    every run.
    """
    raw = path.read_bytes()
    packed = gzip.compress(raw, compresslevel=6, mtime=0)
    gz = path.with_name(path.name + '.gz')
    if min_saving is not None and len(packed) > len(raw) * (1 - min_saving):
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
    chunks = chunk_files(args.folder)
    chunks_gz = [p for p in chunks if stale(p)]
    chunks_br = [p for p in chunks if stale(p, '.br')]
    if args.check or not (todo or chunks_gz or chunks_br):
        state = 'to make' if todo or chunks_gz or chunks_br else 'all up to date'
        print(f'views-assets: {len(todo)} .gz, {len(chunks_gz)} chunk .gz and '
              f'{len(chunks_br)} chunk .br {state} in {args.folder}')
        return 0
    raw_total = wire_total = 0
    for path in todo:
        raw, wire = pack(path)
        raw_total += raw
        wire_total += wire
    if todo:
        print(f'views-assets: {len(todo)} file(s) gzipped in {args.folder}: '
              f'{raw_total / 1e6:.1f} MB to {wire_total / 1e6:.1f} MB')
    if chunks_gz:
        # Any size: a chunk crosses the car's WiFi as it comes into view. Kept even when
        # gzip adds bytes (a cells/ chunk of 32 bytes): else it is "missing" every run.
        sizes = [pack(path, min_saving=None) for path in chunks_gz]
        raw, wire = sum(r for r, _ in sizes), sum(w for _, w in sizes)
        print(f'views-assets: {len(chunks_gz)} chunk file(s) gzipped: '
              f'{raw / 1e6:.1f} MB to {wire / 1e6:.1f} MB')
    made = brotli_beside(chunks_br)
    if chunks_br and not made:
        print('views-assets: no brotli program: the chunks go as .gz '
              '(pixi run -e webviews python3 tools/views_assets.py makes the .br)')
    elif made:
        print(f'views-assets: {made} chunk .br file(s) (brotli -q 9)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
