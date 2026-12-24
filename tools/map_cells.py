"""
The map's static cells: RavenTiles' `cells/` layer, for the views.

Ben, 5 Dec: "The map should know about the ndt cubes".

Each 64 m chunk gets the 1 m cubes (NDT's finest) that hold anything that never moves:
NDT's own points (`chunks/ndt/`, today the campus's guessed map; a drive's map later) and
the bodies Ravensim puts in the world that NDT's map doesn't hold (the campus's stop signs,
`model://stop_sign`, read from the world file and the model's own files). The views draw
them as blue cubes, lighter the higher; a lidar cube in one of them, or beside one, is the
map's, never a moving thing's.

  python3 tools/map_cells.py maps/campus                 # chunks/ndt/ + campus.sdf's signs
  python3 tools/map_cells.py maps/campus --points DIR    # another NDT map's chunks (a drive)
  python3 tools/map_cells.py maps/campus --check         # count, write nothing
  python3 tools/map_cells.py maps/campus --out maps/campus/chunks-7 --chunks 1_0,2_0
                                                         # a join's folder: only those chunks

`--out` is the tiles folder to write (default `<map>/chunks`); its `ndt/` is read unless
`--points` says otherwise. `--chunks` remakes only those chunks' files (the map joiner's
changed chunks, `tile-join`) and leaves the others as they are. A file is removed before it
is written: in a join's folder the others are hard links to the folder it came from, which
must never change.

A chunk's file, `chunks/cells/<i>_<j>.bin`, little-endian:

  | Bytes | What |
  |---|---|
  | 4 | `AAVC` |
  | 1, 3 | version 1, three zero bytes |
  | 4 | the cell's side, m (f32) |
  | 4 | how many cells (u32) |
  | 4 each | a cell: x and y in the chunk (u8 each, from its south-west corner), |
  |        | then z (i16, cells from 0) |

`chunks.yaml` gains `cells: N` under `layers:` (a reader that doesn't know the layer skips
it). `pixi run campus` runs this after the other layers.
"""

import argparse
import math
from pathlib import Path
import re
import shutil
import struct
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
MODELS = ROOT / 'ros' / 'sim' / 'aav_sim_models' / 'models'
CELL = 1.0
MAGIC = b'AAVC'
VERSION = 1
# Points sampled along a body's surfaces this far apart, m: finer than a cell.
SAMPLE = 0.1
# One cell in a file.
ROW = np.dtype([('x', 'u1'), ('y', 'u1'), ('z', '<i2')])


def read_pcd(data: bytes) -> np.ndarray:
    """Return a PCD's x, y, z (n x 3, float64): `DATA binary` (float32 x y z first) or ascii."""
    head, _, body = data.partition(b'\nDATA ')
    fields, sizes, count = [], [], 0
    for line in head.decode('ascii', 'replace').splitlines():
        words = line.split()
        if not words:
            continue
        if words[0] == 'FIELDS':
            fields = words[1:]
        elif words[0] == 'SIZE':
            sizes = [int(w) for w in words[1:]]
        elif words[0] == 'POINTS':
            count = int(words[1])
    kind, _, rest = body.partition(b'\n')
    if fields[:3] != ['x', 'y', 'z']:
        raise ValueError(f'fields {fields}: x y z first')
    if kind.strip() == b'binary':
        width = sum(sizes) if sizes else 12
        rows = np.frombuffer(rest[:count * width], dtype=np.uint8).reshape(count, width)
        xyz = rows[:, :12].copy().view('<f4').reshape(count, 3)
        return xyz.astype(np.float64)
    if kind.strip() == b'ascii':
        values = np.loadtxt(rest.decode().splitlines(), ndmin=2)
        return values[:, :3]
    raise ValueError(f'DATA {kind!r}: binary or ascii only')


def includes(sdf: str, model: str):
    """Return each `<include>` of `model://<model>`: (x, y, z, roll, pitch, yaw)."""
    found = []
    for block in re.findall(r'<include>(.*?)</include>', sdf, re.S):
        if f'model://{model}<' not in block:
            continue
        pose = re.search(r'<pose>([^<]*)</pose>', block)
        numbers = [float(v) for v in pose.group(1).split()] if pose else []
        found.append(tuple((numbers + [0.0] * 6)[:6]))
    return found


def obj_vertices(text: str) -> np.ndarray:
    """Return an OBJ's vertices (n x 3)."""
    rows = [line.split()[1:4] for line in text.splitlines() if line.startswith('v ')]
    return np.array(rows, dtype=float).reshape(-1, 3)


def sign_points(sdf: str, models: Path = MODELS) -> np.ndarray:
    """
    Return points on every stop sign's body in the world, in the map frame.

    The body is the model's own: its post (a cylinder, `model.sdf`) and its plate (the
    mesh's vertices and its middle, at the plate's pose), so what is drawn and what the
    lidar hits come from one place.
    """
    model = (models / 'stop_sign' / 'model.sdf').read_text()
    parts = []
    for visual in re.findall(r'<visual name="[^"]*">(.*?)</visual>', model, re.S):
        pose = [float(v) for v in re.search(r'<pose>([^<]*)</pose>', visual).group(1).split()]
        at = np.array(pose[:3])
        cylinder = re.search(r'<cylinder><radius>([^<]*)</radius><length>([^<]*)</length>',
                             visual)
        mesh = re.search(r'<uri>model://stop_sign/([^<]*)</uri>', visual)
        if cylinder:
            length = float(cylinder.group(2))
            n = max(2, int(length / SAMPLE) + 1)
            zs = np.linspace(-length / 2, length / 2, n)
            parts.append(np.stack([np.zeros(n), np.zeros(n), zs], axis=1) + at)
        elif mesh:
            v = obj_vertices((models / 'stop_sign' / mesh.group(1)).read_text())
            # The plate's outline and its middle, filled in towards the middle.
            fill = [v * k for k in np.linspace(0.0, 1.0, 5)]
            parts.append(np.concatenate(fill) + at)
    body = np.concatenate(parts) if parts else np.zeros((0, 3))
    out = []
    for x, y, z, _, _, yaw in includes(sdf, 'stop_sign'):
        c, s = math.cos(yaw), math.sin(yaw)
        turned = np.stack([body[:, 0] * c - body[:, 1] * s,
                           body[:, 0] * s + body[:, 1] * c, body[:, 2]], axis=1)
        out.append(turned + [x, y, z])
    return np.concatenate(out) if out else np.zeros((0, 3))


def cells_by_chunk(points: np.ndarray, origin, size: float, cell: float = CELL):
    """Return {(i, j): (n x 3) int array of x, y, z cells in that chunk}, each cell once."""
    if len(points) == 0:
        return {}
    keep = np.isfinite(points).all(axis=1)
    p = points[keep]
    gx = np.floor((p[:, 0] - origin[0]) / cell).astype(np.int64)
    gy = np.floor((p[:, 1] - origin[1]) / cell).astype(np.int64)
    gz = np.floor(p[:, 2] / cell).astype(np.int64)
    per = int(round(size / cell))
    unique = np.unique(np.stack([gx, gy, gz], axis=1), axis=0)
    i, j = unique[:, 0] // per, unique[:, 1] // per
    out = {}
    for key in sorted(set(zip(i.tolist(), j.tolist()))):
        mask = (i == key[0]) & (j == key[1])
        local = unique[mask].copy()
        local[:, 0] -= key[0] * per
        local[:, 1] -= key[1] * per
        out[key] = local
    return out


def encode(cells: np.ndarray, cell: float = CELL) -> bytes:
    """Return one chunk's file."""
    rows = np.zeros(len(cells), dtype=ROW)
    rows['x'], rows['y'] = cells[:, 0], cells[:, 1]
    rows['z'] = np.clip(cells[:, 2], -32768, 32767)
    head = MAGIC + bytes([VERSION, 0, 0, 0]) + struct.pack('<fI', cell, len(cells))
    return head + rows.tobytes()


def decode(data: bytes):
    """Return (cell side, n x 3 int array) from one chunk's file."""
    if data[:4] != MAGIC or data[4] != VERSION:
        raise ValueError('not a cells file (version 1)')
    cell, count = struct.unpack_from('<fI', data, 8)
    rows = np.frombuffer(data[16:16 + 4 * count], dtype=ROW)
    return cell, np.stack([rows['x'], rows['y'], rows['z']], axis=1).astype(np.int64)


def chunk_points(folder: Path):
    """Return every point of a folder of `<i>_<j>.pcd` chunks."""
    clouds = [read_pcd(path.read_bytes()) for path in sorted(folder.glob('*.pcd'))]
    return np.concatenate(clouds) if clouds else np.zeros((0, 3))


def remove(path: Path):
    """Remove a file and its web copies (`.gz`, `.br`), if there."""
    path.unlink(missing_ok=True)
    for packed in ('.gz', '.br'):
        path.with_name(path.name + packed).unlink(missing_ok=True)


def write_new(path: Path, data: bytes):
    """Write a file afresh: unlinked first, so a hard link's other name keeps its bytes."""
    remove(path)
    path.write_bytes(data)


def set_layer(manifest: Path, name: str, count: int):
    """Write `name: count` under `layers:` in chunks.yaml, its comments kept."""
    text = manifest.read_text()
    head = ''.join(line for line in text.splitlines(keepends=True) if line.startswith('#'))
    data = yaml.safe_load(text)
    data.setdefault('layers', {})[name] = count
    write_new(manifest, (head + yaml.safe_dump(data, sort_keys=False)).encode())


def parse_chunks(text: str):
    """Return the chunks of `1_0,2_0` as {(1, 0), (2, 0)}."""
    keys = set()
    for word in text.split(','):
        i, _, j = word.strip().partition('_')
        keys.add((int(i), int(j)))
    return keys


def build(map_dir: Path, points_dir: Path = None, world: Path = None, check=False,
          cell: float = CELL, out: Path = None, only=None):
    """
    Make the tiles' cells/ (`out`, default `map_dir`/chunks); return (chunks, cells).

    `only`: a set of (i, j): remake just those chunks' files, the others left as they are.
    """
    chunks = out or map_dir / 'chunks'
    manifest = yaml.safe_load((chunks / 'chunks.yaml').read_text())
    origin, size = manifest['origin'], float(manifest['size'])
    folder = points_dir or chunks / 'ndt'
    if only is None:
        points = chunk_points(folder)
    else:
        clouds = [read_pcd((folder / f'{i}_{j}.pcd').read_bytes()) for i, j in sorted(only)
                  if (folder / f'{i}_{j}.pcd').exists()]
        points = np.concatenate(clouds) if clouds else np.zeros((0, 3))
    world = world or map_dir / 'campus.sdf'
    signs = sign_points(world.read_text()) if world.exists() else np.zeros((0, 3))
    by_chunk = cells_by_chunk(np.concatenate([points, signs]), origin, size, cell)
    if only is not None:
        by_chunk = {key: c for key, c in by_chunk.items() if key in only}
    total = sum(len(c) for c in by_chunk.values())
    if not check:
        cells = chunks / 'cells'
        if only is None:
            if cells.exists():
                shutil.rmtree(cells)
            cells.mkdir()
        else:
            cells.mkdir(exist_ok=True)
            for i, j in only:
                remove(cells / f'{i}_{j}.bin')
        for (i, j), found in by_chunk.items():
            write_new(cells / f'{i}_{j}.bin', encode(found, cell))
        files = len(list(cells.glob('*.bin')))
        set_layer(chunks / 'chunks.yaml', 'cells', files)
    n_signs = len(includes(world.read_text(), 'stop_sign')) if world.exists() else 0
    print(f'map_cells: {len(points)} NDT points, {n_signs} stop signs '
          f'-> {total} cells of {cell} m in {len(by_chunk)} chunks'
          + (' (checked, nothing written)' if check else f' ({chunks / "cells"})'))
    return len(by_chunk), total


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('map', type=Path, help='a map folder with chunks/ (maps/campus)')
    parser.add_argument('--points', type=Path, help='NDT chunks (.pcd); default chunks/ndt')
    parser.add_argument('--world', type=Path, help='the world file; default campus.sdf')
    parser.add_argument('--check', action='store_true', help='count only, write nothing')
    parser.add_argument('--out', type=Path,
                        help='the tiles folder to write; default <map>/chunks')
    parser.add_argument('--chunks', type=parse_chunks,
                        help='only these chunks, as 1_0,2_0 (the others left as they are)')
    args = parser.parse_args(argv)
    tiles = args.out or args.map / 'chunks'
    if not (tiles / 'chunks.yaml').exists():
        sys.exit(f'map_cells: no {tiles / "chunks.yaml"}')
    build(args.map, args.points, args.world, args.check, out=args.out, only=args.chunks)


if __name__ == '__main__':
    main()
