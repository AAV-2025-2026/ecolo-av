#!/usr/bin/env python3
"""
Which campus tiles folder the car reads: list, point the link, prune (the map joiner, step 4).

    pixi run map-current                  # list maps/campus/chunks-<n>/, the linked one marked
    pixi run map-current chunks-6         # point maps/campus/chunks at chunks-6 (undo a join)
    pixi run map-current --prune 5        # keep the newest 5 and the linked one
    pixi run map-current --remove chunks-3
    pixi run map-current --adopt          # the first move: chunks/ to chunks-0/, the link made

`--map DIR`: another map folder (default maps/campus). Only an approved folder (its
`approval.yaml`, written by the map editor's Approve) can be pointed at; the linked one is
never pruned or removed. `tile-join` makes the first move itself. The rules:
`aav_description.tiles_link` (no ROS). Then `pixi run campus --to-orin` copies the
linked folder to the car.
"""

import argparse
from pathlib import Path
import sys

from _source_tree import ROOT
from aav_description import tiles_link

MAP = ROOT / 'maps' / 'campus'


def table(parent):
    """Return the listing as lines of text."""
    rows = tiles_link.listing(parent)
    now = tiles_link.linked(parent)
    lines = []
    if now is None:
        lines.append(f'{parent}/chunks: none')
    elif not tiles_link.is_link(parent):
        lines.append(f'{parent}/chunks: a real folder (no join yet: the first one moves it '
                     'to chunks-0 and makes the link)')
    else:
        lines.append(f'{parent}/chunks -> {now.name}')
    for row in rows:
        mark = '*' if row['linked'] else ' '
        approved = (f"approved by {row['approved_by']}, {row['approved_at']}"
                    if row['approved_by'] else 'NOT approved')
        what = []
        if row['areas']:
            what.append('joined: ' + ', '.join(str(a) for a in row['areas']))
        if row['lanes_saved']:
            what.append('lanes edited')
        source = f" from {row['from']}" if row['from'] else ''
        lines.append(f"{mark} {row['name']:<10} {approved}{source}"
                     + (f"  ({'; '.join(what)})" if what else ''))
    if not rows:
        lines.append('  no chunks-<n> folders')
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('folder', nargs='?', help='a chunks-<n> folder to point the link at')
    parser.add_argument('--map', type=Path, default=MAP, help=f'default {MAP}')
    parser.add_argument('--prune', type=int, metavar='N',
                        help='remove all but the newest N folders and the linked one')
    parser.add_argument('--remove', metavar='NAME', help='remove one folder (never the linked)')
    parser.add_argument('--adopt', action='store_true',
                        help='move a real chunks/ to chunks-0/ and make the link')
    args = parser.parse_args(argv)
    try:
        if args.adopt:
            moved = tiles_link.adopt(args.map)
            print(f'{args.map}: chunks/ moved to chunks-0/, the link made' if moved
                  else f'{args.map}: the link is there already')
        if args.folder:
            target = tiles_link.point(args.map, args.folder)
            print(f'{args.map}/chunks -> {target.name}: readers started from now on open it')
        if args.remove:
            tiles_link.remove(args.map, args.remove)
            print(f'removed {args.remove}')
        if args.prune is not None:
            gone = tiles_link.prune(args.map, args.prune)
            print(f"pruned: {', '.join(gone) if gone else 'nothing'}")
    except (tiles_link.LinkError, OSError) as e:
        print(f'map-current: {e}', file=sys.stderr)
        return 1
    print('\n'.join(table(args.map)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
