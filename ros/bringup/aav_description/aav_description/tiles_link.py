"""
The campus tiles' folders and the link every reader opens (the map joiner, §6). No ROS.

```text
 maps/campus/
 ├── chunks -> chunks-7      the link: what every reader opens (sim, NDT, costmap, things...)
 ├── chunks-0/               the tiles before the first join (the OpenStreetMap guess)
 ├── chunks-6/  approval.yaml
 └── chunks-7/  approval.yaml   the newest approved; a join or a lane save writes chunks-8/
```

Rules:

- a writer (`tile-join`, the editor's lane save) never writes over a folder: it makes
  `chunks-<n+1>/`, so undo is pointing the link back;
- only Approve (the editor) or `map-current` moves the link, and only to an approved
  folder: no reader opens a folder nobody checked;
- the first time, the real `chunks/` moves to `chunks-0/` (approved: it was in use) and
  the link is made: one shape from then on;
- readers resolve the link **once** at start-up and keep the real folder, so a link
  moved mid-run never mixes two folders;
- the linked folder is never pruned or removed.

The map editor's Rust (`map-tiles` `link.rs`) keeps the same rules.
"""

from datetime import datetime, timezone
import os
from pathlib import Path
import re
import shutil

import yaml

LINK = 'chunks'
FIRST = 'chunks-0'
APPROVAL = 'approval.yaml'
EDITS = 'edits.yaml'
MANIFEST = 'chunks.yaml'
NUMBERED = re.compile(r'^chunks-(\d+)$')
# Who approved chunks-0: nobody pressed Approve, it was the map in use.
IN_USE_BEFORE = 'in use before the map joiner (map-current)'


class LinkError(ValueError):
    """A folder or link that breaks the rules above; the message says what to do."""


def utc_now():
    """Return now as the joiner writes it: `2026-12-21T15:02Z`."""
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%MZ')


def number_of(name):
    """Return n for `chunks-<n>`, else None."""
    match = NUMBERED.match(name)
    return int(match[1]) if match else None


def folders(parent):
    """Return the `chunks-<n>` folders in `parent`, (n, path), lowest first."""
    parent = Path(parent)
    if not parent.is_dir():
        return []
    found = [(number_of(p.name), p) for p in parent.iterdir()
             if p.is_dir() and not p.is_symlink()]
    return sorted((n, p) for n, p in found if n is not None)


def is_link(parent):
    """Return True if `parent/chunks` is the link (not a real folder, not missing)."""
    return (Path(parent) / LINK).is_symlink()


def linked(parent):
    """
    Return the folder `parent/chunks` opens, resolved; None if there is none.

    A real `chunks/` (before the first join) is itself.
    """
    path = Path(parent) / LINK
    if not path.exists():
        return None
    return path.resolve()


def approval(folder):
    """Return a folder's `approval.yaml` as a dict, or None if it has none."""
    path = Path(folder) / APPROVAL
    if not path.is_file():
        return None
    data = yaml.safe_load(path.read_text()) or {}
    return data if isinstance(data, dict) else {}


def is_approved(folder):
    """Return True if a reader may open `folder` by default."""
    folder = Path(folder)
    if folder.name == LINK and not folder.is_symlink():
        return True  # the real folder before the first join: in use, as it always was
    return approval(folder) is not None


def manifest(folder):
    """Return a folder's `chunks.yaml` as a dict ({} if missing)."""
    path = Path(folder) / MANIFEST
    if not path.is_file():
        return {}
    return yaml.safe_load(path.read_text()) or {}


def made_from(folder):
    """
    Return the folder this one was made from (its name), or None.

    A lane save says so in `edits.yaml`; a join in its newest `joined:` record (neither
    writer copies the other's record). `chunks`, written before the first move, means
    `chunks-0`.
    """
    folder = Path(folder)
    source = None
    edits = folder / EDITS
    if edits.is_file():
        source = (yaml.safe_load(edits.read_text()) or {}).get('from')
    else:
        joined = manifest(folder).get('joined') or []
        if joined:
            source = joined[-1].get('from')
    return FIRST if source == LINK else source


def write_approval(folder, approved_by, at=None):
    """Write `approval.yaml` into `folder` (a new file: never over one)."""
    path = Path(folder) / APPROVAL
    if path.exists():
        raise LinkError(f'{folder}: approved already ({path})')
    if not str(approved_by).strip():
        raise LinkError('approved_by: who approves (a name)')
    record = {'approved_by': str(approved_by).strip(), 'at': at or utc_now()}
    path.write_text('# Approved: readers may open this folder (the map joiner, map-current).\n'
                    + yaml.safe_dump(record, sort_keys=False))
    return record


def adopt(parent):
    """
    Move a real `chunks/` to `chunks-0/` and make the link, once.

    chunks-0 gets an `approval.yaml` (it was the map in use). Returns True if it moved;
    False if the link is there already (or there is no `chunks` at all).
    """
    parent = Path(parent)
    path = parent / LINK
    if path.is_symlink() or not path.exists():
        return False
    if not path.is_dir():
        raise LinkError(f'{path}: not a folder')
    first = parent / FIRST
    if first.exists():
        raise LinkError(f'{first} is there already: move it away before the first join')
    path.rename(first)
    if approval(first) is None:
        write_approval(first, IN_USE_BEFORE)
    os.symlink(FIRST, path)
    return True


def point(parent, name):
    """
    Point the link at `parent/<name>` (a `chunks-<n>` folder with an `approval.yaml`).

    The link is swapped in one step (a new link renamed over it), so a reader starting
    now opens the old folder or the new one, never nothing.
    """
    parent = Path(parent)
    if number_of(name) is None:
        raise LinkError(f'{name}: not a chunks-<n> folder')
    target = parent / name
    if not target.is_dir() or target.is_symlink():
        raise LinkError(f'{target}: no such folder')
    if approval(target) is None:
        raise LinkError(f'{target}: not approved: check it in the map editor and press Approve')
    adopt(parent)
    fresh = parent / f'.{LINK}.new'
    if fresh.is_symlink() or fresh.exists():
        fresh.unlink()
    os.symlink(name, fresh)
    os.replace(fresh, parent / LINK)
    return target


def listing(parent):
    """Return one dict per `chunks-<n>` folder, lowest first: what `map-current` lists."""
    now = linked(parent)
    rows = []
    for n, path in folders(parent):
        approved = approval(path)
        areas = [j.get('area') for j in manifest(path).get('joined') or []]
        rows.append({
            'name': path.name, 'n': n, 'linked': now is not None and path.resolve() == now,
            'approved_by': (approved or {}).get('approved_by'),
            'approved_at': (approved or {}).get('at'),
            'from': made_from(path), 'areas': areas,
            'lanes_saved': (path / EDITS).is_file(),
        })
    return rows


def prune(parent, keep):
    """
    Remove all but the newest `keep` folders and the linked one; return the removed names.

    Files a kept folder shares (hard links) stay with it.
    """
    if keep < 1:
        raise LinkError('--prune: keep at least 1')
    now = linked(parent)
    every = folders(parent)
    newest = {p for _, p in every[-keep:]}
    removed = []
    for _, path in every:
        if path in newest or (now is not None and path.resolve() == now):
            continue
        shutil.rmtree(path)
        removed.append(path.name)
    return removed


def remove(parent, name):
    """Remove one folder; refused for the linked one."""
    target = Path(parent) / name
    if number_of(name) is None or not target.is_dir():
        raise LinkError(f'{target}: no such chunks-<n> folder')
    now = linked(parent)
    if now is not None and target.resolve() == now:
        raise LinkError(f'{target}: the link names it: point the link elsewhere first')
    shutil.rmtree(target)


def resolve_for_readers(path):
    """
    Return the real folder a launch passes to its readers: the link resolved once.

    Refused (LinkError) for a folder that is not approved: the link moved by hand to a
    join nobody checked, or a `chunks-<n>` named that has no `approval.yaml`. A real
    `chunks/` (before the first join) and any other folder (a drive's, a scene's) pass.
    """
    path = Path(path).expanduser()
    if not path.exists():
        return path
    real = path.resolve()
    if (path.name == LINK and path.is_symlink()) or number_of(real.name) is not None:
        if approval(real) is None:
            raise LinkError(
                f'{path} -> {real}: not approved. Check it in the map editor and press '
                f'Approve, or point the link back: pixi run map-current <an approved folder>')
    return real


def resolve_tiles_path(path, strict=True):
    """
    Return a tiles path for a reader, the link resolved once.

    The tiles folder, or a layer folder in it (`maps/campus/chunks/ndt`), as its real path.

    strict: refuse an unapproved `chunks-<n>` named by hand too (resolve_for_readers);
    not strict: refuse only the link pointing at an unapproved folder (the lane layer's
    own `chunks-1`, named by hand until its gate 2, passes).
    """
    path = Path(os.path.expanduser(str(path)))
    if (path / MANIFEST).is_file() or not (path.parent / MANIFEST).is_file():
        tiles, layer = path, None
    else:
        tiles, layer = path.parent, path.name
    if strict:
        real = resolve_for_readers(tiles)
    else:
        real = tiles.resolve() if tiles.exists() else tiles
        if tiles.name == LINK and tiles.is_symlink() and approval(real) is None:
            resolve_for_readers(tiles)   # raises, saying what to do
    return real / layer if layer else real


def next_folder(parent):
    """Return the next `chunks-<n+1>` beside the link (n the highest there; none: 1)."""
    numbers = [n for n, _ in folders(parent)]
    return Path(parent) / f'chunks-{max(numbers) + 1 if numbers else 1}'


def write_made_from(folder, source, what):
    """Write a writer's record into a new folder: `edits.yaml` with `from:` and what it did."""
    (Path(folder) / EDITS).write_text(
        '# What made this folder, and from which (aav_description.tiles_link).\n'
        + yaml.safe_dump({'from': source, 'edits': [what]}, sort_keys=False))
