# maps/osm

Carleton's OpenStreetMap data, the one input everything on the campus is built from.
**Kept in git** (Ben, 19 Dec), unlike the rest of `maps/`: every checkout and worktree has
it, and each older copy stays in git's history.

| File | What | Made by |
|---|---|---|
| `carleton.osm` | the campus box round our datum: roads, buildings, lots, stop signs, trees | `pixi run get campus-osm` |
| `carleton-water.osm` | each water shape whole (the Rideau River, the Canal, Dow's Lake) | `pixi run get campus-osm --water` |

**Downloaded:** 19 Dec 2026 (`carleton.osm`), 5 Dec 2026 (`carleton-water.osm`).

## Why in git

On 19 Dec a worktree with no copy downloaded a fresh one over the only old one. The fresh
data had a new driveway that bends back on itself, which broke `pixi run campus` until
the lane tool learned to leave such a lane out. With the file in git, a build is the
same on every computer, and a new download shows up as a change to review.

## Updating

1. `pixi run get campus-osm` (and `--water` for the water).
2. `pixi run campus`, then the tests.
3. Commit the new files with the date above.

## Licence

© OpenStreetMap contributors. The data is under the
[Open Database License (ODbL)](https://opendatacommons.org/licenses/odbl/); see
<https://www.openstreetmap.org/copyright>. Credited in
[acknowledgements](../../docs/acknowledgements.md).
