# aav_peer: one world, many peers

Cars, crowds and watchers share where their bodies are. **Nobody sits in the middle.**
Design: [`docs/designs/2026-12-14_p2p-world.md`](../../../docs/designs/2026-12-14_p2p-world.md).

```text
 car A ── world_link ──┐                    ┌── world_link ── car B
                       ├── domain 101 ──────┤
 crowd (people, cones) ┘   /world/bodies    └── aav_world (only watches)
                           /world/peers
```

## The parts

| Part | Kind | What it does | Switch |
|---|---|---|---|
| `peer-core` | Rust crate, no ROS | bodies; the table (accept, refuse, move to now, hold, drop); the clock check; the map check; walkers and still bodies; virtual things | - |
| `world_link` | node | sends the car's own body to 101; pulls the others' into `/world/virtual/bodies` | `world_peer:=true` |
| `sim_bodies` | node | places those bodies in a virtual car's Ravensim | `world_peer:=true` (sim only) |
| `crowd` | node | walks people and stands cones from a course file's `people:` | `pixi run crowd <file>` |
| `virtual_things` | node | turns bodies into a scan, a list and markers that **only add caution** | `virtual_things:=true` |

Every switch is **off by default**. With them off, the car's graph is exactly as before.

## The rules for others' bodies

| Rule | Value |
|---|---|
| refused | another datum; our own peer; a clock off over 250 ms; not on the allow-list (real car); a second boot of a peer that still talks; a body whose id doesn't start with its peer |
| warned | another `chunks.yaml` hash; a clock off 50-250 ms |
| moved to now | constant speed and turn, at most 0.5 s ahead |
| held | 0.5-2 s old |
| dropped | over 2 s old, or `leaving` |
| limits | 200 bodies, nearest first, within 150 m |

## Test

```bash
cargo test -p peer-core          # the logic, no ROS (tools/test.sh runs it)
```
