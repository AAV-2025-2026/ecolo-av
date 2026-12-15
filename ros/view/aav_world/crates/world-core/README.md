# world-core

## Overview

The world sim's logic, with no ROS and no Bevy, so `cargo test -p world-core` runs on any
laptop ([the design](../../../../../docs/designs/2026-12-03_digital-twin.md#6-the-world-sim)).

## Interface

| Module | Holds |
|---|---|
| `cars` | `Registry`: every car by domain, found only by its `/system/car` (`Announcement`); poses and parts from a domain with no car are dropped. The domain rule (`Kind::of_domain`: real 42, virtual 61-80), `Refusal`, a clash when two names share a domain, `Car::has_fake_part`. `hear_own_car`: a screen's own domain (`aav_web`'s), any domain and either kind off 42 and 61-80 (a test run's) |
| `colour` | `#e6194b` as RGB; grey when unreadable |
| `guard` | `plan(domain)`: what the world sim makes there (discovery, rosout, parameter services, publishers, subscriptions with QoS); `Plan::check` refuses anything written into the real car's domain. `Plan::watch_only(domain)` (`aav_web --domains`, the screens in the browser, step 2): no clients, no truth, nothing written anywhere (`Plan::writes`); each subscription held `When` its car is listed (`Always`), selected or attached (`Plan::held`). `parse_domains("42,61-80")` |
| `world` | the world domain (101) as watched: `WorldSeen`, every peer and its bodies, moved to now (at most 0.5 s), dropped after 2 s or on `leaving`; a body not its peer's left out. It places nothing (each car's `sim_bodies` does, `aav_peer`; `others` went 15 Dec, tag `save/world-others-placing`) |
| `pose` | `Track`: the last two poses, carried on along their arc to now, at most 1 s |

## Invariants

- No engine and no ROS.
- The real car's plan has no publishers, no service clients, rosout and parameter services
  off, and only best-effort subscriptions (a test). No car's plan writes anything any more
  (a test): no clients, no `/vehicle/sim/truth`. Only the world domain's plan publishes,
  and only `/world/peers`' note (kind WATCHER).

## Verification

```sh
cd ros/view/aav_world && cargo test -p world-core     # tools/test.sh runs it
```

The tests: a REAL_CAR plan has no publishers and only best-effort subscriptions; a pose
200 ms ahead on a 3 m/s arc is under 0.5 m off (under 1 cm: the arc is carried on); a
car is found only by its `/system/car`.
