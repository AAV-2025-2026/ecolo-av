# One peer's bodies, all of them (/world/bodies on the world domain 101, 20 Hz per peer,
# best-effort). docs/designs/2026-12-14_p2p-world.md, section 1 (DQ9: one message per peer).
# Every body's id starts with peer + '/'; any other is refused.

builtin_interfaces/Time stamp   # the WALL clock (UTC): when these poses were true
string peer                     # '<computer>/<name>', e.g. 'orin/real', 'ben-mbp/twin-1'
uint32 boot                     # random at start: a restart is a new boot
uint32 seq
string map_id                   # 'campus@3f9a1c2e': the map's name @ the first 8 hex of its sha256
Body[] bodies
