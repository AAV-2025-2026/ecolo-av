# Who a peer is (/world/peers on the world domain 101: on start, then every 2 s; reliable,
# transient local). docs/designs/2026-12-14_p2p-world.md, sections 1 and 2.
# The ping lists are the clock check, both ways: the last PeerInfo stamp this peer heard
# from each other peer, and when it heard it (its own clock). From them each pair works out
# a round trip and an offset, as NTP does: warn at 50 ms, refuse at 250 ms.

uint8 REAL_CAR = 0
uint8 VIRTUAL_CAR = 1
uint8 CROWD = 2
uint8 DRONE = 3
uint8 WATCHER = 4
uint8 OTHER = 5

builtin_interfaces/Time stamp   # the wall clock, when sent
string peer
uint32 boot
uint8 kind                      # REAL_CAR .. OTHER
string map_id
float64 datum_lat               # the map's datum: must be the same as ours, or refused
float64 datum_lon
string physics                  # 'world' (the real car), 'ravensim', 'walker', ...
uint8 contract                  # 1: this message and WorldBodies as they are
bool slow                       # a virtual car that can't keep real time
bool leaving                    # sent once on a clean stop
string[] ping_peer              # each peer heard,
builtin_interfaces/Time[] ping_sent   # the stamp of its last PeerInfo,
builtin_interfaces/Time[] ping_heard  # and when we heard it (our clock)
