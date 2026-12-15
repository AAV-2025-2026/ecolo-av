# The other peers' bodies, as one car's world link accepted them and moved them to now
# (/world/virtual/bodies, the car's own domain, 10 Hz). docs/designs/2026-12-14_p2p-world.md,
# section 2: the ONE place the outside world enters a car. Recorded in its bag.

std_msgs/Header header          # stamp: the car's own clock (sim time on a virtual car); frame_id map
Body[] bodies                   # each id starts with its peer
