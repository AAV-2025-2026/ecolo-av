# One slot of a car and the part in it (docs/designs/2026-12-03_digital-twin.md, section 5).
# An entry of aav_interfaces/Parts, on /system/parts.
#
# A slot is one job with one part at a time (gps, follower, localization...); a part is
# the nodes that fill it (gps: real, world or off). A virtual car's parts keeper swaps a
# part while the car drives; the real car changes parts only by restarting.

uint8 LIVE=0       # the part runs (for a sensor: it has announced and sent)
uint8 SWAPPING=1   # the old part is stopping, or the new one starting
uint8 FAILED=2     # the swap didn't finish: the slot is empty until a person picks a part

string slot                          # 'gps'
string part                          # 'world': the part in it, or the one being started
uint8 source_kind                    # where its data comes from: a SensorSource value
                                     # (REAL, SIM...), as /system/source announced it
uint8 state                          # LIVE, SWAPPING or FAILED
string why                           # for SWAPPING and FAILED, in words: "no message
                                     # on /sensors/gps/fix in 10 s"
string swapped_by                    # who asked for the last swap ('web', a name); ''
                                     # for the part the car started with
builtin_interfaces/Time swapped_at   # when it was asked (0: the car started with it)
string[] allowed                     # the parts a swap may pick here: empty when this
                                     # slot isn't swapped while the car runs (the real
                                     # car, or a slot the keeper doesn't hold)
string component                     # a virtual sensor slot's component in one line
                                     # (docs/designs/2026-12-06_physics-and-sensor-parts.md,
                                     # step 1): 'imu_yahboom, imu_link, 200 Hz, seed 11';
                                     # '' for a slot without one (always on the real car)
