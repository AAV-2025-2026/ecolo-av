# Each slot of this car and the part in it, on /system/parts, latched (reliable,
# transient local, depth 1), again on each change (docs/designs/2026-12-03_digital-twin.md,
# section 5). One publisher, never two: aav_parts' car_announcer, from the car file, when
# no parts keeper runs (keeper:=false, and always on the real car); parts_keeper when it
# runs (a virtual car, keeper:=true).

std_msgs/Header header
PartSlot[] slots    # in the car file's order
