# Who's who: one car (one stack in one ROS domain) says who it is (docs/designs/
# 2026-12-03_digital-twin.md, section 3). aav_parts' car_announcer publishes it on
# /system/car, latched (reliable, transient local, depth 1), when the launch is given a
# car file (car_file:=). The world sim and the launch's domain check read it.

uint8 REAL_CAR=0
uint8 VIRTUAL_CAR=1

std_msgs/Header header   # when the car started (its clock)
string name              # 'orin', 'mppi-1': from the car file
string colour            # '#e6194b': fixed per name in the car file
uint8 kind               # REAL_CAR (only on domain 42) or VIRTUAL_CAR (only on 61-80)
uint8 domain             # its ROS_DOMAIN_ID
string car_file          # the file it started from
