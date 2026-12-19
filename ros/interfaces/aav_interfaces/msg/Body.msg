# One thing in the shared peer-to-peer world: a car, a person, a cone, a drone.
# docs/designs/2026-12-14_p2p-world.md, section 1. One owner (a peer) moves it; everyone
# else only reads it. Part of WorldBodies (/world/bodies, domain 101) and Bodies
# (/world/virtual/bodies, a car's own domain).

uint8 CAR = 0
uint8 PERSON = 1
uint8 CYCLIST = 2
uint8 CONE = 3
uint8 DRONE = 4
uint8 OTHER = 5

uint8 BOX = 0
uint8 CYLINDER = 1

string id                       # unique in the world: '<peer>/<body>', e.g. 'ben-mbp/twin-1/car'
uint8 kind                      # CAR .. OTHER
uint8 shape                     # BOX or CYLINDER
geometry_msgs/Vector3 size      # m: length (x), width (y), height (z); a cylinder: diameter, -, height
geometry_msgs/Pose pose         # map frame, the body's base (the ground for cars and people)
geometry_msgs/Twist twist       # map frame: linear x, y, z (m/s); angular z (rad/s)
string colour                   # '#rrggbb', for screens
