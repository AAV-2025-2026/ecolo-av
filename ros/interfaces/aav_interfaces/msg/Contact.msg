# One contact in Ravensim, when it starts: the virtual vehicle touched something
# (/vehicle/sim/contacts; RavenBody, 0.8: sim-core contact.rs). The same pair touching
# again within 1 s is the same contact. Only the tools read it (the courses' score):
# nothing in the stack is ever told.
#
#   WALL    the world (a wall, a kerb) or a fixed model: the vehicle stopped at it
#   PERSON  a person: the vehicle stopped, and so did the person - a hit
#   PUSHED  a light thing (a cone): it slid away; the vehicle drove on

uint8 WALL = 0
uint8 PERSON = 1
uint8 PUSHED = 2

std_msgs/Header header       # map frame, Ravensim's clock
string a                     # the vehicle: 'aav'
string b                     # what it touched: a placed model's name, or 'world'
uint8 kind                   # WALL, PERSON or PUSHED
geometry_msgs/Point where    # m, map: where they touched
float64 speed                # m/s: the vehicle's speed at the touch
float64 impulse              # N*s given to b (PUSHED); 0 for a wall or a person
