# Task id
int64 task_id

# The path the robot should follow
geographic_msgs/GeoPose[] path

# Which controller the robot should use
uint8 CONTROLLER_GPS = 1
uint8 CONTROLLER_GPS_UNDER_SOLAR_PANEL = 2
uint8 CONTROLLER_SOLAR_PANEL_POLE_FOLLOWER = 3
uint8 CONTROLLER_GPS_CORNERS = 4
uint8 CONTROLLER_DOCKING = 5
uint8 CONTROLLER_UNDOCKING = 6
uint8 CONTROLLER_REVERSE = 7
uint8 controller

# The required state for the mower [ true=on, false=off ]
bool mower_enabled

# Requried hitch height [float value between 0 and 1 however the hitch controller will cap it at the motor's min and max]
float32 hitch_height

# Desired distances to the poles (for pole following only) [in meters, NaN means disabled]
float32 driveline_pole_offset_left
float32 driveline_pole_offset_right