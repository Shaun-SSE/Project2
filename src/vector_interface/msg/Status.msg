builtin_interfaces/Time stamp

# Safety circuit state
bool safety_ok
bool safety_remote_control_triggered
bool safety_estop_right_triggered
bool safety_estop_left_triggered
bool safety_front_bumper_triggered
bool safety_side_rear_bumpers_triggered

# Diagnostics status
uint8 OK = 0
uint8 WARN = 1
uint8 ERROR = 2
uint8 STALE = 3
uint8 diagnostics_level

# Robot state
uint8 DISABLED_STATE = 0
uint8 REMOTE_CONTROL_STATE = 1
uint8 AUTONOMOUS_STATE = 2
uint8 TELEOP_STATE = 3
uint8 robot_state

# Robot location (position and orientation)
geographic_msgs/GeoPose robot_pose

# Mission feedback
MissionFeedback mission_feedback

# Battery state
sensor_msgs/BatteryState battery_state

# Mower and hitch state
bool mower_enabled
float32 hitch_height
