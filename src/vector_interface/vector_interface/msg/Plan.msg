# The name of this plan
string name

# When this plan was created
builtin_interfaces/Time created

# When this plan was updated
builtin_interfaces/Time updated

# When this plan is expected to be started by the robot.
# If this time is set to 0, it will be always executed.
builtin_interfaces/Time expected_start_time

# The datum frame to be used when calculating cartesian poses
geographic_msgs/GeoPoint datum_frame

# The act
uint32 start_index
uint32 stop_index
PlanAction[] actions
