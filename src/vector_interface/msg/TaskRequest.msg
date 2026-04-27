# Task id
int64 task_id

# nav2_msgs/compute_and_track_route.goal
uint16 start_id
geometry_msgs/PoseStamped start
uint16 goal_id
geometry_msgs/PoseStamped goal
bool use_start # Whether to use the start field or find the start pose in TF
bool use_poses # Whether to use the poses or the IDs fields for request

# precomputed path
geometry_msgs/PoseStamped[] path

TaskAction action
