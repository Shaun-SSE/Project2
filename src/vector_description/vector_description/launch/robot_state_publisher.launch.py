from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # ---------------------------------- configs --------------------------------- #

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_mower = LaunchConfiguration('use_mower')
    use_lidar = LaunchConfiguration('use_lidar')
    use_gnss = LaunchConfiguration('use_gnss')
    use_sim_tf = LaunchConfiguration('use_sim_tf')
    mower_type = LaunchConfiguration('mower_type')
    robot_type = LaunchConfiguration('robot_type')

    pkg_dir = FindPackageShare('vector_description')
    urdf_config_path = PathJoinSubstitution(
        [pkg_dir, 'urdf', 'vector.urdf.xacro']
    )

    # ----------------------------- launch arguments ----------------------------- #

    use_sim_time_args = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time if true'
    )
    use_mower_args = DeclareLaunchArgument(
        'use_mower',
        default_value='true',
        description='Use vector mower implement if true'
    )
    use_lidar_args = DeclareLaunchArgument(
        'use_lidar',
        default_value='true',
        description='Use lidar sensor if true'
    )
    mower_type_args = DeclareLaunchArgument(
        'mower_type',
        default_value='VECB00RM48_2',
        description='Type of mower equipped (VECB00RM48_1 | VECB00RM48_2)'
    )
    robot_type_args = DeclareLaunchArgument(
        'robot_type',
        default_value='WD_4_2',
        description='Type of robot used (WD_2_0 | WD_4_2 | WD_4_4)'
    )
    use_gnss_args = DeclareLaunchArgument(
        'use_gnss',
        default_value='true',
        description='Use GNSS if true'
    )
    use_sim_tf_args = DeclareLaunchArgument(
        'use_sim_tf',
        default_value='false',
        description='Use simulation TF if true'
    )

    # ----------------------------------- nodes ---------------------------------- #

    robot_desc = Command(['xacro ', urdf_config_path,
                          ' use_mower:=', use_mower,
                          ' use_lidar:=', use_lidar,
                          ' robot_type:=', robot_type,
                          ' mower_type:=', mower_type,
                          ' use_gnss:=', use_gnss,
                          ' use_sim_tf:=', use_sim_tf])    
    robot_desc = ParameterValue(robot_desc, value_type=str)
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_desc
        }],
    )

    # --------------------------------- add nodes -------------------------------- #

    ld = LaunchDescription()

    ld.add_action(use_mower_args)
    ld.add_action(use_lidar_args)
    ld.add_action(robot_type_args)
    ld.add_action(mower_type_args)
    ld.add_action(use_gnss_args)
    ld.add_action(use_sim_tf_args)
    ld.add_action(use_sim_time_args)

    ld.add_action(robot_state_pub_node)

    return ld
