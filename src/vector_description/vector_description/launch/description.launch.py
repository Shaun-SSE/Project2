from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition, UnlessCondition

from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ---------------------------------- configs --------------------------------- #

    use_sim_time = True

    use_gui = LaunchConfiguration('use_gui')

    pkg_dir = FindPackageShare('vector_description')
    rsp_launch_path = PathJoinSubstitution([pkg_dir, 'launch', 'robot_state_publisher.launch.py'])
    rviz_config_path = PathJoinSubstitution([pkg_dir, 'rviz', 'description.rviz'])
    
    # ----------------------------- launch arguments ----------------------------- #

    use_gui_args = DeclareLaunchArgument(
        'use_gui',
        default_value='true',
    )

    # ----------------------------------- nodes ---------------------------------- #

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher',
        output='screen',
        condition=IfCondition(use_gui)
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        condition=UnlessCondition(use_gui)
    )

    rsp_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rsp_launch_path),
        launch_arguments={
            'use_sim_time': str(use_sim_time),
            'robot_type': str(LaunchConfiguration('robot_type')),
            'use_mower': str(LaunchConfiguration('use_mower')),
            'use_lidar': str(LaunchConfiguration('use_lidar')),
            'mower_type': str(LaunchConfiguration('mower_type')),
            'use_gnss': str(LaunchConfiguration('use_gnss'))
        }.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # --------------------------------- add nodes -------------------------------- #

    ld = LaunchDescription()

    ld.add_action(use_gui_args)

    ld.add_action(joint_state_publisher_node)
    ld.add_action(joint_state_publisher_gui_node)
    ld.add_action(rsp_node)
    ld.add_action(rviz_node)

    return ld

