import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    share_dir = get_package_share_directory('lio_sam')
    parameter_file = os.path.join(share_dir, 'config', 'params.yaml')
    bag_path = '/tmp/converted_bag'
    qos_override_path = '/tmp/qos_override.yaml'

    return LaunchDescription([
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments='0.0 0.0 0.0 0.0 0.0 0.0 map odom'.split(' '),
            output='screen'
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments='0.0 0.0 0.0 0.0 0.0 0.0 base_link livox_frame'.split(' '),
            output='screen'
        ),
        Node(
            package='lio_sam',
            executable='lio_sam_imuPreintegration',
            name='lio_sam_imuPreintegration',
            parameters=[parameter_file],
            output='screen'
        ),
        Node(
            package='lio_sam',
            executable='lio_sam_imageProjection',
            name='lio_sam_imageProjection',
            parameters=[parameter_file],
            output='screen'
        ),
        Node(
            package='lio_sam',
            executable='lio_sam_featureExtraction',
            name='lio_sam_featureExtraction',
            parameters=[parameter_file],
            output='screen'
        ),
        Node(
            package='lio_sam',
            executable='lio_sam_mapOptimization',
            name='lio_sam_mapOptimization',
            parameters=[parameter_file],
            output='screen'
        ),
        # Record estimated and ground truth trajectories (delay 10s for nodes to initialize)
        TimerAction(period=10.0, actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'bag', 'record',
                    '--topics',
                    '/lio_sam/mapping/odometry',
                    '/fixposition/odometry_enu',
                    '--storage', 'sqlite3', '-o', '/tmp/trajectory_out',
                ],
                output='screen'
            ),
        ]),
        # Play back the dataset at 1x speed (delay 12s for recorder to start first)
        TimerAction(period=12.0, actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'bag', 'play', bag_path,
                    '--rate', '1.0',
                    '--qos-profile-overrides-path', qos_override_path,
                ],
                output='screen'
            ),
        ]),
    ])
