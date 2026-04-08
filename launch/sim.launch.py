from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    world_path = "/workspaces/robot-localisation/worlds/empty_lawn_test.sdf"

    return LaunchDescription([
        ExecuteProcess(
            cmd=["gz", "sim", "-r", world_path],
            output="screen"
        )
    ])
