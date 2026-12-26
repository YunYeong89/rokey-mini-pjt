"""Start the TurtleBot 4 Nav2 stack with the RC tracking limits."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='/robot1'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('turtlebot4_navigation'), 'launch', 'nav2.launch.py'])),
            launch_arguments={
                'namespace': LaunchConfiguration('namespace'),
                'params_file': PathJoinSubstitution([
                    FindPackageShare('rc_tracking'), 'config', 'nav2_rc.yaml']),
            }.items(),
        ),
    ])
