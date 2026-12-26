"""External camera, car map position and web control. dry_run:=false lets it reach the robot."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# With --symlink-install this is the source package, so calibration survives rebuilds.
DATA_DIR = str(Path(__file__).resolve().parent.parent / 'calibration')


def generate_launch_description():
    data_dir = LaunchConfiguration('data_dir')
    robot = LaunchConfiguration('robot')
    share = FindPackageShare('rc_tracking')
    local = IfCondition(LaunchConfiguration('local'))
    map_name = ParameterValue(LaunchConfiguration('map_name'), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('detector', default_value='true',
                              description='false if external_detector is already running'),
        DeclareLaunchArgument('robot', default_value='/robot1'),
        DeclareLaunchArgument('map_name', default_value='my_map',
                              description='map in maps/ that the robot localises on'),
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='5000'),
        DeclareLaunchArgument('data_dir', default_value=DATA_DIR),
        DeclareLaunchArgument('local', default_value='false',
                              description='true to work without the robot: its discovery server '
                                          'is what lets even the nodes on this PC find each other'),
        UnsetEnvironmentVariable('ROS_DISCOVERY_SERVER', condition=local),
        UnsetEnvironmentVariable('ROS_SUPER_CLIENT', condition=local),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST', condition=local),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'external_detector.launch.py'])),
            launch_arguments={'show': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('detector'))),
        Node(package='rc_tracking', executable='external_point', output='screen',
             remappings=[('/tf', [robot, '/tf']), ('/tf_static', [robot, '/tf_static'])],
             parameters=[{'map_name': map_name, 'calibration_file': PathJoinSubstitution(
                 [data_dir, 'calibration.yaml'])}]),
        Node(package='rc_tracking', executable='web_control', output='screen',
             remappings=[('/tf', [robot, '/tf']), ('/tf_static', [robot, '/tf_static'])],
             parameters=[{
                 'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                 'robot': ParameterValue(robot, value_type=str),
                 'host': ParameterValue(LaunchConfiguration('host'), value_type=str),
                 'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                 'data_dir': ParameterValue(data_dir, value_type=str),
                 'map_name': map_name,
                 'map': PathJoinSubstitution(
                     [share, 'maps', [LaunchConfiguration('map_name'), '.yaml']]),
             }]),
    ])
