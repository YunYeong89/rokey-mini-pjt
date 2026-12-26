"""Camera window with calibration and sending. dry_run:=false lets it reach the robot."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# With --symlink-install this is the source package, so calibration survives rebuilds.
DATA_DIR = str(Path(__file__).resolve().parent.parent / 'calibration')


def generate_launch_description():
    data_dir, robot = LaunchConfiguration('data_dir'), LaunchConfiguration('robot')
    map_name = ParameterValue(LaunchConfiguration('map_name'), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='true',
                              description='false creates the publishers to the robot'),
        DeclareLaunchArgument('send_enable', default_value='false',
                              description='true if the robot node runs with web:=true'),
        DeclareLaunchArgument('robot', default_value='/robot1'),
        DeclareLaunchArgument('map_name', default_value='my_map',
                              description='name of the map the robot localises on'),
        DeclareLaunchArgument('anchor', default_value='bottom',
                              description='car reference in its box: bottom or center'),
        DeclareLaunchArgument('data_dir', default_value=DATA_DIR),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('rc_tracking'), 'launch', 'external_detector.launch.py'])),
            launch_arguments={'show': 'false'}.items()),
        Node(package='rc_tracking', executable='external_point', output='screen',
             remappings=[('/tf', [robot, '/tf']), ('/tf_static', [robot, '/tf_static'])],
             parameters=[{'map_name': map_name, 'calibration_file': PathJoinSubstitution(
                 [data_dir, 'calibration.yaml'])}]),
        Node(package='rc_tracking', executable='camera_view', output='screen',
             on_exit=Shutdown(),
             remappings=[('/tf', [robot, '/tf']), ('/tf_static', [robot, '/tf_static'])],
             parameters=[{
                 'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                 'send_enable': ParameterValue(
                     LaunchConfiguration('send_enable'), value_type=bool),
                 'robot': ParameterValue(robot, value_type=str),
                 'map_name': map_name,
                 'anchor': ParameterValue(LaunchConfiguration('anchor'), value_type=str),
                 'data_dir': ParameterValue(data_dir, value_type=str),
             }]),
    ])
