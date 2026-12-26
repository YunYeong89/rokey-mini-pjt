"""Stage 1, detection only: external USB camera and YOLO. Sends nothing to the robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CAMERA = '/dev/v4l/by-id/usb-Jieli_Technology_USB_Composite_Device-video-index0'
WEIGHTS = PathJoinSubstitution([
    FindPackageShare('rc_tracking'), 'models', 'yolov8l_best.pt'])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('source', default_value=CAMERA),
        DeclareLaunchArgument('weights', default_value=WEIGHTS),
        DeclareLaunchArgument('conf', default_value='0.5'),
        DeclareLaunchArgument('show', default_value='true', description='detection window'),
        Node(package='rc_tracking', executable='yolo_detector', name='external_detector',
             output='screen', parameters=[{
                 'source': ParameterValue(LaunchConfiguration('source'), value_type=str),
                 'weights': ParameterValue(LaunchConfiguration('weights'), value_type=str),
                 'conf': ParameterValue(LaunchConfiguration('conf'), value_type=float),
                 'show': ParameterValue(LaunchConfiguration('show'), value_type=bool),
             }]),
    ])
