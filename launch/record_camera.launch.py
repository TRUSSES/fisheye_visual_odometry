"""Launch the fisheye camera and record a verification rosbag."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _actions(context):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    bag_name = LaunchConfiguration('bag_name').perform(context)

    camera_launch = os.path.join(
        get_package_share_directory('fisheye_visual_odometry'),
        'launch',
        'camera.launch.py',
    )

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch),
            launch_arguments={'robot_name': robot_name}.items(),
        ),
        ExecuteProcess(
            cmd=[
                'ros2',
                'bag',
                'record',
                '-o',
                bag_name,
                f'/{robot_name}/image_raw',
                f'/{robot_name}/camera_info',
                '/rosout',
            ],
            output='screen',
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='robot1',
                              description='ROS namespace for this sensor head'),
        DeclareLaunchArgument('bag_name', default_value='fisheye_camera_verify',
                              description='Output rosbag directory name'),
        OpaqueFunction(function=_actions),
    ])
