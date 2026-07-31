"""Start Foxglove bridge for fisheye camera bring-up."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    port = int(LaunchConfiguration('port').perform(context))
    topics = LaunchConfiguration('topics').perform(context)

    params = {
        'port': port,
        'address': '0.0.0.0',
        'tls': False,
        'send_buffer_limit': 10000000,
        'use_compression': False,
        'capabilities': ['clientPublish', 'parameters',
                         'parametersSubscribe', 'services',
                         'connectionGraph', 'assets'],
    }
    if topics and topics != '[]':
        params['topic_whitelist'] = [
            topic.strip() for topic in topics.strip('[]').split(',')
        ]

    return [Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        parameters=[params],
    )]


def generate_launch_description() -> LaunchDescription:
    default_topics = (
        '[/robot1/image_raw, /robot1/camera_info, /tf, /tf_static, /rosout]'
    )
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8765',
                              description='Foxglove WebSocket port'),
        DeclareLaunchArgument('topics', default_value=default_topics,
                              description='Topic whitelist; pass topics:=[] for all topics'),
        OpaqueFunction(function=_nodes),
    ])
