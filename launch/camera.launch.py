"""Launch the Raspberry Pi CSI GB10 fisheye camera publisher."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.lower() in ('1', 'true', 'yes', 'on')


def _nodes(context):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    frame_id = LaunchConfiguration('frame_id').perform(context)
    if not frame_id:
        frame_id = f'{robot_name}/camera_optical_link'

    return [Node(
        package='fisheye_visual_odometry',
        executable='csi_gb10_camera',
        name='csi_gb10_camera',
        namespace=robot_name,
        output='screen',
        parameters=[{
            'device': LaunchConfiguration('device').perform(context),
            'subdev': LaunchConfiguration('subdev').perform(context),
            'media_device': LaunchConfiguration('media_device').perform(context),
            'sensor_entity': LaunchConfiguration('sensor_entity').perform(context),
            'sensor_mbus_format': LaunchConfiguration('sensor_mbus_format').perform(context),
            'configure_media': _as_bool(LaunchConfiguration('configure_media').perform(context)),
            'width': int(LaunchConfiguration('width').perform(context)),
            'height': int(LaunchConfiguration('height').perform(context)),
            'frame_rate': float(LaunchConfiguration('frame_rate').perform(context)),
            'frame_id': frame_id,
            'camera_name': LaunchConfiguration('camera_name').perform(context),
            'camera_info_url': LaunchConfiguration('camera_info_url').perform(context),
            'publish_encoding': LaunchConfiguration('publish_encoding').perform(context),
            'normalize': _as_bool(LaunchConfiguration('normalize').perform(context)),
            'normalize_low_percentile': float(
                LaunchConfiguration('normalize_low_percentile').perform(context)
            ),
            'normalize_high_percentile': float(
                LaunchConfiguration('normalize_high_percentile').perform(context)
            ),
            'normalize_sample_step': int(
                LaunchConfiguration('normalize_sample_step').perform(context)
            ),
            'manual_exposure': _as_bool(
                LaunchConfiguration('manual_exposure').perform(context)
            ),
            'vertical_blanking': int(
                LaunchConfiguration('vertical_blanking').perform(context)
            ),
            'exposure': int(LaunchConfiguration('exposure').perform(context)),
            'analogue_gain': int(
                LaunchConfiguration('analogue_gain').perform(context)
            ),
            'set_controls_on_start': _as_bool(
                LaunchConfiguration('set_controls_on_start').perform(context)
            ),
        }],
    )]


def generate_launch_description() -> LaunchDescription:
    default_camera_info = 'file://' + os.path.join(
        os.path.expanduser('~'), '.ros', 'camera_info', 'fisheye_camera.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='robot1',
                              description='ROS namespace for this sensor head'),
        DeclareLaunchArgument('device', default_value='/dev/video0',
                              description='Unicam V4L2 capture node'),
        DeclareLaunchArgument('subdev', default_value='/dev/v4l-subdev0',
                              description='Sensor subdevice for exposure/gain controls'),
        DeclareLaunchArgument('media_device', default_value='/dev/media0',
                              description='Media controller device for the CSI graph'),
        DeclareLaunchArgument('sensor_entity', default_value='ov5647 10-0036',
                              description='Media-controller sensor entity name'),
        DeclareLaunchArgument('sensor_mbus_format', default_value='SGBRG10_1X10',
                              description='Sensor media-bus format'),
        DeclareLaunchArgument('configure_media', default_value='false',
                              description='Set the media-controller sensor format on launch'),
        DeclareLaunchArgument('width', default_value='640',
                              description='Image width'),
        DeclareLaunchArgument('height', default_value='480',
                              description='Image height'),
        DeclareLaunchArgument('frame_rate', default_value='30.0',
                              description='Published frame rate'),
        DeclareLaunchArgument('frame_id', default_value='',
                              description='Image frame id; defaults to <robot>/camera_optical_link'),
        DeclareLaunchArgument('camera_name', default_value='fisheye_cam',
                              description='Camera name written to calibration YAML'),
        DeclareLaunchArgument('camera_info_url', default_value=default_camera_info,
                              description='Camera calibration YAML URL'),
        DeclareLaunchArgument('publish_encoding', default_value='mono8',
                              description='mono8 for VO/calibration, or bgr8 for color preview'),
        DeclareLaunchArgument('normalize', default_value='true',
                              description='Contrast-stretch raw 10-bit frames before publishing'),
        DeclareLaunchArgument('normalize_low_percentile', default_value='1.0',
                              description='Lower percentile for contrast normalization'),
        DeclareLaunchArgument('normalize_high_percentile', default_value='99.5',
                              description='Upper percentile for contrast normalization'),
        DeclareLaunchArgument('normalize_sample_step', default_value='8',
                              description='Pixel stride for fast percentile normalization'),
        DeclareLaunchArgument('manual_exposure', default_value='true',
                              description='Use manual exposure/gain controls'),
        DeclareLaunchArgument('vertical_blanking', default_value='24',
                              description='Sensor vertical blanking control'),
        DeclareLaunchArgument('exposure', default_value='350',
                              description='Sensor exposure control'),
        DeclareLaunchArgument('analogue_gain', default_value='256',
                              description='Sensor analogue gain control'),
        DeclareLaunchArgument('set_controls_on_start', default_value='true',
                              description='Apply sensor controls on node startup'),
        OpaqueFunction(function=_nodes),
    ])
