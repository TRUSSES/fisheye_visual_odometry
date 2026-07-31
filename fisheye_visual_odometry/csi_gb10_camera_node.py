#!/usr/bin/env python3
"""ROS 2 camera publisher for Raspberry Pi OV5647/Unicam GB10 streams."""

from __future__ import annotations

import os
import subprocess
import threading
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs.srv import SetCameraInfo

from .v4l2_gb10 import GB10MmapCamera


def _path_from_url(url: str) -> str:
    if url.startswith('file://'):
        return url[len('file://'):]
    return url


class CsiGb10CameraNode(Node):
    """Publish a raw Raspberry Pi CSI GB10 stream as mono8 or bgr8 images."""

    def __init__(self) -> None:
        super().__init__('csi_gb10_camera')

        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('subdev', '/dev/v4l-subdev0')
        self.declare_parameter('media_device', '/dev/media0')
        self.declare_parameter('sensor_entity', 'ov5647 10-0036')
        self.declare_parameter('sensor_mbus_format', 'SGBRG10_1X10')
        self.declare_parameter('configure_media', False)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('frame_rate', 30.0)
        self.declare_parameter('frame_id', 'camera_optical_link')
        self.declare_parameter('camera_name', 'fisheye_cam')
        self.declare_parameter('camera_info_url', '')
        self.declare_parameter('publish_encoding', 'mono8')
        self.declare_parameter('normalize', True)
        self.declare_parameter('normalize_low_percentile', 1.0)
        self.declare_parameter('normalize_high_percentile', 99.5)
        self.declare_parameter('normalize_sample_step', 8)
        self.declare_parameter('manual_exposure', True)
        self.declare_parameter('vertical_blanking', 24)
        self.declare_parameter('exposure', 350)
        self.declare_parameter('analogue_gain', 256)
        self.declare_parameter('set_controls_on_start', True)

        self.device = str(self.get_parameter('device').value)
        self.subdev = str(self.get_parameter('subdev').value)
        self.media_device = str(self.get_parameter('media_device').value)
        self.sensor_entity = str(self.get_parameter('sensor_entity').value)
        self.sensor_mbus_format = str(
            self.get_parameter('sensor_mbus_format').value
        )
        self.configure_media = bool(self.get_parameter('configure_media').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.frame_rate = float(self.get_parameter('frame_rate').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.camera_name = str(self.get_parameter('camera_name').value)
        self.camera_info_url = str(self.get_parameter('camera_info_url').value)
        self.publish_encoding = str(self.get_parameter('publish_encoding').value)
        self.normalize = bool(self.get_parameter('normalize').value)
        self.normalize_low = float(
            self.get_parameter('normalize_low_percentile').value
        )
        self.normalize_high = float(
            self.get_parameter('normalize_high_percentile').value
        )
        self.normalize_sample_step = max(
            1, int(self.get_parameter('normalize_sample_step').value)
        )
        self.manual_exposure = bool(self.get_parameter('manual_exposure').value)
        self.vertical_blanking = int(self.get_parameter('vertical_blanking').value)
        self.exposure = int(self.get_parameter('exposure').value)
        self.analogue_gain = int(self.get_parameter('analogue_gain').value)
        self.set_controls_on_start = bool(
            self.get_parameter('set_controls_on_start').value
        )

        if self.publish_encoding not in ('mono8', 'bgr8'):
            self.get_logger().warn(
                "publish_encoding must be 'mono8' or 'bgr8'; using mono8."
            )
            self.publish_encoding = 'mono8'

        self.image_pub = self.create_publisher(
            Image, 'image_raw', qos_profile_sensor_data
        )
        self.info_pub = self.create_publisher(
            CameraInfo, 'camera_info', qos_profile_sensor_data
        )
        self.create_service(SetCameraInfo, 'set_camera_info', self._set_camera_info)

        self.camera_info = self._load_camera_info(self.camera_info_url)
        self.stop_event = threading.Event()
        self.capture_thread: Optional[threading.Thread] = None
        self.camera: Optional[GB10MmapCamera] = None

        if self.configure_media:
            self._configure_media_format()
        if self.set_controls_on_start:
            self._set_sensor_controls()

        self.capture_thread = threading.Thread(
            target=self._capture_loop,
            name='csi_gb10_capture',
            daemon=True,
        )
        self.capture_thread.start()

        self.get_logger().info(
            f'Publishing {self.device} GB10 {self.width}x{self.height} '
            f'as {self.publish_encoding} at {self.frame_rate:.1f} Hz'
        )

    def destroy_node(self) -> bool:
        self.stop_event.set()
        if self.capture_thread is not None:
            self.capture_thread.join(timeout=2.0)
        if self.camera is not None:
            self.camera.close()
        return super().destroy_node()

    def _run_control_command(self, args: list[str], warn_on_fail: bool = True) -> bool:
        try:
            result = subprocess.run(args, check=False, capture_output=True, text=True)
        except FileNotFoundError:
            if warn_on_fail:
                self.get_logger().warn(f'Command not found: {args[0]}')
            return False

        if result.returncode != 0:
            if warn_on_fail:
                detail = (result.stderr or result.stdout).strip()
                self.get_logger().warn(f'Command failed: {" ".join(args)} {detail}')
            return False

        return True

    def _configure_media_format(self) -> None:
        fmt = (
            f'"{self.sensor_entity}":0'
            f'[fmt:{self.sensor_mbus_format}/{self.width}x{self.height} field:none]'
        )
        ok = self._run_control_command([
            'media-ctl',
            '-d',
            self.media_device,
            '--set-v4l2',
            fmt,
        ], warn_on_fail=False)
        if not ok:
            self.get_logger().warn(
                'media-ctl format setup failed; continuing because the V4L2 '
                'capture node may already be configured. Use configure_media:=false '
                'to suppress this step.'
            )

    def _set_sensor_controls(self) -> None:
        controls = [
            f'auto_exposure={1 if self.manual_exposure else 0}',
            f'gain_automatic={0 if self.manual_exposure else 1}',
            f'vertical_blanking={self.vertical_blanking}',
            f'exposure={self.exposure}',
            f'analogue_gain={self.analogue_gain}',
        ]

        for control in controls:
            self._run_control_command([
                'v4l2-ctl',
                '-d',
                self.subdev,
                f'--set-ctrl={control}',
            ])

    def _load_camera_info(self, url: str) -> CameraInfo:
        info = CameraInfo()
        info.width = self.width
        info.height = self.height
        info.distortion_model = 'equidistant'
        info.r = [1.0, 0.0, 0.0,
                  0.0, 1.0, 0.0,
                  0.0, 0.0, 1.0]

        path = _path_from_url(url)
        if not path:
            return info
        path = os.path.expanduser(path)
        if not os.path.isfile(path):
            self.get_logger().warn(f'Camera info file not found yet: {path}')
            return info

        try:
            with open(path, 'r', encoding='utf-8') as fh:
                data = yaml.safe_load(fh) or {}
        except OSError as exc:
            self.get_logger().warn(f'Could not read camera info {path}: {exc}')
            return info

        info.width = int(data.get('image_width', self.width))
        info.height = int(data.get('image_height', self.height))
        info.distortion_model = str(data.get('distortion_model', 'equidistant'))
        info.d = list(data.get('distortion_coefficients', {}).get('data', []))
        info.k = list(data.get('camera_matrix', {}).get('data', [0.0] * 9))
        info.r = list(data.get('rectification_matrix', {}).get('data', info.r))
        info.p = list(data.get('projection_matrix', {}).get('data', [0.0] * 12))
        self.get_logger().info(f'Loaded camera info from {path}')
        return info

    def _set_camera_info(
        self,
        request: SetCameraInfo.Request,
        response: SetCameraInfo.Response,
    ) -> SetCameraInfo.Response:
        self.camera_info = request.camera_info

        path = _path_from_url(self.camera_info_url)
        if not path:
            response.success = False
            response.status_message = 'camera_info_url is empty; not saving.'
            return response

        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        data = {
            'image_width': int(request.camera_info.width),
            'image_height': int(request.camera_info.height),
            'camera_name': self.camera_name,
            'camera_matrix': {
                'rows': 3,
                'cols': 3,
                'data': list(request.camera_info.k),
            },
            'distortion_model': request.camera_info.distortion_model,
            'distortion_coefficients': {
                'rows': 1,
                'cols': len(request.camera_info.d),
                'data': list(request.camera_info.d),
            },
            'rectification_matrix': {
                'rows': 3,
                'cols': 3,
                'data': list(request.camera_info.r),
            },
            'projection_matrix': {
                'rows': 3,
                'cols': 4,
                'data': list(request.camera_info.p),
            },
        }

        try:
            with open(path, 'w', encoding='utf-8') as fh:
                yaml.safe_dump(data, fh, sort_keys=False)
        except OSError as exc:
            response.success = False
            response.status_message = f'Failed to save camera info: {exc}'
            return response

        response.success = True
        response.status_message = f'Saved camera info to {path}'
        self.get_logger().info(response.status_message)
        return response

    def _capture_loop(self) -> None:
        try:
            self.camera = GB10MmapCamera(self.device, self.width, self.height)
            self.camera.open()
        except Exception as exc:
            self.get_logger().error(f'Failed to open GB10 camera: {exc}')
            return

        period = 1.0 / self.frame_rate if self.frame_rate > 0 else 0.0
        next_publish = time.monotonic()

        while not self.stop_event.is_set() and rclpy.ok():
            try:
                sequence, frame = self.camera.read()
            except Exception as exc:
                self.get_logger().error(f'Camera read failed: {exc}')
                break

            now_mono = time.monotonic()
            if period > 0.0 and now_mono < next_publish:
                continue
            if period > 0.0:
                next_publish += period
                if next_publish < now_mono:
                    next_publish = now_mono + period

            try:
                image = self._convert_frame(frame)
            except Exception as exc:
                self.get_logger().error(f'Frame conversion failed: {exc}')
                break

            if self.stop_event.is_set() or not rclpy.ok():
                break

            stamp = self.get_clock().now().to_msg()
            image.header.stamp = stamp
            image.header.frame_id = self.frame_id

            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = self.frame_id
            info.width = self.camera_info.width or self.width
            info.height = self.camera_info.height or self.height
            info.distortion_model = self.camera_info.distortion_model
            info.d = list(self.camera_info.d)
            info.k = list(self.camera_info.k)
            info.r = list(self.camera_info.r)
            info.p = list(self.camera_info.p)

            try:
                self.image_pub.publish(image)
                self.info_pub.publish(info)
            except Exception as exc:
                if self.stop_event.is_set() or not rclpy.ok():
                    break
                self.get_logger().error(f'Failed to publish camera frame: {exc}')
                break

            if sequence % 300 == 0:
                self.get_logger().debug(f'Published camera frame seq={sequence}')

    def _convert_frame(self, frame: bytes) -> Image:
        raw = np.frombuffer(frame, dtype=np.uint16, count=self.width * self.height)
        raw = raw.reshape(self.height, self.width) & 0x03FF

        if self.normalize:
            sample = raw[::self.normalize_sample_step, ::self.normalize_sample_step]
            lo, hi = np.percentile(
                sample, (self.normalize_low, self.normalize_high)
            )
            mono = np.clip((raw - lo) * 255.0 / max(1.0, hi - lo), 0, 255)
            mono8 = mono.astype(np.uint8)
        else:
            mono8 = np.clip(raw >> 2, 0, 255).astype(np.uint8)

        msg = Image()
        msg.height = self.height
        msg.width = self.width
        msg.is_bigendian = 0

        if self.publish_encoding == 'bgr8':
            bgr = cv2.cvtColor(mono8, cv2.COLOR_BayerGB2BGR)
            msg.encoding = 'bgr8'
            msg.step = self.width * 3
            msg.data = bgr.tobytes()
        else:
            msg.encoding = 'mono8'
            msg.step = self.width
            msg.data = mono8.tobytes()

        return msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CsiGb10CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
