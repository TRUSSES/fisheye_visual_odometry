# fisheye_visual_odometry

Raspberry Pi CSI fisheye camera bring-up and ROS 2 image publisher.

## Current Hardware And OS

Tested hardware:

- Raspberry Pi running Ubuntu 22.04 Server
- CSI camera detected as `ov5647`
- Fisheye lens
- Raw V4L2 capture node: `/dev/video0`
- Sensor subdevice controls: `/dev/v4l-subdev0`
- Media controller: `/dev/media0`

Working raw mode:


Ubuntu 22.04's packaged `libcamera-tools` was too old on the Pi and `cam -l`
segfaulted. The current package bypasses `libcamera` and reads the Unicam raw
V4L2 stream directly.

## What The Node Publishes

With `robot_name:=robot1`:

```text
/robot1/image_raw        sensor_msgs/Image
/robot1/camera_info      sensor_msgs/CameraInfo
/robot1/set_camera_info  sensor_msgs/srv/SetCameraInfo
```

Default image encoding is `mono8`. The node reads 10-bit Bayer frames and
converts them to a grayscale image suitable for camera bring-up, bag recording,
and feature-tracking experiments.

Main files:

```text
fisheye_visual_odometry/csi_gb10_camera_node.py   ROS 2 camera node
fisheye_visual_odometry/v4l2_gb10.py              Minimal V4L2 mmap reader
launch/camera.launch.py                           Main camera launch
launch/foxglove.launch.py                         Foxglove bridge launch
launch/record_camera.launch.py                    Camera plus rosbag recording
config/csi_gb10_camera.yaml                       Default parameters
```

## Raspberry Pi CSI Setup Notes

The camera initially did not appear as `/dev/video0`. The fix was to remove old
legacy-camera settings and use the correct sensor overlay.

Useful diagnostics:

```bash
v4l2-ctl --list-devices
media-ctl -p -d /dev/media0 | head -120
sudo dmesg | grep -iE "camera|csi|unicam|imx|ov|v4l2" | tail -100
```

Expected working devices:

```text
unicam (platform:fe801000.csi):
        /dev/video0
        /dev/media0
```

Expected media topology includes:

```text
entity 1: ov5647 10-0036
device node name /dev/v4l-subdev0
entity 3: unicam-image
device node name /dev/video0
```

The working `/boot/firmware/config.txt` direction was:

```text
# Do not use the legacy camera stack for this path.
#start_x=1
camera_auto_detect=0

# Use only the overlay for the actual sensor.
dtoverlay=ov5647
```

Only one camera overlay should be enabled. For other Raspberry Pi camera
modules, the overlay may be `imx219`, `imx477`, or `imx708` instead of
`ov5647`.

## Raw Camera Verification

Before running ROS, this command verified raw streaming:

```bash
media-ctl -d /dev/media0 \
  --set-v4l2 '"ov5647 10-0036":0[fmt:SGBRG10_1X10/640x480 field:none]'

v4l2-ctl -d /dev/video0 \
  --set-fmt-video=width=640,height=480,pixelformat=GB10

v4l2-ctl -d /dev/video0 \
  --stream-mmap=4 \
  --stream-count=150 \
  --stream-to=/dev/null
```

That streamed around 60 FPS. The advertised 8-bit Bayer format did not stream,
so this package uses `GB10`.

## Sensor Controls

The exposure/gain controls are on `/dev/v4l-subdev0`, not `/dev/video0`.

List controls:

```bash
v4l2-ctl -d /dev/v4l-subdev0 --list-ctrls-menus
```

Observed controls:

```text
auto_exposure: 0 = Auto Mode, 1 = Manual Mode
exposure: min=4 max=500 default=500
gain_automatic: bool
analogue_gain: min=16 max=1023 default=32
vertical_blanking: min=24 max=32287
```

The camera is dark in the current room. Higher exposure brightens the image but
adds motion blur. Higher gain brightens the image but adds noise. For VO, short
exposure with more lighting is better than long exposure.

## Build On The Pi

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select fisheye_visual_odometry
source install/setup.bash
```

Required packages:

```bash
sudo apt update
sudo apt install -y \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  v4l-utils \
  ros-humble-camera-calibration \
  ros-humble-foxglove-bridge
```

## Launch The Camera

Default launch:

```bash
cd ~/ros2_ws
source install/setup.bash

ros2 launch fisheye_visual_odometry camera.launch.py \
  robot_name:=robot1 \
  exposure:=350 \
  analogue_gain:=256 \
  frame_rate:=30.0
```

The default uses:

```text
configure_media:=false
publish_encoding:=mono8
normalize:=true
normalize_sample_step:=8
```

`configure_media:=false` is intentional. On the tested Ubuntu/OV5647 setup, the
sensor already comes up in the working 640x480 mode, while `media-ctl` format
setup sometimes returns `Invalid argument` even though V4L2 capture works.

For the fastest possible publish path:

```bash
ros2 launch fisheye_visual_odometry camera.launch.py \
  robot_name:=robot1 \
  normalize:=false \
  exposure:=350 \
  analogue_gain:=256 \
  frame_rate:=30.0
```

For a brighter static calibration image:

```bash
ros2 launch fisheye_visual_odometry camera.launch.py \
  robot_name:=robot1 \
  exposure:=500 \
  analogue_gain:=256 \
  frame_rate:=30.0
```

For lower motion blur while moving, add light and use lower exposure:

```bash
ros2 launch fisheye_visual_odometry camera.launch.py \
  robot_name:=robot1 \
  exposure:=250 \
  analogue_gain:=384 \
  frame_rate:=30.0
```

## Check The Stream

```bash
ros2 topic hz /robot1/image_raw
ros2 topic hz /robot1/camera_info
ros2 topic echo /robot1/camera_info --once
```

View live images:

```bash
rqt_image_view /robot1/image_raw
```

Or start Foxglove:

```bash
ros2 launch fisheye_visual_odometry foxglove.launch.py
```

Connect to:

```text
ws://<PI_IP>:8765
```

## Record A Verification Bag

```bash
ros2 bag record -o fisheye_camera_verify \
  /robot1/image_raw \
  /robot1/camera_info \
  /rosout
```

Or:

```bash
ros2 launch fisheye_visual_odometry record_camera.launch.py \
  robot_name:=robot1 \
  bag_name:=fisheye_camera_verify
```

When transferring bags, copy the whole bag directory:

```text
fisheye_camera_verify/
  metadata.yaml
  fisheye_camera_verify_0.db3
```

Verify a copied bag:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 bag info fisheye_camera_verify
ros2 bag play fisheye_camera_verify --loop
```

Then view the replayed images:

```bash
rqt_image_view /robot1/image_raw
```

## Latest Bag Results

The copied test bag at `ros2_ws/fisheye_camera_verify` was valid:

```text
Duration: 10.66 s
/robot1/image_raw:   100 messages, 640x480 mono8, about 9.3 Hz
/robot1/camera_info: 100 messages, about 9.3 Hz
Header-to-bag latency: about 2 ms median
```

Frame extraction produced:

```text
ros2_ws/fisheye_camera_verify_frames_full/contact_sheet.png
```


## Fisheye Calibration

Run the camera node first. Then run calibration from a machine with a display
and access to the same ROS 2 network:

```bash
ros2 run camera_calibration cameracalibrator \
  --size 8x6 \
  --square 0.025 \
  --camera_name fisheye_cam \
  image:=/robot1/image_raw \
  camera:=/robot1
```

Use the actual checkerboard inner-corner count and square size. If the
calibration GUI exposes a camera model selector, choose the fisheye model before
saving. If the installed ROS calibrator cannot save a fisheye/equidistant model
cleanly, use Kalibr or an OpenCV fisheye calibration workflow and then convert
the result into a ROS `CameraInfo` YAML.

The node saves calibration through `/robot1/set_camera_info` to:

```text
~/.ros/camera_info/fisheye_camera.yaml
```

After calibration, relaunch the camera and verify:

```bash
ros2 topic echo /robot1/camera_info --once
```

`K` should no longer be all zeros and `D` should contain distortion
coefficients.

## Current Limitations

- This package publishes images only. It does not estimate pose yet.
- The OV5647 is an older, cheap rolling-shutter sensor.
- Low-light performance is poor without the Raspberry Pi ISP pipeline.
- Current bag rate was about 9.3 Hz, below the 20-30 Hz desired for VO.
- Monocular VO alone has scale ambiguity. For metric standalone tracking, add
  an IMU, stereo/depth, known ground-plane constraints, or periodic AprilTag
  global corrections.
