# mav_ros_bridge

**MAVLink <-> ROS 2** bridge for the gimbal + camera payload (ROS 2 Humble).

The bridge runs on the payload, talks MAVLink over **UDP** to the payload app and exposes every
message as a ROS 2 topic. Conversion is 1-1: same field names, types and units as the MAVLink struct.
Commands go out on one topic, replies come back on another.

## Packages

| Package | Path | Runs on | Role |
|---|---|---|---|
| `mav_ros_bridge` | `apps/mav_ros_bridge/` | payload | The bridge: MAVLink (UDP) <-> ROS 2 topics |
| `mav_ros_bridge_conn` | `libs/mav_ros_bridge_conn/` | payload | MAVLink connection library used by the bridge |
| `mav_ros_bridge_msgs` | `libs/mav_ros_bridge_msgs/` | payload + PC | ROS message definitions |
| `payload_ros_interface` | `libs/payload_ros_interface/` | PC | C++ library with an GremsyPayloadSDK-like API (`PayloadRosInterface`) |
| `payload_control` | `payload_control/` | PC | Examples using `PayloadRosInterface` |

## Topics

All topics are under the namespace `/payload` (default). With another namespace (e.g. `namespace:=cam_front`) replace `/payload` with it.

### Data from payload

Subscribe to these topics in your application.

| Topic | Message | MAVLink | QoS |
|---|---|---|---|
| `/payload/device_ids` | [`libs/mav_ros_bridge_msgs/msg/DeviceIds.msg`](libs/mav_ros_bridge_msgs/msg/DeviceIds.msg) | - | `QoS(1).transient_local()` |
| `/payload/command/ack` | [`libs/mav_ros_bridge_msgs/msg/CommandAck.msg`](libs/mav_ros_bridge_msgs/msg/CommandAck.msg) | COMMAND_ACK (77) | `QoS(100)` |
| `/payload/gimbal/device_attitude_status` | [`libs/mav_ros_bridge_msgs/msg/GimbalDeviceAttitudeStatus.msg`](libs/mav_ros_bridge_msgs/msg/GimbalDeviceAttitudeStatus.msg) | GIMBAL_DEVICE_ATTITUDE_STATUS (285) | `QoS(10)` |
| `/payload/gimbal/mount_orientation` | [`libs/mav_ros_bridge_msgs/msg/MountOrientation.msg`](libs/mav_ros_bridge_msgs/msg/MountOrientation.msg) | MOUNT_ORIENTATION (265) | `QoS(10)` |
| `/payload/camera/information` | [`libs/mav_ros_bridge_msgs/msg/CameraInformation.msg`](libs/mav_ros_bridge_msgs/msg/CameraInformation.msg) | CAMERA_INFORMATION (259) | `QoS(1).transient_local()` |
| `/payload/camera/settings` | [`libs/mav_ros_bridge_msgs/msg/CameraSettings.msg`](libs/mav_ros_bridge_msgs/msg/CameraSettings.msg) | CAMERA_SETTINGS (260) | `QoS(1).transient_local()` |
| `/payload/camera/storage_information` | [`libs/mav_ros_bridge_msgs/msg/StorageInformation.msg`](libs/mav_ros_bridge_msgs/msg/StorageInformation.msg) | STORAGE_INFORMATION (261) | `QoS(4).transient_local()` |
| `/payload/camera/capture_status` | [`libs/mav_ros_bridge_msgs/msg/CameraCaptureStatus.msg`](libs/mav_ros_bridge_msgs/msg/CameraCaptureStatus.msg) | CAMERA_CAPTURE_STATUS (262) | `QoS(10)` |
| `/payload/camera/video_stream_information` | [`libs/mav_ros_bridge_msgs/msg/VideoStreamInformation.msg`](libs/mav_ros_bridge_msgs/msg/VideoStreamInformation.msg) | VIDEO_STREAM_INFORMATION (269) | `QoS(4).transient_local()` |
| `/payload/camera/fov_status` | [`libs/mav_ros_bridge_msgs/msg/CameraFovStatus.msg`](libs/mav_ros_bridge_msgs/msg/CameraFovStatus.msg) | CAMERA_FOV_STATUS (271) | `QoS(10)` |
| `/payload/param/value` | [`libs/mav_ros_bridge_msgs/msg/ParamValue.msg`](libs/mav_ros_bridge_msgs/msg/ParamValue.msg) | PARAM_VALUE (22) | `QoS(100)` |
| `/payload/param/ext_value` | [`libs/mav_ros_bridge_msgs/msg/ParamExtValue.msg`](libs/mav_ros_bridge_msgs/msg/ParamExtValue.msg) | PARAM_EXT_VALUE (322) | `QoS(100)` |
| `/payload/param/ext_ack` | [`libs/mav_ros_bridge_msgs/msg/ParamExtAck.msg`](libs/mav_ros_bridge_msgs/msg/ParamExtAck.msg) | PARAM_EXT_ACK (324) | `QoS(10)` |
| `/payload/status/statustext` | [`libs/mav_ros_bridge_msgs/msg/Statustext.msg`](libs/mav_ros_bridge_msgs/msg/Statustext.msg) | STATUSTEXT (253) | `QoS(50)` |
| `/payload/status/debug` | [`libs/mav_ros_bridge_msgs/msg/Debug.msg`](libs/mav_ros_bridge_msgs/msg/Debug.msg) | DEBUG (254) | `QoS(50)` |
| `/payload/status/component_information_basic` | [`libs/mav_ros_bridge_msgs/msg/ComponentInformationBasic.msg`](libs/mav_ros_bridge_msgs/msg/ComponentInformationBasic.msg) | COMPONENT_INFORMATION_BASIC (396) | `QoS(10).transient_local()` |
| `/payload/status/distance_sensor` | [`libs/mav_ros_bridge_msgs/msg/DistanceSensor.msg`](libs/mav_ros_bridge_msgs/msg/DistanceSensor.msg) | DISTANCE_SENSOR (132) | `QoS(10)` |
| `/payload/status/v2_extension` | [`libs/mav_ros_bridge_msgs/msg/V2Extension.msg`](libs/mav_ros_bridge_msgs/msg/V2Extension.msg) | V2_EXTENSION (248) | `QoS(50)` |

### Commands to payload

Publish on these topics in your application.

| Topic | Message | MAVLink | Reply on | QoS |
|---|---|---|---|---|
| `/payload/command/long` | [`libs/mav_ros_bridge_msgs/msg/CommandLong.msg`](libs/mav_ros_bridge_msgs/msg/CommandLong.msg) | COMMAND_LONG (76) | `command/ack` | `QoS(100)` |
| `/payload/gimbal/device_set_attitude` | [`libs/mav_ros_bridge_msgs/msg/GimbalDeviceSetAttitude.msg`](libs/mav_ros_bridge_msgs/msg/GimbalDeviceSetAttitude.msg) | GIMBAL_DEVICE_SET_ATTITUDE (284) | - | `QoS(10)` |
| `/payload/param/request_read` | [`libs/mav_ros_bridge_msgs/msg/ParamRequestRead.msg`](libs/mav_ros_bridge_msgs/msg/ParamRequestRead.msg) | PARAM_REQUEST_READ (20) | `param/value` | `QoS(10)` |
| `/payload/param/request_list` | [`libs/mav_ros_bridge_msgs/msg/ParamRequestList.msg`](libs/mav_ros_bridge_msgs/msg/ParamRequestList.msg) | PARAM_REQUEST_LIST (21) | `param/value` | `QoS(10)` |
| `/payload/param/set` | [`libs/mav_ros_bridge_msgs/msg/ParamSet.msg`](libs/mav_ros_bridge_msgs/msg/ParamSet.msg) | PARAM_SET (23) | `param/value` | `QoS(10)` |
| `/payload/param/ext_request_read` | [`libs/mav_ros_bridge_msgs/msg/ParamExtRequestRead.msg`](libs/mav_ros_bridge_msgs/msg/ParamExtRequestRead.msg) | PARAM_EXT_REQUEST_READ (320) | `param/ext_value` | `QoS(10)` |
| `/payload/param/ext_request_list` | [`libs/mav_ros_bridge_msgs/msg/ParamExtRequestList.msg`](libs/mav_ros_bridge_msgs/msg/ParamExtRequestList.msg) | PARAM_EXT_REQUEST_LIST (321) | `param/ext_value` | `QoS(10)` |
| `/payload/param/ext_set` | [`libs/mav_ros_bridge_msgs/msg/ParamExtSet.msg`](libs/mav_ros_bridge_msgs/msg/ParamExtSet.msg) | PARAM_EXT_SET (323) | `param/ext_ack` | `QoS(10)` |
| `/payload/position/global_position_int` | [`libs/mav_ros_bridge_msgs/msg/GlobalPositionInt.msg`](libs/mav_ros_bridge_msgs/msg/GlobalPositionInt.msg) | GLOBAL_POSITION_INT (33) | - | `QoS(10)` |
| `/payload/position/gps_raw_int` | [`libs/mav_ros_bridge_msgs/msg/GpsRawInt.msg`](libs/mav_ros_bridge_msgs/msg/GpsRawInt.msg) | GPS_RAW_INT (24) | - | `QoS(10)` |
| `/payload/system_time` | [`libs/mav_ros_bridge_msgs/msg/SystemTime.msg`](libs/mav_ros_bridge_msgs/msg/SystemTime.msg) | SYSTEM_TIME (2) | - | `QoS(10)` |

## Payload: build and run the bridge

### Requirements

- Ubuntu 22.04
- ROS 2 Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html (`ros-humble-ros-base` is enough)
- MAVLink C headers:

```bash
sudo apt install ros-humble-mavlink
```

### Prepare the workspace

```bash
mkdir -p ~/ros2_ws/src
cp -r mav_ros_bridge ~/ros2_ws/src/
```

### Build

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-up-to mav_ros_bridge
source install/setup.bash
```

Own MAVLink headers: `colcon build --packages-up-to mav_ros_bridge --cmake-args -DMAVLINK_INCLUDE_DIR=<dir containing common/mavlink.h>`

### Configure

Connection to the payload app: `mav_ros_bridge/apps/mav_ros_bridge/config/mav_ros_bridge.yaml`

```yaml
connection_url: "udp://:14570@127.0.0.1:14566"   # listen on :14570, send to the payload app at 127.0.0.1:14566
```

> **Note:** Gremsy payload uses **UDP only**. The code also supports serial (`serial:///dev/ttyUSB0:921600`),
> but it is not used on Gremsy product. Keep the default UDP setting.

### Run

> **Important:** `ROS_DOMAIN_ID` must be the **same** on the payload and on the PC.
> With different values, the PC sees no topic. Default (not set) = `0`.

```bash
export ROS_DOMAIN_ID=0
```

Default: namespace `/payload`, config `mav_ros_bridge.yaml` of the package.

```bash
ros2 launch mav_ros_bridge mav_ros_bridge.launch.py
```

Other namespace: all topics become `/<namespace>/...` (e.g. `/cam_front/command/long`).
Use it when several payloads are on the same ROS network: one namespace per payload.

```bash
ros2 launch mav_ros_bridge mav_ros_bridge.launch.py namespace:=cam_front
```

Other config file: use your own copy of `mav_ros_bridge.yaml` (e.g. another `connection_url`).

```bash
ros2 launch mav_ros_bridge mav_ros_bridge.launch.py config:=/path/to/my.yaml
```

The options can be combined: `namespace:=cam_front config:=/path/to/my.yaml`.

When the first message from the payload app arrives, `device_ids.payload_found` becomes `true`:

```bash
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /payload/device_ids
```

## PC: build and run payload_control

The PC does not need MAVLink or the bridge. It builds `payload_ros_interface` (library) and `payload_control` (examples).
PC and payload must be on the same network, with the same RMW (default: Fast DDS).

> **Important:** `ROS_DOMAIN_ID` must be the **same** on the PC and on the payload.
```bash
export ROS_DOMAIN_ID=0
```

### Requirements

- Ubuntu 22.04
- ROS 2 Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html (`ros-humble-desktop` or `ros-humble-ros-base`)
- OpenCV and GStreamer (needed by the `payload_control` examples, not by `payload_ros_interface`):

```bash
sudo apt install libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev
```

### Prepare the workspace

```bash
mkdir -p ~/ros2_ws/src
cp -r mav_ros_bridge ~/ros2_ws/src/
```

### Build

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-up-to payload_control
source install/setup.bash
```

### Check the connection

```bash
export ROS_DOMAIN_ID=0          # same value as on the payload
ros2 topic list | grep payload  # bridge topics must be visible
```

If no topic is listed: check `ROS_DOMAIN_ID` first, then that `ROS_LOCALHOST_ONLY` is not `1` on both machines, and that the firewall allows UDP (DDS discovery).

## Examples

Examples are in `mav_ros_bridge/payload_control/examples/` (one `.cpp` = one program).
The bridge must be running. `-h` prints the usage of an example.

```bash
# Capture an image with the EO camera
ros2 run payload_control camera_eo_capture_image

# Move the gimbal to pitch -30 deg, yaw 45 deg
ros2 run payload_control gimbal_move_angle -p -30 -y 45

# Set the EO stream bitrate to 4 Mbps
ros2 run payload_control payload_set_stream_bitrate -d 1 -b 4000000

# Usage of an example
ros2 run payload_control payload_set_stream_resolution -h

# Other namespace
ros2 run payload_control camera_eo_capture_image --ros-args -r __ns:=/cam_front
```

Without any code, from the command line (IDs from `device_ids`, e.g. camera 1/100):

```bash
ros2 topic echo /payload/command/ack &
ros2 topic pub --once /payload/command/long mav_ros_bridge_msgs/msg/CommandLong \
  "{target_system: 1, target_component: 100, command: 2000, param3: 1}"   # MAV_CMD_IMAGE_START_CAPTURE, 1 image
```