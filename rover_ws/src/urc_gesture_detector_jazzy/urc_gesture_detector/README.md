# TAURUS gesture detector for ROS 2 Jazzy

Use an Intel RealSense with color and depth streams, such as a D435, D435i or D455, on Ubuntu 24.04. This package adapts the Space Bulls detector to ROS camera topics. It uses the original YOLO11n-pose weights, arm geometry, single-person track lock, hold timing and JSON intent format. Each event adds an estimate of the selected person's chest depth in metres.

## Install and launch

These commands assume the ROS 2 Jazzy apt repository is configured and you saved the ZIP in Downloads. Change the workspace path if your rover checkout lives elsewhere. The ZIP contains a single ROS package which goes directly under `src/`. [Jazzy Ubuntu setup](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

```bash
cd ~/TAURUS-ws/rover_ws
mkdir -p src
unzip ~/Downloads/urc_gesture_detector_jazzy.zip -d src
bash src/urc_gesture_detector/scripts/setup_jazzy.sh
source install/setup.bash
ros2 launch urc_gesture_detector realsense_gestures.launch.py
```

The installer downloads the RealSense ROS driver and SDK, ROS image libraries, the image viewer, CPU PyTorch 2.7.1, torchvision and the pinned Python packages in `requirements.txt`. It creates `~/.venvs/urc-gesture-jazzy` with the system Python and builds the package with that interpreter. Keep the venv in place. After the first build, source the workspace and run the launch command again to start a new session. The model is already in `models/`.

To use an existing CUDA-enabled PyTorch and matching torchvision, set `URC_GESTURE_VENV` to an absolute path to a system-Python Jazzy-compatible venv with access to the system site-packages. Then run `URC_USE_EXISTING_TORCH=1 bash src/urc_gesture_detector/scripts/setup_jazzy.sh`. Check `torch.cuda.is_available()` in that venv. Launch with `device:=0`. Jetson GPU use requires PyTorch and torchvision builds appropriate for the installed JetPack.

## See the feed and test a gesture

Connect the camera over USB 3. With the launch running, open a second terminal.

```bash
cd ~/TAURUS-ws/rover_ws
source install/setup.bash
ros2 run rqt_image_view rqt_image_view /urc/gesture/debug_image
```

The feed shows the pose, tracked people, selected box, hold progress and chest depth. In another sourced terminal, run `ros2 topic echo /urc/gesture_intent --field data`. Face the camera with both shoulders, elbows and wrists visible. Begin with both arms down for 0.4 seconds. Lower them again between movement commands. A held command emits once.

| Arm pose | JSON command | Hold |
| --- | --- | --- |
| One arm raised, opposite arm down | `FOLLOW` | 0.70 s |
| Both arms raised | `STAY` (label `STOP`) | 0.35 s, can interrupt |
| Both arms straight out sideways | `COME` | 0.70 s |
| One arm straight out sideways, opposite arm down | `FETCH` with `range_mode="long"` | 0.70 s |

The node automatically selects a lone tracked person. When multiple people are present at startup, a target is lost, or tracks overlap, use the ID shown in the feed or in `visible_ids` on the status topic. Wait for overlapping boxes to separate before selecting again.

```bash
ros2 topic echo /urc/gesture/status --once --field data
# Example: replace 3 with the intended operator's visible track ID
ros2 topic pub --once /urc/gesture/select_target std_msgs/msg/Int32 '{data: 3}'
```

Publish `-1` to clear the lock. With the default auto-select behavior, a lone track is then eligible again. Launch with `manual_target:=true` to require explicit ID selection.

## Camera and rover interfaces

| Direction | Default topic | Type and contents |
| --- | --- | --- |
| In | `/camera/camera/color/image_raw` | `sensor_msgs/msg/Image`, color for YOLO |
| In | `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image`, depth registered to the color pixels |
| In | `/urc/gesture/select_target` | `std_msgs/msg/Int32`, target track ID |
| Out | `/urc/gesture_intent` | `std_msgs/msg/String`, one JSON event per accepted hold |
| Out | `/urc/gesture/status` | `std_msgs/msg/String`, per-frame JSON including IDs, depth, raw label and rejection reason |
| Out | `/urc/gesture/debug_image` | `sensor_msgs/msg/Image`, annotated BGR image with status panel, generated when subscribed |

The launcher enables color, depth, frame synchronization and depth-to-color alignment. The node pairs images by capture timestamps (15 ms tolerance) using sensor-data QoS. Both images must have the same size and color optical frame ID. While inference runs, the node keeps the newest synchronized pair.

`target_depth_m` is the median positive, finite depth in a small upper-chest patch located from the tracked person's shoulders. `16UC1` input uses millimetres and `32FC1` uses metres. The value measures distance along the camera's optical axis. Holes, weak shoulders or an out-of-frame patch yield JSON `null`. An accepted visual gesture can still emit when that patch is invalid. If the depth **stream** drops out entirely, there are no new paired observations and no new intents. The rover controller decides what to do with each intent, including whether it needs a usable depth measurement.

Example event (the timing and ID values are illustrative):

```json
{"session_id":"a4e81b","sequence":1,"track_id":3,"source_time":1720000000.3,"target_depth_m":2.25,"camera_frame":"camera_color_optical_frame","command":"FETCH","label":"FETCH","source":"gesture","emitted_unix":1720000000.4,"range_mode":"long"}
```

## Existing camera, rosbag or long-range mode

If a RealSense node already owns the camera, or you are playing a rosbag containing synchronized color and aligned depth, start only the detector. Override the topics when the camera uses a custom namespace.

```bash
ros2 launch urc_gesture_detector realsense_gestures.launch.py start_camera:=false \
  color_topic:=/front_camera/color/image_raw \
  depth_topic:=/front_camera/aligned_depth_to_color/image_raw
```

The CPU default uses 640-pixel tracking. Set `long_range:=true` for the branch's 960-pixel tracking and a second 640-pixel pose pass on the selected target. This costs more inference time. The FETCH gesture works in both modes. A tilted mount can use `shoulder_frame:=true`. The original `max_gap_sec:=0.25` breaks a hold if processed frames are too far apart. Check the processed FPS before adjusting it. At least three observations are required to emit a command.

## If the feed is empty

```bash
source /opt/ros/jazzy/setup.bash
rs-enumerate-devices
ros2 topic list -t
ros2 topic hz /camera/camera/color/image_raw
# In another terminal
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
```

If the SDK sees the camera but the aligned topic is missing, check `ros2 param get /camera/camera align_depth.enable`. With an existing driver, enable both color and depth and set `enable_sync` and `align_depth.enable` to true at launch. Avoid using the unaligned `depth/image_rect_raw` topic for torso measurements.

If the SDK reports USB permission errors on bare-metal Ubuntu, install the device rules from the RealSense SDK and reconnect the camera. For an SDK installed from the ROS packages, check for existing device rules first (`/etc/udev/rules.d` and `/usr/lib/udev/rules.d`). When absent, the following installs the upstream rules for librealsense 2.59.1. [RealSense device rules](https://github.com/realsenseai/librealsense/blob/v2.59.1/config/99-realsense-libusb.rules)

```bash
curl -fL https://raw.githubusercontent.com/realsenseai/librealsense/v2.59.1/config/99-realsense-libusb.rules -o /tmp/99-realsense-libusb.rules
sudo install -m 0644 /tmp/99-realsense-libusb.rules /etc/udev/rules.d/99-realsense-libusb.rules
sudo udevadm control --reload-rules
# Unplug and reconnect the camera, then rerun rs-enumerate-devices.
```

## Verification and source

Built on Ubuntu 24.04 x86-64 with ROS 2 Jazzy. Tests cover the inherited pose and timing rules, track identity and crop selection, metre conversion and depth holes. A ROS smoke test used a sample photo and synthetic depth, selected a tracked person, and received 2.25 m and an annotated image. A synthetic-pose replay produced FOLLOW, COME, FETCH and STAY in order, including STAY with a null depth. Live USB capture and field recognition distance still need testing on the rover.

To rerun the included tests from the workspace root:

```bash
source install/setup.bash
source ~/.venvs/urc-gesture-jazzy/bin/activate
python -m pytest -qs src/urc_gesture_detector/test
```

The gesture code and bundled model come from TAURUS commit `4c2bfe7e6e6c26f1d9c0b71afcc22953d31fafb2`. The model SHA-256 is `869e83fcdffdc7371fa4e34cd8e51c838cc729571d1635e5141e3075e9319dc0`. The detector folder at that revision supplies no separate code license. The Ultralytics license text is included beside the weights. [Space Bulls source](https://github.com/UB-Space-Bulls/TAURUS-ws/tree/4c2bfe7e6e6c26f1d9c0b71afcc22953d31fafb2/rover_ws/src/urc-gesture-detector) · [RealSense ROS driver](https://github.com/realsenseai/realsense-ros) · [Ultralytics licensing](https://www.ultralytics.com/license)
