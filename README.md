# pixy_ros2

Aim an EMEET PIXY webcam from ROS 2: pan, tilt, zoom and exposure, over plain V4L2. No vendor driver, no `v4l-utils`, Python standard
library plus ROS. This is not the Charmed Labs Pixy2, and it is not made or endorsed by EMEET.

**Status: the probe has run on a real PIXY ([results](docs/probe-results.md)); one small pan move has run.** The tests run against a fake
camera (and a fake kernel for the probe); all 34 pass under ROS 2 Humble on a Raspberry Pi 4 and under Lyrical. On our camera, positive
camera pan units turn it to its left (watched once), so `pan_sign` defaults to 1. Tilt direction is assumed: check it with a small move.

## See what your camera offers

```bash
python3 pixy_ros2/probe.py                    # or: ssh user@robot python3 - < pixy_ros2/probe.py
```

Read-only: it lists the USB identity and declared power, video nodes and streams, controls with their ranges, formats and microphones.

## Build and run

```bash
cd ~/ros2_ws/src && git clone <this repository> pixy_ros2
cd ~/ros2_ws && colcon build --packages-select pixy_ros2 && source install/setup.bash
ros2 run pixy_ros2 pixy_node                          # finds the PIXY by USB ID; device:=fake runs with no camera
ros2 topic pub --once /pixy/target geometry_msgs/msg/Vector3 "{x: 10.0, y: 0.0}"     # 10 degrees to its left
```

Your user needs access to `/dev/video*` (usually the `video` group).

| Name | Type | Meaning |
| --- | --- | --- |
| `pixy/target` (in) | `geometry_msgs/Vector3` | x = pan, y = tilt, degrees; + is left and up |
| `pixy/position` | `geometry_msgs/Vector3` | what the camera reports, degrees |
| `pixy/joint_states` | `sensor_msgs/JointState` | the same in radians, `pixy_pan` and `pixy_tilt` |
| `pixy/status` | `std_msgs/String` | refusals, clamping, errors |
| `pixy/stop` | `std_srvs/Trigger` | drop the current target |

Start-up parameters: `device`, `pan_min`, `pan_max` (-60, 60), `tilt_min`, `tilt_max` (-30, 30), `max_speed` (20 degrees a second, at
most 60), `pan_sign` (1), `tilt_sign` (1), `stop_file`.

Picture parameters, settable while running; left unset, the camera is not touched: `auto_exposure`, `exposure` (units of 100 µs),
`brightness`, `contrast`, `saturation`, `gain`, `backlight_compensation`, `auto_white_balance`, `zoom`.

```bash
ros2 param set /pixy auto_exposure false
ros2 param set /pixy exposure 80
```

## Safety

- Nothing moves until you send a target, including at start-up and shutdown.
- Targets are clamped to your limits and the camera's range, and speed is capped by stepping the target.
- While `~/.pixy/stop` or `~/.winston/estop` (or your `stop_file`) exists, nothing moves and the target is dropped.
- These are software checks in this process, not a hardware stop. The maker's tracking modes move the camera outside this package.

## Without ROS

```python
from pixy_ros2.camera import open_camera
camera = open_camera()
camera.move_to(10, -5)          # blocks until there
camera.close()
```

## Test

```bash
python3 -m pytest test          # no camera needed; the node tests are skipped without ROS
```

Video is not published here; use a UVC driver such as `usb_cam` or `v4l2_camera` for images.
