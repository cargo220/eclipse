# eclipse-test-2

Fixed-height wheel-shape and covariance test workspace.

This workspace was copied from `eclipse-test` on 2026-07-04. It keeps the
fixed-height GPS, IMU, EKF, wheel odometry, current-based covariance, and manual
reference marker path.

## Primary Goal

The first goal of this workspace is to run fixed-height wheel-shape and
covariance experiments while recording enough rosbag data for the main TARS
analysis workflow.

The default direct reference workflow is the same manual marker method used in
`eclipse-v3`: press `1` through `8` at each 0.5 m line from 0.5 m to 4.0 m.
The recorded `/reference/marker` timestamps are converted to 0.5 m segment speed
with `distance / elapsed time` by the offline estimator.
The JSON `/reference/marker` topic is kept for the estimator. PlotJuggler can
track the same events through numeric helper topics:
`/reference/marker_position_m`, `/reference/marker_sequence`, and
`/reference/marker_event_code`, where event code `1` means line crossing and
`-1` means undo. The marker nodes also publish the latest computed segment as
`/reference/segment_distance_m`, `/reference/segment_elapsed_sec`,
`/reference/segment_speed_mps`, and `/reference/segment_speed_valid`; these
state topics are republished continuously so PlotJuggler shows step-like values.

## Control Assumption

- Wheel height is initialized to `45.0 mm` at startup.
- The height actuator then stays fixed for the test run.
- Current feedback uses the left wheel IDs `(2, 3)` average for the left current
  channel and the right wheel IDs `(12, 13)` average for the right current
  channel.
- Wheel motor IDs are left `(2, 3)` and right `(12, 13)`.
- `WHEEL_COMMAND_RADIUS = 0.090` and `WHEEL_ODOM_RADIUS = 0.090`
  for the 180 mm diameter wheel.
- The wheel drive has a `24:30` gear pair, so motor speed is converted with
  `MOTOR_TO_WHEEL_SPEED_RATIO = 0.8`. Goal velocity commands divide by this
  ratio, and wheel odometry multiplies Dynamixel present velocity by this
  ratio.
- On controller shutdown, wheel torque is disabled after a zero-speed command,
  but height actuator torque is kept enabled so the wheel-axis structure does
  not drop suddenly.
- Wheel motor protection is configured at startup. Wheel IDs `(2, 3, 12, 13)`
  use `Temperature Limit = 70 C`, `PWM Limit = 885` (full-scale PWM), and
  `Bus Watchdog = 0` so the Dynamixel watchdog is disabled and cleared during
  current field tests. All configured Dynamixel motors use Shutdown
  mask `0x3D` so voltage, overheating, encoder, electrical shock, and overload
  hardware errors can force torque off inside the actuator.
- The controller publishes `/motor/safety_state`. `WARN_TEMP` reduces wheel
  command scale, and any `FAULT_*` state latches the controller, sends zero
  wheel velocity, disables wheel torque, and ignores later `/cmd_vel` commands
  until the node is restarted.
- Temporary height diagnostics publish the actuator-side Goal Position register
  as `/height/front/goal_position` and `/height/rear/goal_position`. Compare
  these with `/height/*/target_position` and `/height/*/present_position` when
  checking whether a height command reached the Dynamixel register.
- Wheel-shape variables such as wheel diameter, paddle count, paddle angle, and
  paddle area should be introduced as explicit test parameters or tables.
- Environment covariance and sensor trust changes should be analyzed from the
  recorded rosbag after each run.

## Current Height Hardware Values

`height_table.py` currently maps down-mm to front/rear Dynamixel ticks as follows:

```text
20.0 mm -> front 883,  rear 2824
25.0 mm -> front 944,  rear 2810
30.0 mm -> front 1019, rear 2788
35.0 mm -> front 1129, rear 2771
40.0 mm -> front 1207, rear 2750
45.0 mm -> front 1325, rear 2722
50.0 mm -> front 1465, rear 2696
```

The current ID-specific position limits are front ID `1`: `836~1407`, rear ID
`11`: `2671~2845`. The fixed `45.0 mm` test target is inside those limits.
The `50.0 mm` front table value is above the current front max and will clamp
unless the limit is recalibrated.

## Main Entry Points

- Clay covariance test plan: `docs/clay_covariance_test_plan.md`
- Launch: `src/eclipse_pkg/launch/description.launch.py`
- Controller: `src/eclipse_pkg/eclipse_pkg/eclipse_test_controller.py`
- Runtime constants: `src/eclipse_pkg/eclipse_pkg/eclipse_test_config.py`
- Height tick table: `src/eclipse_pkg/eclipse_pkg/height_table.py`
- Current covariance helper: `src/eclipse_pkg/eclipse_pkg/current_covariance.py`

## Run

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source /home/lee/eclipse-test-2/install/setup.bash
ros2 launch eclipse_pkg description.launch.py
```

Gamepad drive is the default (`enable_joy_node` + `enable_gamepad_drive` on,
keyboard teleop off). For keyboard teleop instead:

```bash
ros2 launch eclipse_pkg description.launch.py \
  enable_keyboard_teleop:=true \
  enable_joy_node:=false \
  enable_gamepad_drive:=false
```

The gamepad node publishes `/cmd_vel`, `/drive/state`, `/drive/height_allowed`,
and `/drive/height_step_mm`. Current field mapping uses axis `3` for left/right
steering and button `9` as the deadman hold. Speed buttons use the current Xbox
360 receiver defaults: button `1` increases the target linear speed, button `2`
decreases it, and button `3` resets it. Repeated button `2` presses can drive
the target below zero for reverse motion. Each press changes the target by
`0.02 m/s`; the current default has a single speed cap of `0.2245 m/s`. With
the 180 mm wheel and 0.8 motor-to-wheel speed ratio, this produces a 130-tick
Dynamixel velocity command (about `29.77 rpm`). The speed-mode button does not
cycle modes unless multiple caps are configured.
The actual `/cmd_vel` still passes through the normal
acceleration/deceleration limit. Direction changes pass through zero before
reversing. Button `5` publishes the next `/reference/marker` line-cross event
in `0.5 m` steps from `0.5 m` through `4.0 m`; it also publishes the numeric
PlotJuggler marker and segment-speed helper topics. D-pad up/down publishes a
one-shot `-5.0/+5.0 mm` manual height step.

## Jetson Docker

```bash
cd /home/tars/eclipse-test-2
scripts/build_jetson_image.sh
scripts/build_jetson_workspace.sh
scripts/run_jetson_description.sh
```

Jetson host is Ubuntu 20.04, so this workspace runs through the Humble Docker
image instead of host ROS.

The Jetson Docker image installs the ROS Humble runtime packages needed by this
workspace, including `ros-humble-joy` for `joy_node` and `ros-humble-usb-cam`.

Jetson SSH address is network-dependent. The older TARS private-network address
was `tars@10.10.1.43`; the current Wi-Fi scan on 2026-07-04 found SSH open at
`tars@192.168.99.189`. Verify the active subnet before assuming either address.

## Offline Analysis

This workspace records fixed-height test data. Use the main TARS estimator in
`/home/lee/eclipse-v3/scripts/estimate_experimental_params.py` to inspect marker
speed windows, GPS velocity covariance candidates, EKF process noise candidates,
and current-based odom covariance behavior from the saved bag.
