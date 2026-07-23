# Linux Test Handoff

이 문서는 리눅스 장비에서 Codex CLI 또는 사람이 바로 실험을 이어가기 위한 인수인계 메모다.
대화 내용 전체를 옮길 수 없으므로, 아래 문서와 명령 순서로 현재 프로젝트 상태를 복원한다.

## First Prompt For Codex CLI

리눅스에서 Codex CLI를 시작하면 먼저 아래처럼 지시한다.

```text
AGENTS.md, TARS_ROBOT_CONTEXT.md, DYXEL_SYNC_STRUCTURE.md, LINUX_TEST_HANDOFF.md를 먼저 읽고 프로젝트 맥락을 파악해줘.
지금은 실제 리눅스 장비에서 iAHRS, GPS, probe sensor, Dynamixel 연결 실험을 진행하려 한다.
코드 수정 전에는 계획을 제시하고 승인받아야 한다.
```

## Important Context Files

- `AGENTS.md`: 작업 규칙
- `TARS_ROBOT_CONTEXT.md`: 전체 로봇 설계 맥락과 실험 필요값
- `DYXEL_SYNC_STRUCTURE.md`: `dyxel_sync.py` 문단별 구조
- `src/eclipse_pkg/eclipse_pkg/dyxel_sync.py`: Dynamixel wheel/height control, traction search, heading hold
- `src/eclipse_pkg/eclipse_pkg/iahrs.py`: iAHRS serial to `/imu/data`
- `src/eclipse_pkg/eclipse_pkg/GPS_node.py`: GPS UBX NAV-PVT/NAV-STATUS, NMEA GGA parsing, NGII VRS NTRIP RTCM injection
- `src/eclipse_pkg/eclipse_pkg/probe_sensor.py`: Arduino probe serial to `/probe/*`
- `arduino/probe_sensor/probe_sensor.ino`: probe Arduino firmware
- `src/eclipse_pkg/config/ekf.yaml`: EKF input selection
- `src/eclipse_pkg/config/navsat_transform_node.yaml`: GPS to local odometry conversion
- `src/eclipse_pkg/launch/description.launch.py`: main launch file

## Current Design Snapshot

- Dynamixel internal velocity PI gain is written at startup with GroupSyncWrite.
- Wheel motors in the current v3 controller: left IDs `(2, 3)`, right IDs `(12, 13)`.
- Current v3 wheel radius handling uses the current 160mm wheel assembly:
  - `WHEEL_COMMAND_RADIUS = 0.08` for Dynamixel goal velocity conversion,
  - `WHEEL_ODOM_RADIUS = 0.08` for present-velocity odometry,
  - `MOTOR_TO_WHEEL_SPEED_RATIO = 0.8` for the 24T motor gear driving the 30T wheel-axis gear.
- Height motors in the current v3 controller:
  - front height motor `ID 1`,
  - rear height motor `ID 11`.
- Height control uses the confirmed `down_mm -> front/rear tick` table from `20.0mm` to `50.0mm`; the two height motors receive separate table-interpolated target positions.
- iAHRS Sync data uses `sd=0x00A8`.
- iAHRS expected output order is gyro xyz, gravity-removed acceleration xyz, quaternion `(r, v0, v1, v2)`.
- ROS `Imu.orientation` mapping is `x=v0`, `y=v1`, `z=v2`, `w=r`.
- EKF currently fuses IMU yaw angular velocity only, not IMU yaw orientation.
- `dyxel_sync.py` uses iAHRS yaw orientation separately for straight-driving heading hold.
- `GPS_node.py` uses NGII VRS NTRIP defaults: `RTS2.ngii.go.kr:2101/VRS-RTCM32`.
- `GPS_node.py` sends received NMEA GGA back to the VRS server and should keep publishing GPS topics even if NTRIP reconnects.
- `base_link` is the mud sled center reference. Static sensor TFs in `description.launch.py` are:
  - `base_link -> imu_link`: `x=0.2853`, `y=0.0`, `z=0.0`, `rpy=0 0 0`,
  - `base_link -> gps_link`: `x=0.2896`, `y=0.045`, `z=0.0`, `rpy=0 0 0`.
- `/imu/data` uses `frame_id=imu_link`; `/gps/fix` and `/gps/vel` use `frame_id=gps_link`.
- Bottom contact is currently latched from `/probe/angle`.
- Current active height control waits for command velocity, EKF speed, and probe angle, then records rolling pre-contact traction/EKF samples until the bottom-contact latch is detected.
- When bottom contact is latched, the controller skips the 20mm HOLD traction trigger and immediately starts recovery measurement at `base + 5mm`.
- After bottom contact is latched, `/probe/angle` continues to update as an ongoing sensor value; the latch is not cleared just because the angle later leaves the contact range.
- In the first bottom-contact recovery, 20mm is not inserted as a measured candidate; the normal first candidates are 25mm and 30mm. Later HOLD/post-check recovery mode 1 compares the current/base height with `base + 5mm` and `base + 10mm` for bases up to 40mm. At a 45mm base it compares 40mm and 50mm because 55mm is outside the valid range. Candidate selection is EKF-speed first, with traction only as an EKF-tie breaker and diagnostic signal. The selected candidate's EKF average becomes the next HOLD reference. Later HOLD or post-check EKF drop of at least `0.05 m/s` triggers another recovery cycle.

## Linux Setup Check

Run from the ROS2 workspace after pulling the latest code.

```bash
git status
colcon build --symlink-install
source install/setup.bash
```

Expected:

- Build should succeed.
- If `eclipse_pkg_msgs` is missing, build will fail before runtime tests.
- If dependencies are missing, install the ROS Humble packages listed in project notes.

## Device Port Check

```bash
ls -l /dev/ttyIMU /dev/ttyGPS /dev/wttyOPENCM /dev/ttyPROBE
```

Expected mapping:

- `/dev/ttyIMU`: iAHRS
- `/dev/ttyGPS`: GPS receiver
- `/dev/ttyPROBE`: Arduino probe. 현재 실제 probe 센서가 없으면 없을 수 있다.
- `/dev/wttyOPENCM`: Dynamixel controller OpenCM udev symlink. 현재 확인된 실제 커널 노드는 `/dev/ttyACM0`이다.

If a device is missing, check udev rules, cable, permissions, and group membership before debugging ROS code.

## iAHRS Test

Terminal 1:

```bash
ros2 run eclipse_pkg iahrs
```

Terminal 2:

```bash
ros2 topic echo /imu/data
```

Check:

- `angular_velocity.z` changes when the sensor is yaw-rotated.
- `orientation.x/y/z/w` are not all zero.
- Quaternion norm should be near 1.
- Rotating the robot left/right changes yaw in the expected direction.
- If orientation is invalid, `orientation_covariance[0]` may be `-1.0`.

Most important risk:

- If actual Sync output order does not match `gyro xyz + accel xyz + quaternion`, `iahrs.py` must be corrected before heading hold testing.

## GPS Test

Terminal 1:

```bash
ros2 run eclipse_pkg gps_node
```

Terminal 2:

```bash
ros2 topic echo /gps/fix
ros2 topic echo /gps/vel
```

Check:

- NTRIP connects successfully.
- Node log shows `NTRIP RTS2.ngii.go.kr:2101/VRS-RTCM32`.
- `/gps/fix` and `/gps/vel` are published even before RTK fixed.
- Outdoor test: `/gps/fix.status.status` moves out of no-fix state and latitude/longitude are not `nan`.
- Indoor test: no-fix and `nan` latitude/longitude can be normal, but topic publication should continue.
- `/gps/vel` changes mainly while moving.
- Diagnostic log line reports PVT, NAV-STATUS, GGA quality, RTCM bytes, and GGA send count.

Known point:

- `GPS_node.py` exits if GPS serial connection fails at startup.
- NTRIP authentication/network failure should not stop the GPS reader thread; `/gps/fix` should still publish from NAV-PVT when GPS serial data is available.

## Probe Sensor Test

Terminal 1:

```bash
ros2 run eclipse_pkg probe_sensor
```

Terminal 2:

```bash
ros2 topic echo /probe/angle
```

Check:

- Moving the probe changes `/probe/angle` smoothly.
- Contact angle is recorded for `PROBE_CONTACT_ANGLE`; this angle is the bottom-contact latch threshold for the height algorithm.
- Check for wrap-around issues near 0/360 degrees.

Arduino serial output format:

```text
raw,voltage,angle_deg,arduino_state
```

## Full Launch Test

```bash
ros2 launch eclipse_pkg description.launch.py
```

In another terminal:

```bash
ros2 topic list
ros2 topic echo /imu/data
ros2 topic echo /gps/fix
ros2 topic echo /gps/vel
ros2 topic echo /odometry/gps
ros2 topic echo /odometry/filtered
ros2 topic echo /probe/angle
ros2 topic echo /present_current
```

Check:

- No required node crashes.
- `/odometry/gps` is published by `navsat_transform_node`.
- `/odometry/filtered` is published by EKF.
- `/probe/angle`, `/imu/data`, `/gps/fix` are all active.
- TF contains `base_link -> imu_link` and `base_link -> gps_link`.
- `dyxel_sync.py` receives EKF, probe, and IMU data.

## Wheel Air Test

Only run with the robot lifted or otherwise mechanically safe.

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
```

Check:

- All four wheels rotate in the forward direction.
- `/odom.twist.twist.linear.x` is positive during forward command.
- `/present_current` is published.
- Right-side motor command sign matches physical direction.

Stop command:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}"
```

## Heading Hold Test

Run only after iAHRS quaternion and wheel direction are verified.

Procedure:

1. Keep the robot lifted or in a safe low-load test condition.
2. Publish straight command with `angular.z = 0.0`.
3. Slowly yaw the robot body by hand or create slight one-side disturbance.
4. Watch whether wheel commands attempt to counter the yaw error.

Check:

- Heading hold activates only when `abs(cmd_w) < HEADING_HOLD_CMD_W_THRESHOLD`.
- If a rotation command is given, heading target should reset.
- If correction direction is wrong, the correction sign in `dyxel_sync.py` must be reviewed.
- If correction oscillates, reduce `HEADING_HOLD_KP` or `HEADING_HOLD_MAX_W`.

Current experimental values:

- `HEADING_HOLD_CMD_W_THRESHOLD = 0.02`
- `HEADING_HOLD_KP = 0.8`
- `HEADING_HOLD_MAX_W = 0.3`

## Mudflat Height-Control Test

Run only after wheel, probe, EKF, and current feedback are confirmed.

Check:

- Startup commands `HEIGHT_INITIAL_DOWN_MM = 20.0`.
- At `20.0mm`, front `ID 1` table target should be `883` ticks and rear `ID 11` table target should be `2938` ticks.
- At `45.0mm`, front `ID 1` table target should be `1325` ticks and rear `ID 11` table target should be `2836` ticks. This is the fixed-height test target and is inside the current position limits.
- At `50.0mm`, front `ID 1` table target is `1465` ticks and rear `ID 11` table target is `2808` ticks. The current front position limit max is `1407`, so the front goal will clamp unless the limit is recalibrated.
- Height motor position limits are front ID `1`: `836~1407`, rear ID `11`: `2671~2845`.
- Front `ID 1` tick increases as `down_mm` increases; rear `ID 11` tick decreases as `down_mm` increases.
- The two height motors receive separate table-interpolated goal positions, not the same position.
- IDLE should collect rolling pre-contact traction/EKF samples while waiting for bottom contact, but should not open a 20mm HOLD traction judgment window after contact.
- Probe contact angle threshold correctly represents the mud-sled bottom contact point.
- The first recovery should start immediately when bottom contact latches and should move first to `base + 5mm`.
- Later recovery should start after HOLD EKF speed drops at least `HEIGHT_EKF_SPEED_DROP_DELTA` below the hold EKF reference.
- The first bottom-contact recovery should measure 25mm/30mm without treating 20mm as a candidate. Later recovery cycles should measure the current/base candidate plus mode 1 candidates: `base + 5mm` and `base + 10mm` for bases up to 40mm, 40mm and 50mm at a 45mm base, or 45mm at a 50mm base after an EKF-speed drop. It should choose the best EKF-speed candidate, move there, then enter `POST_RECOVERY_CHECK`.

Current experimental values:

- `HEIGHT_INITIAL_DOWN_MM = 20.0`
- `HEIGHT_MIN_DOWN_MM = 20.0`
- `HEIGHT_MAX_DOWN_MM = 50.0`
- `HEIGHT_RECOVERY_STEP_MM = 5.0`
- `HEIGHT_RECOVERY_MAX_STEPS = 2`
- `HEIGHT_HOLD_CHECK_TIME = 1.0`
- `HEIGHT_POST_RECOVERY_CHECK_TIME = 1.2`
- `HEIGHT_EKF_SPEED_DROP_DELTA = 0.05`
- `PROBE_CONTACT_ANGLE = 0.0`
- `PROBE_CONTACT_TOLERANCE = 3.0`
- `PRE_CONTACT_TRACTION_THRESHOLD = 0.8` legacy/fallback only; the active bottom-contact start no longer waits for 20mm HOLD traction to fall below this value.

## Log Data To Bring Back

At minimum, save these topic samples or screenshots:

- `/imu/data` while rotating iAHRS left/right
- `/gps/fix` after fix
- `/gps/vel` while moving
- `/odometry/gps`
- `/odometry/filtered`
- `/probe/angle` through contact motion
- `/odom`
- `/present_current`

Useful commands:

```bash
ros2 topic hz /imu/data
ros2 topic hz /gps/fix
ros2 topic hz /probe/angle
ros2 topic hz /odometry/filtered
```

For a short bag:

```bash
ros2 bag record /imu/data /gps/fix /gps/vel /odometry/gps /odometry/filtered /probe/angle /odom /present_current
```

## Likely First Fixes After Real Testing

- iAHRS parser order correction if Sync output order differs.
- iAHRS yaw sign correction if heading hold moves the wrong way.
- `navsat_transform_node.yaml` comment update because iAHRS now publishes orientation.
- GPS non-fatal reconnect option if full launch testing without GPS is needed.
- Probe contact angle, direction, and zero offset calibration.
- Height motor direction or position limits if the mechanical direction differs from the code assumption.
