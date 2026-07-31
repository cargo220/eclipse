# LEGACY: 과거 적응높이/AI 데이터 수집 실험 컨트롤러. 미배포·미등록·기하 스테일(0.4555/0.08)·모터안전 없음·FSM 디스패치 깨짐. canonical 주 컨트롤러 = eclipse_test_controller. 미래 적응높이는 새 eclipse_ai_controller로 재포팅. 참조용으로만 보존, 실행/배포 금지.
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from collections import deque
import random
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix
from eclipse_pkg_msgs.msg import PresentCurrent
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import TransformBroadcaster
from dynamixel_sdk import *
from eclipse_pkg.height_table import (
    HEIGHT_INITIAL_DOWN_MM as HEIGHT_INITIAL_DOWN_MM,
    HEIGHT_MAX_DOWN_MM as HEIGHT_MAX_DOWN_MM,
    HEIGHT_MIN_DOWN_MM as HEIGHT_MIN_DOWN_MM,
    HEIGHT_POSITION_TABLE as HEIGHT_POSITION_TABLE,
    clamp_height_down_mm as clamp_height_down_mm_value,
    height_ticks_for_down_mm as height_ticks_for_down_mm_value,
)
from eclipse_pkg.height_recovery_fsm import (
    recovery_candidate_down_mms as recovery_candidate_down_mms_value,
    select_recovery_candidate,
)
from eclipse_pkg.heading_hold import (
    calculate_heading_hold_correction as calculate_heading_hold_correction_value,
    normalize_angle as normalize_angle_value,
    quaternion_to_yaw as quaternion_to_yaw_value,
)
from eclipse_pkg.current_covariance import (
    CurrentCovarianceState,
    apply_gps_good_wheel_covariance_floor,
    calculate_current_covariance,
)
from eclipse_pkg.ai_dataset_logger import HeightAiDatasetLogger
from eclipse_pkg.dyxel_sync_config import (
    BAUDRATE,
    BASE_COV,
    BUFFER_SIZE,
    CMD_VEL_TIMEOUT_SEC,
    CONTROL_DT,
    CURRENT_COVARIANCE_CONFIG,
    CURRENT_UNIT_MA,
    DEFAULT_VELOCITY_I_GAIN,
    DEFAULT_VELOCITY_P_GAIN,
    DEVICENAME,
    DXL_ALL_IDS,
    DXL_HEIGHT_FRONT_ID,
    DXL_HEIGHT_IDS,
    DXL_HEIGHT_REAR_ID,
    DXL_LEFT_IDS,
    DXL_RIGHT_IDS,
    GPS_FIX_TIMEOUT_SEC,
    GPS_GOOD_FIX_STATUS,
    GPS_GOOD_WHEEL_ODOM_COV,
    GPS_VELOCITY_TIMEOUT_SEC,
    HEIGHT_CONTROL_DT,
    HEIGHT_EKF_SPEED_DROP_DELTA,
    HEIGHT_HOLD_CHECK_TIME,
    HEIGHT_INITIALIZE_ATTEMPTS,
    HEIGHT_INITIALIZE_RETRY_DELAY_SEC,
    HEIGHT_INITIALIZE_TIMEOUT_SEC,
    HEIGHT_POSITION_LIMITS_BY_ID,
    HEIGHT_POSITION_POLL_SEC,
    HEIGHT_POSITION_TOLERANCE_TICKS,
    HEIGHT_POST_RECOVERY_CHECK_TIME,
    HEIGHT_RECOVERY_EKF_TIE_DELTA,
    HEIGHT_RECOVERY_MAX_STEPS,
    HEIGHT_RECOVERY_SELECTION_TIE_DELTA,
    HEIGHT_RECOVERY_STEP_MM,
    HEIGHT_REQUIRE_PROBE_CONTACT,
    HEIGHT_SHUTDOWN_TIMEOUT_SEC,
    HEIGHT_STATE_HOLD,
    HEIGHT_STATE_IDLE,
    HEIGHT_STATE_POST_RECOVERY_CHECK,
    HEIGHT_STATE_RECOVERY_MEASURING,
    HEIGHT_STATE_RECOVERY_MOVING,
    HEIGHT_TRACTION_MIN_TRIM_SAMPLES,
    HEIGHT_TRACTION_TRIM_RATIO,
    HEADING_HOLD_CMD_W_THRESHOLD,
    HEADING_HOLD_KP,
    HEADING_HOLD_MAX_W,
    MAX_COV,
    MEASURE_TIME,
    MIN_CMD_VEL,
    MIN_TRACTION_WHEEL_SPEED,
    MOTOR_TO_WHEEL_SPEED_RATIO,
    NORMAL_STD,
    ODOM_COV_LOG_INTERVAL,
    POS_MAX,
    POS_MIN,
    POSITION_CONTROL_MODE,
    PRE_CONTACT_TRACTION_THRESHOLD,
    PRE_CONTACT_TRACTION_WINDOW,
    PROBE_CONTACT_ANGLE,
    PROBE_CONTACT_TOLERANCE,
    PROTOCOL_VERSION,
    RAD_PER_SEC_TO_DXL_VEL_FACTOR,
    SIGNED_16BIT_MAX,
    SIGNED_32BIT_MAX,
    TORQUE_DISABLE_VAL,
    TORQUE_ENABLE_VAL,
    UNSIGNED_16BIT_MAX,
    UNSIGNED_32BIT_MAX,
    VELOCITY_CONTROL_MODE,
    VELOCITY_UNIT_RPM,
    WHEEL_COMMAND_RADIUS,
    WHEEL_ODOM_RADIUS,
    WHEEL_SEPARATION,
)

HEIGHT_STATE_DATASET_MOVING = 'DATASET_MOVING'
HEIGHT_STATE_DATASET_MEASURING = 'DATASET_MEASURING'
HEIGHT_DATASET_RESULT_WINDOW_SEC = 1.0
HEIGHT_DATASET_MAX_ABS_DELTA_MM = HEIGHT_RECOVERY_STEP_MM * HEIGHT_RECOVERY_MAX_STEPS
HEIGHT_DATASET_INCLUDE_HOLD = False
HEIGHT_DATASET_REJECT_DOWNWARD_ON_CURRENT_SHOCK = True
import math
import time

#############################################################################################################################################
## 바퀴 오도메트리 계산
def differential_drive_twist(left_velocity, right_velocity, wheel_separation):
    linear = (left_velocity + right_velocity) / 2.0  # 좌우 바퀴 평균으로 계산한 차체 선속도
    angular = (right_velocity - left_velocity) / wheel_separation  # 좌우 속도차로 계산한 yaw 각속도
    return linear, angular


def integrate_pose(x, y, theta, linear_velocity, angular_velocity, dt_sec):
    delta_x = (linear_velocity * math.cos(theta)) * dt_sec  # odom x 변화량
    delta_y = (linear_velocity * math.sin(theta)) * dt_sec  # odom y 변화량
    delta_theta = angular_velocity * dt_sec  # yaw 변화량
    return x + delta_x, y + delta_y, theta + delta_theta


#############################################################################################################################################
# 제어 주소 값 (X-시리즈 기준)
ADDR_OPERATING_MODE = 11  # Dynamixel 동작 모드 주소
ADDR_TORQUE_ENABLE = 64  # Dynamixel torque on/off 주소
ADDR_MAX_POSITION_LIMIT = 48  # 위치 제어 최대 위치 제한 주소
ADDR_MIN_POSITION_LIMIT = 52  # 위치 제어 최소 위치 제한 주소
ADDR_VELOCITY_I_GAIN = 76  # 속도 제어 I/P gain 시작 주소
ADDR_GOAL_VELOCITY = 104  # 목표 속도 주소
ADDR_PRESENT_CURRENT = 126  # 현재 전류 주소
ADDR_PRESENT_VELOCITY = 128  # 현재 속도 주소
ADDR_PRESENT_LED = 65  # LED 주소
LEN_PRESENT_VELOCITY = 4  # 현재 속도 데이터 길이
ADDR_GOAL_POSITION = 116  # 목표 위치 주소
LEN_GOAL_POSITION = 4  # 목표 위치 데이터 길이
LEN_VELOCITY_GAINS = 4  # 속도 I/P gain 데이터 길이
LEN_GOAL_VELOCITY = 4  # 목표 속도 데이터 길이
ADDR_PRESENT_POSITION = 132  # 현재 위치 주소
LEN_PRESENT_CURRENT = 2  # 현재 전류 데이터 길이

#############################################################################################################################################

class DxlSyncController(Node):
    def __init__(self):
        super().__init__('dxl_sync_controller')
##############################################################################################################################################
        # 파라미터 설정
        self.velocity_i_gain = DEFAULT_VELOCITY_I_GAIN  # 바퀴 모터 속도 제어 I gain
        self.velocity_p_gain = DEFAULT_VELOCITY_P_GAIN  # 바퀴 모터 속도 제어 P gain

        # 목표 속도 초기화
        self.target_l = 0.0  # 왼쪽 바퀴 목표 선속도
        self.target_r = 0.0  # 오른쪽 바퀴 목표 선속도
        self.cmd_v = 0.0  # /cmd_vel 명령 선속도
        self.cmd_w = 0.0  # /cmd_vel 명령 각속도
        self.last_cmd_vel_time = None  # 마지막 /cmd_vel 수신 시각
        self.cmd_vel_timeout_active = False  # /cmd_vel timeout 로그 중복 방지 상태
        self.imu_yaw = 0.0  # IMU에서 계산한 현재 yaw
        self.has_imu_yaw = False  # 유효한 IMU yaw를 받았는지 여부
        self.heading_target_yaw = None  # 직진 유지 목표 yaw

        # 오도메트리 변수 초기화
        self.x = 0.0  # wheel odom x 위치
        self.y = 0.0  # wheel odom y 위치
        self.th = 0.0  # wheel odom yaw 각도
        self.last_time = self.get_clock().now()  # 직전 wheel odom 적분 시간
        self.last_covariance_log_time = self.last_time  # 직전 공분산 로그 출력 시간

        # 전류 버퍼 및 표준편차 초기화
        self.current_buffer_l = deque(maxlen=BUFFER_SIZE)  # 왼쪽 바퀴 전류 버퍼
        self.current_buffer_r = deque(maxlen=BUFFER_SIZE)  # 오른쪽 바퀴 전류 버퍼
        self.std_l = 0.0  # 왼쪽 전류 표준편차
        self.std_r = 0.0  # 오른쪽 전류 표준편차
        self.current_std_exceed_count = 0  # 전류 기준 초과 연속 횟수
        self.current_rough_count = 0  # rough 지형으로 본 누적 횟수
        self.current_shock_active = False  # 전류 shock 상태 유지 여부
        self.current_std_baseline = NORMAL_STD  # 학습된 정상 전류 흔들림 기준
        self.current_baseline_sample_count = 0  # baseline 갱신에 사용된 샘플 수
        self.prev_current_avg_std = None  # 직전 좌우 평균 전류 표준편차

        # Height optimization state.
        self.height_state = HEIGHT_STATE_IDLE  # 높낮이 제어 상태
        self.height_current_down_mm = HEIGHT_INITIAL_DOWN_MM  # 현재 목표 down 거리
        self.height_hold_down_mm = HEIGHT_INITIAL_DOWN_MM  # HOLD 기준 높이
        self.height_hold_reference_score = 0.0  # HOLD 기준 traction 점수
        self.height_hold_reference_ekf_speed = 0.0  # HOLD 기준 EKF 속도
        self.height_has_hold_reference = False  # HOLD 기준값이 있는지 여부
        self.pre_contact_score_samples = deque(maxlen=PRE_CONTACT_TRACTION_WINDOW)  # 접촉 전 traction 샘플
        self.pre_contact_ekf_samples = deque(maxlen=PRE_CONTACT_TRACTION_WINDOW)  # 접촉 전 EKF 속도 샘플
        self.height_hold_score_samples = []  # HOLD 상태 traction 측정 샘플
        self.height_hold_ekf_samples = []  # HOLD 상태 EKF 속도 측정 샘플
        self.height_hold_measure_start = None  # HOLD 측정 시작 시간
        self.height_recovery_base_down_mm = HEIGHT_INITIAL_DOWN_MM  # recovery 시작 기준 높이
        self.height_recovery_degraded_score = 0.0  # recovery 시작 시 저하된 traction 점수
        self.height_recovery_degraded_ekf_speed = 0.0  # recovery 시작 시 저하된 EKF 속도
        self.height_recovery_step_index = 0  # recovery 후보 탐색 index
        self.height_recovery_target_down_mm = HEIGHT_INITIAL_DOWN_MM  # recovery 이동 목표 높이
        self.height_recovery_candidates = []  # recovery 후보 측정 결과 목록
        self.height_recovery_score_samples = []  # recovery 후보 traction 샘플
        self.height_recovery_ekf_samples = []  # recovery 후보 EKF 속도 샘플
        self.height_recovery_measure_start = None  # recovery 후보 측정 시작 시간
        self.height_recovery_final_move = False  # 선택된 recovery 높이로 최종 이동 중인지 여부
        self.height_recovery_invalid_return = False  # recovery 실패 후 기준 높이 복귀 중인지 여부
        self.height_post_recovery_score_samples = []  # recovery 후 traction 확인 샘플
        self.height_post_recovery_ekf_samples = []  # recovery 후 EKF 속도 확인 샘플
        self.height_post_recovery_measure_start = None  # recovery 후 확인 시작 시간
        self.height_dataset_source_down_mm = HEIGHT_INITIAL_DOWN_MM  # dataset action 시작 높이
        self.height_dataset_target_down_mm = HEIGHT_INITIAL_DOWN_MM  # dataset action 목표 높이
        self.height_dataset_candidate_index = 0  # dataset 후보 index
        self.height_dataset_candidate_count = 0  # dataset 전체 후보 수
        self.height_dataset_safe_candidate_count = 0  # dataset 안전 후보 수
        self.height_dataset_score_samples = []  # dataset action 이후 traction 샘플
        self.height_dataset_ekf_samples = []  # dataset action 이후 EKF 속도 샘플
        self.height_dataset_measure_start = None  # dataset action 결과 측정 시작 시간
        self.ekf_speed = 0.0  # EKF 기반 차체 속도
        self.wheel_odom_speed = 0.0  # wheel odom 기반 차체 속도
        self.traction_efficiency = 0.0  # EKF 속도 / wheel odom 속도
        self.traction_sample_ready = False  # 높이 제어가 쓸 수 있는 최신 traction 샘플 여부
        self.traction_sample_stamp = None  # traction 샘플을 계산한 feedback loop 시간
        self.traction_sample_seq = 0  # feedback loop가 유효 traction 샘플을 만들 때마다 증가
        self.traction_sample_ekf_speed = 0.0  # traction 샘플과 같은 시점의 EKF 속도
        self.height_last_traction_sample_seq = 0  # 높이 측정 배열에 마지막으로 넣은 샘플 번호
        self.has_filtered_odom = False  # /odometry/filtered 수신 여부
        self.logged_waiting_for_filtered_odom = False  # EKF 대기 로그 출력 여부
        self.gps_fix_status = None  # 최신 GPS fix status
        self.last_gps_fix_time = None  # 최신 /gps/fix 수신 시각
        self.last_gps_velocity_time = None  # 최신 /odometry/gps_velocity 수신 시각
        self.gps_velocity_speed = 0.0  # GPS velocity 기반 속도 크기
        self.probe_angle = 0.0  # probe 현재 각도
        self.has_probe_angle = False  # /probe/angle 수신 여부
        self.logged_waiting_for_probe_angle = False  # probe 대기 로그 출력 여부
        self.height_bottom_contact_latched = False  # probe 바닥 접촉 latch 상태
        self.logged_waiting_for_bottom_contact = False  # 바닥 접촉 대기 로그 출력 여부
        self.height_allowed_by_drive = True  # 수동운전 상태가 높이 판단을 허용하는지 여부
        self.logged_height_paused_by_drive = False  # 수동운전으로 높이 제어 pause 로그 출력 여부
        self.logged_height_paused_by_low_speed = False  # 저속/정지로 높이 판단 pause 로그 출력 여부
        self.current_load_l = 0.0  # 왼쪽 바퀴 현재 부하 전류 절댓값
        self.current_load_r = 0.0  # 오른쪽 바퀴 현재 부하 전류 절댓값
        self.ai_dataset_logger = HeightAiDatasetLogger()  # AI 학습용 action/result JSONL 로거
##############################################################################################################################################
        # 다이내믹셀 연결
        self.port_handler = PortHandler(DEVICENAME)
        self.packet_handler = PacketHandler(PROTOCOL_VERSION)
        
        # SyncWrite (속도 명령) & SyncRead (속도/전류 피드백)
        self.groupSyncWriteVel = GroupSyncWrite(self.port_handler, self.packet_handler, ADDR_GOAL_VELOCITY, LEN_GOAL_VELOCITY)
        self.groupSyncWriteVelocityGains = GroupSyncWrite(self.port_handler, self.packet_handler, ADDR_VELOCITY_I_GAIN, LEN_VELOCITY_GAINS)
        self.groupSyncWriteHeightPosition = GroupSyncWrite(self.port_handler, self.packet_handler, ADDR_GOAL_POSITION, LEN_GOAL_POSITION)
        self.groupSyncReadVel = GroupSyncRead(self.port_handler, self.packet_handler, ADDR_PRESENT_VELOCITY, LEN_PRESENT_VELOCITY)
        self.groupSyncReadCurrent = GroupSyncRead(self.port_handler, self.packet_handler, ADDR_PRESENT_CURRENT, LEN_PRESENT_CURRENT)

        # SyncRead 할 ID 추가
        for dxl_id in DXL_ALL_IDS:
            self.groupSyncReadVel.addParam(dxl_id)
            self.groupSyncReadCurrent.addParam(dxl_id)

        if not self.port_handler.openPort() or not self.port_handler.setBaudRate(BAUDRATE):
            self.log_comm_setup_failed()
            return
################################################################################################################################################
        # 모드 설정 및 토크 ON (속도 제어 모드)
        for dxl_id in DXL_ALL_IDS:
            self.packet_handler.write1ByteTxRx(self.port_handler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL)
            self.packet_handler.write1ByteTxRx(self.port_handler, dxl_id, ADDR_OPERATING_MODE, VELOCITY_CONTROL_MODE)

        for dxl_id in DXL_HEIGHT_IDS:
            self.write_dxl_byte(
                dxl_id,
                ADDR_TORQUE_ENABLE,
                TORQUE_DISABLE_VAL,
                "Height torque disable before mode set",
            )
            self.write_height_position_limits(dxl_id)
            self.write_dxl_byte(
                dxl_id,
                ADDR_OPERATING_MODE,
                POSITION_CONTROL_MODE,
                "Height operating mode set",
            )

        self.write_velocity_gains()

        for dxl_id in DXL_ALL_IDS:
            self.packet_handler.write1ByteTxRx(self.port_handler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE_VAL)
        for dxl_id in DXL_HEIGHT_IDS:
            self.write_dxl_byte(
                dxl_id,
                ADDR_TORQUE_ENABLE,
                TORQUE_ENABLE_VAL,
                "Height torque enable",
            )
        self.move_height_to_down_mm_verified(
            HEIGHT_INITIAL_DOWN_MM,
            "Height startup initialization",
            HEIGHT_INITIALIZE_TIMEOUT_SEC,
        )
##############################################################################################################################################
        # ROS2 구독/발행 설정
        gps_sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.filtered_odom_subscription = self.create_subscription(Odometry, '/odometry/filtered', self.filtered_odom_callback, 10)
        self.gps_fix_subscription = self.create_subscription(NavSatFix, '/gps/fix', self.gps_fix_callback, gps_sensor_qos)
        self.gps_velocity_subscription = self.create_subscription(Odometry, '/odometry/gps_velocity', self.gps_velocity_callback, 10)
        self.probe_angle_subscription = self.create_subscription(Float32, '/probe/angle', self.probe_angle_callback, 10)
        self.imu_subscription = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.drive_height_allowed_subscription = self.create_subscription(Bool, '/drive/height_allowed', self.drive_height_allowed_callback, 10)
        self.height_step_subscription = self.create_subscription(Float32, '/drive/height_step_mm', self.height_step_callback, 10)
        self.current_pub = self.create_publisher(PresentCurrent, '/present_current', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.odom_tf_broadcaster = TransformBroadcaster(self)
        self.height_state_pub = self.create_publisher(String, '/height/state', 10)
        self.height_target_pub = self.create_publisher(Int32, '/height/target_position', 10)
        self.height_present_pub = self.create_publisher(Int32, '/height/present_position', 10)
        self.height_front_target_pub = self.create_publisher(Int32, '/height/front/target_position', 10)
        self.height_rear_target_pub = self.create_publisher(Int32, '/height/rear/target_position', 10)
        self.height_front_present_pub = self.create_publisher(Int32, '/height/front/present_position', 10)
        self.height_rear_present_pub = self.create_publisher(Int32, '/height/rear/present_position', 10)
        self.height_down_pub = self.create_publisher(Float32, '/height/down_mm', 10)
##############################################################################################################################################
        # 메인 제어 루프 타이머
        self.create_timer(CONTROL_DT, self.feedback_loop)
        self.create_timer(HEIGHT_CONTROL_DT, self.height_control_loop)
        self.create_timer(HEIGHT_CONTROL_DT, self.publish_height_status)
        self.publish_height_status()
        self.log_node_ready()
#################################################################################
#################################################################################

    # -------------------------------------------------------------------------
    # ROS command and state callbacks
    # -------------------------------------------------------------------------
    def cmd_vel_callback(self, msg):
        v, w = msg.linear.x, msg.angular.z  # 명령 선속도와 명령 각속도
        self.last_cmd_vel_time = self.get_clock().now()  # /cmd_vel watchdog 기준 시각
        self.cmd_vel_timeout_active = False  # 새 명령을 받으면 timeout 상태 해제
        self.cmd_v = v  # 최신 명령 선속도 저장
        self.cmd_w = w  # 최신 명령 각속도 저장
        if abs(w) >= HEADING_HOLD_CMD_W_THRESHOLD or abs(v) < MIN_CMD_VEL:
            self.heading_target_yaw = None
        # 기구학 계산 (선속도, 각속도 -> 각 바퀴의 선속도)
        self.target_l = v - (w * WHEEL_SEPARATION / 2.0)  # 왼쪽 바퀴 목표 선속도
        self.target_r = v + (w * WHEEL_SEPARATION / 2.0)  # 오른쪽 바퀴 목표 선속도

    def reset_drive_command(self):
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.target_l = 0.0
        self.target_r = 0.0
        self.heading_target_yaw = None

    def enforce_cmd_vel_timeout(self):
        if self.last_cmd_vel_time is None:
            return

        now = self.get_clock().now()
        age_sec = (now - self.last_cmd_vel_time).nanoseconds / 1e9
        if age_sec <= CMD_VEL_TIMEOUT_SEC:
            return

        self.reset_drive_command()
        if not self.cmd_vel_timeout_active:
            self.get_logger().warn(
                f"/cmd_vel timeout: no command for {age_sec:.2f}s; "
                "forcing wheel command to zero"
            )
            self.cmd_vel_timeout_active = True

    def filtered_odom_callback(self, msg):
        vx = msg.twist.twist.linear.x  # EKF x방향 속도
        vy = msg.twist.twist.linear.y  # EKF y방향 속도
        self.ekf_speed = math.sqrt(vx**2 + vy**2)  # EKF 기반 차체 속도 크기
        self.has_filtered_odom = True  # EKF odom 수신 완료
        self.logged_waiting_for_filtered_odom = False  # EKF 대기 로그 reset

    def gps_fix_callback(self, msg):
        self.gps_fix_status = int(msg.status.status)
        self.last_gps_fix_time = self.get_clock().now()

    def gps_velocity_callback(self, msg):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.gps_velocity_speed = math.sqrt(vx**2 + vy**2)
        self.last_gps_velocity_time = self.get_clock().now()

    def is_gps_velocity_good(self, current_time):
        if self.gps_fix_status != GPS_GOOD_FIX_STATUS:
            return False
        if self.last_gps_fix_time is None or self.last_gps_velocity_time is None:
            return False

        fix_age = self.gps_fix_age_sec(current_time)
        velocity_age = self.gps_velocity_age_sec(current_time)
        return (
            fix_age <= GPS_FIX_TIMEOUT_SEC
            and velocity_age <= GPS_VELOCITY_TIMEOUT_SEC
        )

    def gps_fix_age_sec(self, current_time):
        if self.last_gps_fix_time is None:
            return math.inf
        return (current_time - self.last_gps_fix_time).nanoseconds / 1e9

    def gps_velocity_age_sec(self, current_time):
        if self.last_gps_velocity_time is None:
            return math.inf
        return (current_time - self.last_gps_velocity_time).nanoseconds / 1e9

    def probe_angle_callback(self, msg):
        self.probe_angle = float(msg.data)  # probe 각도
        self.has_probe_angle = True  # probe 각도 수신 완료
        self.logged_waiting_for_probe_angle = False  # probe 대기 로그 reset

    def drive_height_allowed_callback(self, msg):
        self.height_allowed_by_drive = bool(msg.data)  # 수동운전이 높이 판단을 허용하는지 여부
        if self.height_allowed_by_drive:
            self.logged_height_paused_by_drive = False

    def height_step_callback(self, msg):
        delta_down_mm = float(msg.data)  # 양수는 바퀴축 하강, 음수는 바퀴축 상승
        if abs(delta_down_mm) <= 1e-6:
            return

        source_down_mm = self.height_current_down_mm
        target_down_mm = self.clamp_height_down_mm(source_down_mm + delta_down_mm)
        actual_delta_mm = target_down_mm - source_down_mm
        if abs(actual_delta_mm) <= 1e-6:
            self.get_logger().info(
                f"Manual height step ignored at limit: "
                f"current_down={source_down_mm:.2f} mm "
                f"requested_delta={delta_down_mm:.2f} mm"
            )
            return

        self.height_apply_manual_step(source_down_mm, target_down_mm, actual_delta_mm)

    def height_apply_manual_step(self, source_down_mm, target_down_mm, actual_delta_mm):
        self.record_height_ai_action(
            "manual_height_step",
            target_down_mm=target_down_mm,
            base_down_mm=source_down_mm,
            height_command_from_down_mm=source_down_mm,
            height_command_target_down_mm=target_down_mm,
            height_command_delta_down_mm=actual_delta_mm,
            height_command_abs_delta_mm=abs(actual_delta_mm),
            height_command_direction=1.0 if actual_delta_mm > 0.0 else -1.0,
            height_command_executed=True,
            height_command_name="manual_height_step",
            height_command_source="gamepad_dpad",
        )
        self.height_current_down_mm = target_down_mm
        self.height_hold_down_mm = target_down_mm
        self.height_hold_reference_score = 0.0
        self.height_hold_reference_ekf_speed = 0.0
        self.height_has_hold_reference = False
        self.pre_contact_score_samples.clear()
        self.pre_contact_ekf_samples.clear()
        self.height_reset_hold_monitor()
        self.height_recovery_base_down_mm = target_down_mm
        self.height_recovery_degraded_score = 0.0
        self.height_recovery_degraded_ekf_speed = 0.0
        self.height_recovery_step_index = 0
        self.height_recovery_target_down_mm = target_down_mm
        self.height_recovery_candidates = []
        self.height_recovery_score_samples = []
        self.height_recovery_ekf_samples = []
        self.height_recovery_measure_start = None
        self.height_recovery_final_move = False
        self.height_recovery_invalid_return = False
        self.height_post_recovery_score_samples = []
        self.height_post_recovery_ekf_samples = []
        self.height_post_recovery_measure_start = None
        self.height_dataset_source_down_mm = target_down_mm
        self.height_dataset_target_down_mm = target_down_mm
        self.height_dataset_candidate_index = 0
        self.height_dataset_candidate_count = 0
        self.height_dataset_safe_candidate_count = 0
        self.height_dataset_score_samples = []
        self.height_dataset_ekf_samples = []
        self.height_dataset_measure_start = None
        self.height_state = HEIGHT_STATE_HOLD
        self.write_height_down_mm(target_down_mm)
        self.get_logger().info(
            f"Manual height step: source_down={source_down_mm:.2f} mm "
            f"delta={actual_delta_mm:.2f} mm "
            f"target_down={target_down_mm:.2f} mm"
        )

    def imu_callback(self, msg):
        if msg.orientation_covariance[0] < 0.0:
            return

        q = msg.orientation  # IMU quaternion 자세
        quat_norm = math.sqrt(q.w**2 + q.x**2 + q.y**2 + q.z**2)  # quaternion 크기
        if quat_norm <= 0.0:
            return

        # yaw 변환식은 unit quaternion을 전제로 하므로, 센서/수치 오차로 생긴
        # 크기 오차를 제거한 뒤 heading hold 입력으로 사용한다.
        x = q.x / quat_norm  # 정규화된 quaternion x
        y = q.y / quat_norm  # 정규화된 quaternion y
        z = q.z / quat_norm  # 정규화된 quaternion z
        w = q.w / quat_norm  # 정규화된 quaternion w
        self.imu_yaw = self.quaternion_to_yaw(x, y, z, w)  # IMU yaw 각도
        self.has_imu_yaw = True  # 유효한 IMU yaw 수신 완료

    # -------------------------------------------------------------------------
    # Logging helpers
    # -------------------------------------------------------------------------
    def log_comm_setup_failed(self):
        self.get_logger().error("통신 설정 실패")

    def log_node_ready(self):
        self.get_logger().info("동기화 및 제어 노드 실행 준비 완료!")

    def log_shutdown_requested(self):
        self.get_logger().info("종료 신호 감지, 로봇을 정지합니다.")

    def log_velocity_gain_add_param_failed(self, dxl_id):
        self.get_logger().warn(f"Velocity gain addParam failed for ID {dxl_id}")

    def log_velocity_gain_sync_write_failed(self, dxl_comm_result):
        self.get_logger().warn(
            "Velocity gain sync write failed: "
            f"{self.packet_handler.getTxRxResult(dxl_comm_result)}"
        )

    def log_height_paused_low_speed(self):
        self.get_logger().info(
            "Height optimization paused: low forward speed; holding current height"
        )

    def log_height_waiting_filtered_odom(self):
        self.get_logger().warn("Height optimization waiting for /odometry/filtered")

    def log_height_waiting_probe_angle(self):
        self.get_logger().warn("Height optimization waiting for /probe/angle")

    def log_height_waiting_bottom_contact(self):
        self.get_logger().info(
            "Height optimization waiting for bottom contact from /probe/angle"
        )

    def log_height_paused_manual_drive(self):
        self.get_logger().info(
            "Height optimization paused: /drive/height_allowed is false"
        )

    def log_height_bottom_contact_latched(self):
        self.get_logger().info(
            f"Height bottom contact latched: probe_angle={self.probe_angle:.2f}, "
            f"contact_angle={PROBE_CONTACT_ANGLE:.2f}, "
            f"tolerance={PROBE_CONTACT_TOLERANCE:.2f}"
        )

    def log_height_bottom_contact_recovery_start(
        self,
        first_target_down_mm,
        pre_contact_score,
        pre_contact_ekf_speed,
        sample_count,
    ):
        self.get_logger().info(
            f"Height bottom-contact recovery starts: "
            f"base_down={self.height_current_down_mm:.2f} mm "
            f"first_target_down={first_target_down_mm:.2f} mm "
            f"pre_contact_avg={pre_contact_score:.4f} "
            f"pre_contact_ekf={pre_contact_ekf_speed:.4f} m/s "
            f"samples={sample_count}"
        )

    def log_height_initial_recovery_triggered(
        self,
        avg_hold_score,
        avg_hold_ekf_speed,
    ):
        self.get_logger().info(
            f"Height initial recovery triggered: hold_ref_ekf="
            f"{self.height_hold_reference_ekf_speed:.4f} m/s, "
            f"hold_avg_ekf={avg_hold_ekf_speed:.4f} m/s, "
            f"hold_avg_traction={avg_hold_score:.4f}"
        )

    def log_height_hold_reference_raised(self):
        self.get_logger().info(
            f"Height hold EKF reference raised: "
            f"down={self.height_hold_down_mm:.2f} mm "
            f"ekf={self.height_hold_reference_ekf_speed:.4f} m/s "
            f"traction={self.height_hold_reference_score:.4f}"
        )

    def log_height_recovery_triggered(
        self,
        drop,
        drop_threshold,
        avg_hold_score,
        avg_hold_ekf_speed,
    ):
        self.get_logger().info(
            f"Height recovery triggered: ekf_drop={drop:.4f} m/s >= "
            f"{drop_threshold:.4f} m/s, "
            f"hold_ref_ekf={self.height_hold_reference_ekf_speed:.4f} m/s, "
            f"hold_avg_ekf={avg_hold_ekf_speed:.4f} m/s, "
            f"hold_avg_traction={avg_hold_score:.4f}"
        )

    def log_height_recovery_move(self, target_down_mm):
        self.get_logger().info(
            f"[HEIGHT RECOVERY MOVE] target_down={target_down_mm:.2f} mm"
        )

    def log_height_recovery_measuring(self):
        self.get_logger().info(
            f"[HEIGHT RECOVERY MEASURING] down={self.height_current_down_mm:.2f} mm"
        )

    def log_height_recovery_measured(self, avg_score, avg_ekf_speed):
        self.get_logger().info(
            f"[HEIGHT RECOVERY MEASURED] down={self.height_current_down_mm:.2f} mm "
            f"avg_traction={avg_score:.4f} avg_ekf={avg_ekf_speed:.4f} m/s"
        )

    def log_height_recovery_invalid(self, base_down_mm):
        self.get_logger().info(
            f"[HEIGHT RECOVERY INVALID] all candidate EKF speeds are zero; "
            f"keeping down={base_down_mm:.2f} mm"
        )

    def log_height_recovery_result(
        self,
        result,
        selected_down_mm,
        selected_score,
        selected_ekf_speed,
        ekf_gain,
    ):
        self.get_logger().info(
            f"[HEIGHT RECOVERY {result}] selected_down={selected_down_mm:.2f} mm "
            f"selected_score={selected_score:.4f} "
            f"selected_ekf={selected_ekf_speed:.4f} m/s "
            f"degraded_score={self.height_recovery_degraded_score:.4f} "
            f"degraded_ekf={self.height_recovery_degraded_ekf_speed:.4f} m/s "
            f"ekf_gain={ekf_gain:.4f} m/s"
        )

    def log_height_hold_reference_set(self, selected_down_mm):
        self.get_logger().info(
            f"Height hold EKF reference set: down={selected_down_mm:.2f} mm "
            f"ekf={self.height_hold_reference_ekf_speed:.4f} m/s "
            f"traction={self.height_hold_reference_score:.4f}"
        )

    def log_height_post_recovery_check(self):
        self.get_logger().info(
            f"[HEIGHT POST RECOVERY CHECK] down={self.height_current_down_mm:.2f} mm"
        )

    def log_height_post_recovery_result(self, avg_score, avg_ekf_speed, drop, drop_threshold):
        self.get_logger().info(
            f"[HEIGHT POST RECOVERY RESULT] avg_traction={avg_score:.4f} "
            f"avg_ekf={avg_ekf_speed:.4f} m/s "
            f"hold_ref_traction={self.height_hold_reference_score:.4f} "
            f"hold_ref_ekf={self.height_hold_reference_ekf_speed:.4f} m/s "
            f"ekf_drop={drop:.4f} m/s "
            f"threshold={drop_threshold:.4f} m/s"
        )

    def log_height_dataset_waiting_fresh_sample(self):
        self.get_logger().debug("Height dataset control waiting for fresh traction sample")

    def log_height_dataset_no_safe_candidate(self):
        self.get_logger().warn("Height dataset control has no safe random candidate")

    def log_height_dataset_move(self, target_down_mm, candidate_index, candidate_count):
        self.get_logger().info(
            f"[HEIGHT DATASET RANDOM MOVE] target_down={target_down_mm:.2f} mm "
            f"candidate={candidate_index}/{candidate_count}"
        )

    def log_height_dataset_measuring(self):
        self.get_logger().info(
            f"[HEIGHT DATASET MEASURING] down={self.height_current_down_mm:.2f} mm"
        )

    def log_height_dataset_measured(self, avg_score, avg_ekf_speed):
        self.get_logger().info(
            f"[HEIGHT DATASET MEASURED] down={self.height_current_down_mm:.2f} mm "
            f"avg_traction={avg_score:.4f} avg_ekf={avg_ekf_speed:.4f} m/s"
        )

    def log_dxl_exception(self, context, dxl_id, address, exc):
        self.get_logger().warn(
            f"{context} exception for ID {dxl_id} addr {address}: {exc}"
        )

    def log_dxl_comm_failed(self, context, dxl_id, address, dxl_comm_result):
        self.get_logger().warn(
            f"{context} failed for ID {dxl_id} addr {address}: "
            f"{self.packet_handler.getTxRxResult(dxl_comm_result)}"
        )

    def log_dxl_error(self, context, dxl_id, address, dxl_error):
        self.get_logger().warn(
            f"{context} error for ID {dxl_id} addr {address}: "
            f"{self.packet_handler.getRxPacketError(dxl_error)}"
        )

    def log_height_position_add_param_failed(self, dxl_id):
        self.get_logger().warn(f"Height position addParam failed for ID {dxl_id}")

    def log_height_position_sync_write_failed(self, dxl_comm_result):
        self.get_logger().warn(
            "Height position sync write failed: "
            f"{self.packet_handler.getTxRxResult(dxl_comm_result)}"
        )

    def log_height_position_sync_write_exception(self, exc):
        self.get_logger().warn(f"Height position sync write exception: {exc}")

    def log_height_direct_goal_exception(self, context, dxl_id, position, exc):
        self.get_logger().warn(
            f"{context}: direct height goal write exception for ID {dxl_id} "
            f"target {position}: {exc}"
        )

    def log_height_direct_goal_failed(self, context, dxl_id, position, dxl_comm_result):
        self.get_logger().warn(
            f"{context}: direct height goal write failed for ID {dxl_id} "
            f"target {position}: "
            f"{self.packet_handler.getTxRxResult(dxl_comm_result)}"
        )

    def log_height_direct_goal_error(self, context, dxl_id, position, dxl_error):
        self.get_logger().warn(
            f"{context}: direct height goal write error for ID {dxl_id} "
            f"target {position}: "
            f"{self.packet_handler.getRxPacketError(dxl_error)}"
        )

    def log_height_position_read_fallback(self, dxl_id):
        self.get_logger().warn(
            f"Height position read failed for ID {dxl_id}; using target position"
        )

    def log_height_goal_mismatch(self, context, dxl_id, goal_pos, target_pos):
        self.get_logger().warn(
            f"{context}: ID {dxl_id} goal register {goal_pos} "
            f"!= target {target_pos}"
        )

    def log_height_goal_recovered(self, context, dxl_id, target_pos):
        self.get_logger().info(
            f"{context}: ID {dxl_id} direct goal write recovered "
            f"target {target_pos}"
        )

    def log_height_goal_still_mismatch(self, context, dxl_id, goal_pos, target_pos):
        self.get_logger().warn(
            f"{context}: ID {dxl_id} goal register still {goal_pos} "
            f"after direct write target {target_pos}"
        )

    def log_height_wait_timeout(self, context, target_positions, last_positions):
        self.get_logger().warn(
            f"{context}: timeout waiting for height positions; "
            f"target {self.height_positions_summary(target_positions)} "
            f"present {self.height_positions_summary(last_positions)}"
        )

    def log_height_move_reached(self, context, down_mm, target_positions, present_positions):
        self.get_logger().info(
            f"{context}: height reached down={down_mm:.2f} mm "
            f"target {self.height_positions_summary(target_positions)} "
            f"present {self.height_positions_summary(present_positions)}"
        )

    def log_height_move_retry(self, context, attempt, down_mm):
        self.get_logger().warn(
            f"{context}: retry {attempt + 1}/{HEIGHT_INITIALIZE_ATTEMPTS} "
            f"for down={down_mm:.2f} mm"
        )

    def log_height_move_verify_failed(self, context, down_mm, target_positions):
        self.get_logger().warn(
            f"{context}: failed to verify height move to down={down_mm:.2f} mm "
            f"target {self.height_positions_summary(target_positions)}"
        )

    # -------------------------------------------------------------------------
    # Wheel velocity gain setup pid
    # -------------------------------------------------------------------------
    def write_velocity_gains(self):
        gain_data = [
            DXL_LOBYTE(self.velocity_i_gain),
            DXL_HIBYTE(self.velocity_i_gain),
            DXL_LOBYTE(self.velocity_p_gain),
            DXL_HIBYTE(self.velocity_p_gain),
        ]  # Dynamixel velocity I/P gain write 데이터

        self.groupSyncWriteVelocityGains.clearParam()
        for dxl_id in DXL_ALL_IDS:
            if not self.groupSyncWriteVelocityGains.addParam(dxl_id, gain_data):
                self.log_velocity_gain_add_param_failed(dxl_id)

        dxl_comm_result = self.groupSyncWriteVelocityGains.txPacket()  # gain sync write 결과
        if dxl_comm_result != COMM_SUCCESS:
            self.log_velocity_gain_sync_write_failed(dxl_comm_result)

        self.groupSyncWriteVelocityGains.clearParam()

    # -------------------------------------------------------------------------
    # AI dataset logging helpers
    # -------------------------------------------------------------------------
    def height_ai_state_snapshot(self):
        current_std_avg = (self.std_l + self.std_r) / 2.0  # 좌우 평균 전류 표준편차
        return {
            "cmd_v": self.cmd_v,
            "cmd_w": self.cmd_w,
            "cmd_v_active": abs(self.cmd_v) >= MIN_CMD_VEL,
            "height_allowed_by_drive": self.height_allowed_by_drive,
            "height_state": self.height_state,
            "height_current_down_mm": self.height_current_down_mm,
            "height_hold_down_mm": self.height_hold_down_mm,
            "height_hold_reference_score": self.height_hold_reference_score,
            "height_hold_reference_ekf_speed": self.height_hold_reference_ekf_speed,
            "height_has_hold_reference": self.height_has_hold_reference,
            "height_bottom_contact_latched": self.height_bottom_contact_latched,
            "height_recovery_base_down_mm": self.height_recovery_base_down_mm,
            "height_recovery_degraded_score": self.height_recovery_degraded_score,
            "height_recovery_degraded_ekf_speed": self.height_recovery_degraded_ekf_speed,
            "height_recovery_step_index": self.height_recovery_step_index,
            "height_recovery_target_down_mm": self.height_recovery_target_down_mm,
            "height_recovery_candidate_count": len(self.height_recovery_candidates),
            "height_recovery_candidates": list(self.height_recovery_candidates),
            "height_recovery_final_move": self.height_recovery_final_move,
            "height_recovery_invalid_return": self.height_recovery_invalid_return,
            "height_dataset_source_down_mm": self.height_dataset_source_down_mm,
            "height_dataset_target_down_mm": self.height_dataset_target_down_mm,
            "height_dataset_candidate_index": self.height_dataset_candidate_index,
            "height_dataset_candidate_count": self.height_dataset_candidate_count,
            "height_dataset_safe_candidate_count": self.height_dataset_safe_candidate_count,
            "has_filtered_odom": self.has_filtered_odom,
            "ekf_speed": self.ekf_speed,
            "wheel_odom_speed": self.wheel_odom_speed,
            "traction_efficiency": self.traction_efficiency,
            "traction_sample_ready": self.traction_sample_ready,
            "traction_sample_seq": self.traction_sample_seq,
            "wheel_speed_ready": self.wheel_odom_speed >= MIN_TRACTION_WHEEL_SPEED,
            "probe_required": HEIGHT_REQUIRE_PROBE_CONTACT,
            "has_probe_angle": self.has_probe_angle,
            "probe_angle": self.probe_angle,
            "probe_contact_detected": self.is_probe_contact_detected(),
            "current_load_l": self.current_load_l,
            "current_load_r": self.current_load_r,
            "current_std_l": self.std_l,
            "current_std_r": self.std_r,
            "current_std_avg": current_std_avg,
            "current_std_exceed_count": self.current_std_exceed_count,
            "current_rough_count": self.current_rough_count,
            "current_shock_active": self.current_shock_active,
            "current_std_baseline": self.current_std_baseline,
            "current_baseline_sample_count": self.current_baseline_sample_count,
        }

    def record_height_ai_action(self, action, **metadata):
        self.ai_dataset_logger.safe_record_action(
            action,
            self.height_ai_state_snapshot(),
            metadata,
        )

    def record_height_ai_result_if_due(self):
        self.ai_dataset_logger.safe_record_result_if_due(
            self.height_ai_state_snapshot()
        )

    def flush_height_ai_dataset_logger(self, reason):
        self.ai_dataset_logger.safe_flush_pending_results(
            self.height_ai_state_snapshot(),
            reason,
        )
        self.ai_dataset_logger.close()

    # -------------------------------------------------------------------------
    # Height optimization loop
    # -------------------------------------------------------------------------
    def height_control_loop(self):
        if abs(self.cmd_v) < MIN_CMD_VEL:
            self.height_pause_for_low_speed()
            return
        self.logged_height_paused_by_low_speed = False

        if not self.height_allowed_by_drive:
            self.height_pause_for_manual_drive()
            return

        if not self.has_filtered_odom:
            if not self.logged_waiting_for_filtered_odom:
                self.log_height_waiting_filtered_odom()
                self.logged_waiting_for_filtered_odom = True
            return

        if HEIGHT_REQUIRE_PROBE_CONTACT and not self.has_probe_angle:
            if not self.logged_waiting_for_probe_angle:
                self.log_height_waiting_probe_angle()
                self.logged_waiting_for_probe_angle = True
            return

        if HEIGHT_REQUIRE_PROBE_CONTACT and not self.height_bottom_contact_latched:
            self.height_record_pre_contact_sample()
            if self.is_probe_contact_detected():
                self.height_latch_bottom_contact()
            else:
                if not self.logged_waiting_for_bottom_contact:
                    self.log_height_waiting_bottom_contact()
                    self.logged_waiting_for_bottom_contact = True
                self.height_reset_hold_monitor()
                return

        if self.height_state == HEIGHT_STATE_IDLE:
            self.height_start_dataset_random_probe()
            return

        if self.height_state == HEIGHT_STATE_DATASET_MOVING:
            self.height_do_dataset_moving()
        elif self.height_state == HEIGHT_STATE_DATASET_MEASURING:
            self.height_do_dataset_measuring()
        elif self.height_state == HEIGHT_STATE_HOLD:
            self.height_state = HEIGHT_STATE_IDLE
        elif self.height_state == HEIGHT_STATE_RECOVERY_MOVING:
            self.height_state = HEIGHT_STATE_IDLE
        elif self.height_state == HEIGHT_STATE_RECOVERY_MEASURING:
            self.height_state = HEIGHT_STATE_IDLE
        elif self.height_state == HEIGHT_STATE_POST_RECOVERY_CHECK:
            self.height_state = HEIGHT_STATE_IDLE

    def height_clear_pause_measurements(self):
        if self.height_state == HEIGHT_STATE_RECOVERY_MEASURING:
            self.height_state = HEIGHT_STATE_RECOVERY_MOVING
        elif self.height_state == HEIGHT_STATE_POST_RECOVERY_CHECK:
            self.height_state = HEIGHT_STATE_HOLD
        elif self.height_state in (
            HEIGHT_STATE_DATASET_MOVING,
            HEIGHT_STATE_DATASET_MEASURING,
        ):
            self.height_state = HEIGHT_STATE_IDLE

        self.height_reset_hold_monitor()
        self.pre_contact_score_samples.clear()
        self.pre_contact_ekf_samples.clear()
        self.height_recovery_score_samples = []
        self.height_recovery_ekf_samples = []
        self.height_recovery_measure_start = None
        self.height_post_recovery_score_samples = []
        self.height_post_recovery_ekf_samples = []
        self.height_post_recovery_measure_start = None
        self.height_dataset_score_samples = []
        self.height_dataset_ekf_samples = []
        self.height_dataset_measure_start = None

    def height_pause_for_low_speed(self):
        if not self.logged_height_paused_by_low_speed:
            self.log_height_paused_low_speed()
            self.logged_height_paused_by_low_speed = True
            self.record_height_ai_action("height_pause_low_speed")

        self.height_clear_pause_measurements()

    def height_pause_for_manual_drive(self):
        if not self.logged_height_paused_by_drive:
            self.log_height_paused_manual_drive()
            self.logged_height_paused_by_drive = True
            self.record_height_ai_action("height_pause_manual_drive")

        self.height_clear_pause_measurements()

    # -------------------------------------------------------------------------
    # Height optimization steps
    # -------------------------------------------------------------------------
    def is_probe_contact_detected(self):
        return abs(self.probe_angle - PROBE_CONTACT_ANGLE) <= PROBE_CONTACT_TOLERANCE

    def height_latch_bottom_contact(self):
        if self.height_bottom_contact_latched:
            return
        self.height_bottom_contact_latched = True
        self.logged_waiting_for_bottom_contact = False
        self.log_height_bottom_contact_latched()

    def update_traction_feedback_sample(self, current_time):
        self.traction_efficiency = self.calculate_traction_efficiency()
        self.traction_sample_ekf_speed = self.ekf_speed
        if (
            self.has_filtered_odom
            and self.wheel_odom_speed >= MIN_TRACTION_WHEEL_SPEED
        ):
            self.traction_sample_ready = True
            self.traction_sample_stamp = current_time
            self.traction_sample_seq += 1
            return

        self.traction_sample_ready = False
        self.traction_sample_stamp = None

    def height_current_traction_sample(self):
        if not self.traction_sample_ready or self.traction_sample_stamp is None:
            return None

        sample_age = (
            self.get_clock().now() - self.traction_sample_stamp
        ).nanoseconds / 1e9
        if sample_age < 0.0 or sample_age > (CONTROL_DT + HEIGHT_CONTROL_DT):
            return None

        return self.traction_efficiency, self.traction_sample_ekf_speed

    def height_append_fresh_traction_sample(self, score_samples, ekf_samples):
        if self.traction_sample_seq == self.height_last_traction_sample_seq:
            return False

        sample = self.height_current_traction_sample()
        if sample is None:
            return False

        traction_score, ekf_speed = sample
        score_samples.append(traction_score)
        ekf_samples.append(ekf_speed)
        self.height_last_traction_sample_seq = self.traction_sample_seq
        return True

    def height_record_pre_contact_sample(self):
        if not self.height_append_fresh_traction_sample(
            self.pre_contact_score_samples,
            self.pre_contact_ekf_samples,
        ):
            return

    def height_dataset_candidate_down_mms(self):
        current_down_mm = self.height_current_down_mm  # 현재 높이 action 기준점
        candidates = []

        if HEIGHT_DATASET_INCLUDE_HOLD:
            candidates.append(current_down_mm)

        for step in range(1, HEIGHT_RECOVERY_MAX_STEPS + 1):
            candidates.append(current_down_mm + step * HEIGHT_RECOVERY_STEP_MM)

        candidates.append(current_down_mm - HEIGHT_RECOVERY_STEP_MM)

        unique_candidates = []
        seen = set()
        for candidate in candidates:
            target_down_mm = self.clamp_height_down_mm(candidate)
            key = round(target_down_mm, 6)
            if key in seen:
                continue
            seen.add(key)
            unique_candidates.append(target_down_mm)
        return unique_candidates

    def height_dataset_candidate_reject_reason(self, target_down_mm):
        delta_down_mm = target_down_mm - self.height_current_down_mm
        if abs(delta_down_mm) > HEIGHT_DATASET_MAX_ABS_DELTA_MM:
            return "delta_exceeds_limit"
        if not HEIGHT_DATASET_INCLUDE_HOLD and abs(delta_down_mm) <= 1e-9:
            return "hold_candidate_disabled"
        if self.wheel_odom_speed < MIN_TRACTION_WHEEL_SPEED:
            return "wheel_speed_too_low"
        if self.height_current_traction_sample() is None:
            return "traction_sample_not_ready"
        if not self.height_allowed_by_drive:
            return "height_not_allowed_by_drive"
        if (
            HEIGHT_DATASET_REJECT_DOWNWARD_ON_CURRENT_SHOCK
            and self.current_shock_active
            and delta_down_mm > 0.0
        ):
            return "current_shock_blocks_downward_move"
        return None

    def height_select_random_dataset_candidate(self):
        candidates = self.height_dataset_candidate_down_mms()
        safe_candidates = []
        for candidate_index, target_down_mm in enumerate(candidates, start=1):
            reason = self.height_dataset_candidate_reject_reason(target_down_mm)
            if reason is None:
                safe_candidates.append((candidate_index, target_down_mm))

        self.height_dataset_candidate_count = len(candidates)
        self.height_dataset_safe_candidate_count = len(safe_candidates)
        if not safe_candidates:
            return None, 0, len(candidates), 0

        candidate_index, target_down_mm = random.choice(safe_candidates)
        return (
            target_down_mm,
            candidate_index,
            len(candidates),
            len(safe_candidates),
        )

    def height_start_dataset_random_probe(self):
        if self.height_current_traction_sample() is None:
            self.log_height_dataset_waiting_fresh_sample()
            return

        (
            target_down_mm,
            candidate_index,
            candidate_count,
            safe_candidate_count,
        ) = self.height_select_random_dataset_candidate()
        if target_down_mm is None:
            self.log_height_dataset_no_safe_candidate()
            return

        source_down_mm = self.height_current_down_mm
        delta_down_mm = target_down_mm - source_down_mm
        abs_delta_mm = abs(delta_down_mm)
        if abs(delta_down_mm) <= 1e-9:
            direction = 0.0
        else:
            direction = 1.0 if delta_down_mm > 0.0 else -1.0

        self.height_dataset_source_down_mm = source_down_mm
        self.height_dataset_target_down_mm = target_down_mm
        self.height_dataset_candidate_index = candidate_index
        self.height_dataset_candidate_count = candidate_count
        self.height_dataset_safe_candidate_count = safe_candidate_count
        self.height_dataset_score_samples = []
        self.height_dataset_ekf_samples = []
        self.height_dataset_measure_start = None
        self.height_current_down_mm = target_down_mm
        self.write_height_down_mm(self.height_current_down_mm)
        self.height_state = HEIGHT_STATE_DATASET_MOVING
        self.log_height_dataset_move(target_down_mm, candidate_index, candidate_count)
        self.record_height_ai_action(
            "height_dataset_random_probe_move",
            target_down_mm=target_down_mm,
            base_down_mm=source_down_mm,
            candidate_index=candidate_index,
            candidate_count=candidate_count,
            safe_candidate_count=safe_candidate_count,
            height_command_from_down_mm=source_down_mm,
            height_command_target_down_mm=target_down_mm,
            height_command_delta_down_mm=delta_down_mm,
            height_command_abs_delta_mm=abs_delta_mm,
            height_command_direction=direction,
            height_command_executed=True,
            height_command_name="height_dataset_random_probe_move",
            height_command_source="runtime_random",
        )

    def height_do_dataset_moving(self):
        if self.height_position_error_ticks(self.height_current_down_mm) > HEIGHT_POSITION_TOLERANCE_TICKS:
            return

        self.height_dataset_score_samples = []
        self.height_dataset_ekf_samples = []
        self.height_dataset_measure_start = None
        self.height_state = HEIGHT_STATE_DATASET_MEASURING
        self.log_height_dataset_measuring()

    def height_do_dataset_measuring(self):
        current_time = self.get_clock().now()
        if not self.height_append_fresh_traction_sample(
            self.height_dataset_score_samples,
            self.height_dataset_ekf_samples,
        ):
            return

        if self.height_dataset_measure_start is None:
            self.height_dataset_measure_start = current_time

        elapsed = (
            current_time - self.height_dataset_measure_start
        ).nanoseconds / 1e9
        if elapsed < HEIGHT_DATASET_RESULT_WINDOW_SEC:
            return

        avg_score = self.height_average_traction(self.height_dataset_score_samples)
        avg_ekf_speed = self.height_average_traction(self.height_dataset_ekf_samples)
        self.log_height_dataset_measured(avg_score, avg_ekf_speed)
        self.record_height_ai_result_if_due()
        self.height_dataset_score_samples = []
        self.height_dataset_ekf_samples = []
        self.height_dataset_measure_start = None
        self.height_state = HEIGHT_STATE_IDLE

    def height_start_bottom_contact_recovery(self):
        sample_count = len(self.pre_contact_score_samples)  # 접촉 전 모아둔 샘플 수
        if sample_count > 0:
            pre_contact_score = self.height_average_traction(
                self.pre_contact_score_samples
            )  # 접촉 전 평균 traction 점수
            pre_contact_ekf_speed = self.height_average_traction(
                self.pre_contact_ekf_samples
            )  # 접촉 전 평균 EKF 속도
        else:
            current_sample = self.height_current_traction_sample()
            if current_sample is None:
                pre_contact_score = 0.0
                pre_contact_ekf_speed = 0.0
            else:
                pre_contact_score, pre_contact_ekf_speed = current_sample

        self.height_hold_down_mm = self.height_current_down_mm
        self.height_hold_reference_score = 0.0
        self.height_hold_reference_ekf_speed = 0.0
        self.height_has_hold_reference = True
        self.pre_contact_score_samples.clear()
        self.pre_contact_ekf_samples.clear()

        first_target_down_mm = self.clamp_height_down_mm(
            self.height_current_down_mm + HEIGHT_RECOVERY_STEP_MM
        )  # 첫 recovery 후보 높이
        self.log_height_bottom_contact_recovery_start(
            first_target_down_mm,
            pre_contact_score,
            pre_contact_ekf_speed,
            sample_count,
        )
        self.height_start_recovery(
            pre_contact_score,
            pre_contact_ekf_speed,
            include_base_candidate=False,
            recovery_reason="bottom_contact",
        )

    def height_do_hold(self):
        if self.wheel_odom_speed < MIN_TRACTION_WHEEL_SPEED:
            self.height_reset_hold_monitor()
            return

        if self.height_hold_measure_start is None:
            self.height_hold_score_samples = []
            self.height_hold_ekf_samples = []

        current_time = self.get_clock().now()
        if not self.height_append_fresh_traction_sample(
            self.height_hold_score_samples,
            self.height_hold_ekf_samples,
        ):
            return

        if self.height_hold_measure_start is None:
            self.height_hold_measure_start = current_time

        # HOLD 측정 경과 시간
        elapsed = (current_time - self.height_hold_measure_start).nanoseconds / 1e9
        if elapsed < HEIGHT_HOLD_CHECK_TIME:
            return

        avg_hold_score = self.height_average_traction(
            self.height_hold_score_samples
        )  # HOLD 평균 traction
        avg_hold_ekf_speed = self.height_average_traction(
            self.height_hold_ekf_samples
        )  # HOLD 평균 EKF 속도
        self.height_reset_hold_monitor()

        if not self.height_has_hold_reference:
            self.height_hold_down_mm = self.height_current_down_mm
            if avg_hold_score > PRE_CONTACT_TRACTION_THRESHOLD:
                return

            self.height_hold_reference_score = avg_hold_score
            self.height_hold_reference_ekf_speed = avg_hold_ekf_speed
            self.height_has_hold_reference = True
            self.log_height_initial_recovery_triggered(
                avg_hold_score,
                avg_hold_ekf_speed,
            )
            self.height_start_recovery(
                avg_hold_score,
                avg_hold_ekf_speed,
                recovery_reason="initial_low_traction",
            )
            return

        if avg_hold_ekf_speed > self.height_hold_reference_ekf_speed:
            self.height_hold_reference_score = avg_hold_score
            self.height_hold_reference_ekf_speed = avg_hold_ekf_speed
            self.height_hold_down_mm = self.height_current_down_mm
            self.log_height_hold_reference_raised()
            return

        drop = self.height_hold_reference_ekf_speed - avg_hold_ekf_speed  # 기준 대비 EKF 속도 저하량
        drop_threshold = HEIGHT_EKF_SPEED_DROP_DELTA  # recovery 시작 EKF 속도 저하 기준
        if drop >= drop_threshold:
            self.log_height_recovery_triggered(
                drop,
                drop_threshold,
                avg_hold_score,
                avg_hold_ekf_speed,
            )
            self.height_start_recovery(
                avg_hold_score,
                avg_hold_ekf_speed,
                recovery_reason="hold_ekf_drop",
            )

    def height_start_recovery(
        self,
        degraded_score,
        degraded_ekf_speed=None,
        include_base_candidate=True,
        recovery_reason="hold_ekf_drop",
    ):
        if degraded_ekf_speed is None:
            degraded_ekf_speed = self.ekf_speed  # 현재 EKF 속도를 저하 기준으로 사용
        self.height_recovery_base_down_mm = self.height_current_down_mm
        self.height_recovery_degraded_score = degraded_score
        self.height_recovery_degraded_ekf_speed = degraded_ekf_speed
        self.height_recovery_step_index = 0
        self.height_recovery_target_down_mm = self.height_current_down_mm
        self.height_recovery_candidates = []
        if include_base_candidate:
            self.height_recovery_candidates.append(
                (
                    self.height_recovery_base_down_mm,
                    degraded_score,
                    degraded_ekf_speed,
                )
            )
        self.height_recovery_score_samples = []
        self.height_recovery_ekf_samples = []
        self.height_recovery_measure_start = None
        self.height_recovery_final_move = False
        self.height_recovery_invalid_return = False
        self.height_reset_hold_monitor()
        self.record_height_ai_action(
            "height_recovery_start",
            recovery_reason=recovery_reason,
            degraded_score=degraded_score,
            degraded_ekf_speed=degraded_ekf_speed,
            base_down_mm=self.height_recovery_base_down_mm,
            include_base_candidate=include_base_candidate,
        )
        self.height_move_to_next_recovery_candidate()

    def height_move_to_next_recovery_candidate(self):
        measured_down = {
            round(candidate[0], 6)
            for candidate in self.height_recovery_candidates
        }  # 이미 측정한 후보 높이
        candidate_down_mms = self.height_recovery_candidate_down_mms()  # recovery 후보 높이들

        while self.height_recovery_step_index < len(candidate_down_mms):
            target_down_mm = self.clamp_height_down_mm(
                candidate_down_mms[self.height_recovery_step_index]
            )  # 다음 recovery 후보 높이
            self.height_recovery_step_index += 1
            if round(target_down_mm, 6) in measured_down:
                continue

            self.height_recovery_target_down_mm = target_down_mm
            self.height_current_down_mm = target_down_mm
            self.write_height_down_mm(self.height_current_down_mm)
            self.height_recovery_final_move = False
            self.height_state = HEIGHT_STATE_RECOVERY_MOVING
            self.log_height_recovery_move(target_down_mm)
            self.record_height_ai_action(
                "height_recovery_candidate_move",
                target_down_mm=target_down_mm,
                base_down_mm=self.height_recovery_base_down_mm,
                candidate_index=self.height_recovery_step_index,
            )
            return

        self.height_finish_recovery_cycle()

    def height_recovery_candidate_down_mms(self):
        return recovery_candidate_down_mms_value(
            self.height_recovery_base_down_mm,
            HEIGHT_MAX_DOWN_MM,
            HEIGHT_RECOVERY_STEP_MM,
            HEIGHT_RECOVERY_MAX_STEPS,
        )

    def height_do_recovery_moving(self):
        if self.height_position_error_ticks(self.height_current_down_mm) > HEIGHT_POSITION_TOLERANCE_TICKS:
            return

        if self.height_recovery_final_move:
            self.height_recovery_final_move = False
            self.height_start_post_recovery_check()
            return

        if self.height_recovery_invalid_return:
            self.height_recovery_invalid_return = False
            self.height_recovery_score_samples = []
            self.height_recovery_ekf_samples = []
            self.height_recovery_measure_start = None
            self.height_state = HEIGHT_STATE_HOLD
            self.height_reset_hold_monitor()
            return

        self.height_recovery_score_samples = []
        self.height_recovery_ekf_samples = []
        self.height_recovery_measure_start = None
        self.height_state = HEIGHT_STATE_RECOVERY_MEASURING
        self.log_height_recovery_measuring()

    def height_do_recovery_measuring(self):
        current_time = self.get_clock().now()
        if not self.height_append_fresh_traction_sample(
            self.height_recovery_score_samples,
            self.height_recovery_ekf_samples,
        ):
            return

        if self.height_recovery_measure_start is None:
            self.height_recovery_measure_start = current_time

        # recovery 측정 경과 시간
        elapsed = (current_time - self.height_recovery_measure_start).nanoseconds / 1e9
        if elapsed < MEASURE_TIME:
            return

        avg_score = self.height_average_traction(
            self.height_recovery_score_samples
        )  # recovery 후보 평균 traction
        avg_ekf_speed = self.height_average_traction(
            self.height_recovery_ekf_samples
        )  # recovery 후보 평균 EKF 속도
        self.height_recovery_candidates.append(
            (self.height_current_down_mm, avg_score, avg_ekf_speed)
        )
        self.log_height_recovery_measured(avg_score, avg_ekf_speed)
        self.height_move_to_next_recovery_candidate()

    def height_finish_recovery_cycle(self):
        selection = select_recovery_candidate(
            self.height_recovery_candidates,
            self.height_recovery_base_down_mm,
            self.height_recovery_degraded_ekf_speed,
            HEIGHT_RECOVERY_EKF_TIE_DELTA,
            HEIGHT_RECOVERY_SELECTION_TIE_DELTA,
        )  # recovery 후보 중 선택 결과
        if selection.invalid:
            base_down_mm = selection.selected_down_mm  # 유효 후보가 없을 때 복귀할 기준 높이
            self.log_height_recovery_invalid(base_down_mm)
            self.record_height_ai_action(
                "height_recovery_invalid_return",
                selected_down_mm=base_down_mm,
                degraded_ekf_speed=self.height_recovery_degraded_ekf_speed,
                candidate_count=len(self.height_recovery_candidates),
            )
            self.height_hold_down_mm = base_down_mm
            self.height_hold_reference_score = 0.0
            self.height_hold_reference_ekf_speed = 0.0
            self.height_has_hold_reference = False
            self.height_current_down_mm = base_down_mm
            self.write_height_down_mm(self.height_current_down_mm)
            self.height_recovery_invalid_return = True
            self.height_recovery_final_move = False
            self.height_state = HEIGHT_STATE_RECOVERY_MOVING
            return

        selected_down_mm = selection.selected_down_mm  # 선택된 recovery 높이
        selected_score = selection.selected_score  # 선택된 후보 traction 점수
        selected_ekf_speed = selection.selected_ekf_speed  # 선택된 후보 EKF 속도
        ekf_gain = selection.ekf_gain  # recovery 전후 EKF 속도 개선량
        result = selection.result  # recovery 개선 여부 문자열

        self.log_height_recovery_result(
            result,
            selected_down_mm,
            selected_score,
            selected_ekf_speed,
            ekf_gain,
        )
        self.record_height_ai_action(
            "height_recovery_select",
            selected_down_mm=selected_down_mm,
            selected_score=selected_score,
            selected_ekf_speed=selected_ekf_speed,
            ekf_gain=ekf_gain,
            result=result,
            candidate_count=len(self.height_recovery_candidates),
        )

        self.height_hold_down_mm = selected_down_mm
        self.height_hold_reference_score = selected_score
        self.height_hold_reference_ekf_speed = selected_ekf_speed
        self.height_has_hold_reference = True
        self.log_height_hold_reference_set(selected_down_mm)

        self.height_current_down_mm = selected_down_mm
        self.write_height_down_mm(self.height_current_down_mm)
        self.height_recovery_final_move = True
        self.height_state = HEIGHT_STATE_RECOVERY_MOVING

    def height_start_post_recovery_check(self):
        self.height_post_recovery_score_samples = []
        self.height_post_recovery_ekf_samples = []
        self.height_post_recovery_measure_start = None
        self.height_state = HEIGHT_STATE_POST_RECOVERY_CHECK
        self.log_height_post_recovery_check()

    def height_do_post_recovery_check(self):
        current_time = self.get_clock().now()
        if not self.height_append_fresh_traction_sample(
            self.height_post_recovery_score_samples,
            self.height_post_recovery_ekf_samples,
        ):
            return

        if self.height_post_recovery_measure_start is None:
            self.height_post_recovery_measure_start = current_time

        elapsed = (
            current_time - self.height_post_recovery_measure_start
        ).nanoseconds / 1e9  # recovery 후 확인 경과 시간
        if elapsed < HEIGHT_POST_RECOVERY_CHECK_TIME:
            return

        avg_score = self.height_average_traction(
            self.height_post_recovery_score_samples
        )  # recovery 후 평균 traction
        avg_ekf_speed = self.height_average_traction(
            self.height_post_recovery_ekf_samples
        )  # recovery 후 평균 EKF 속도
        if avg_ekf_speed > self.height_hold_reference_ekf_speed:
            self.height_hold_reference_score = avg_score
            self.height_hold_reference_ekf_speed = avg_ekf_speed

        drop = self.height_hold_reference_ekf_speed - avg_ekf_speed  # recovery 후에도 남은 EKF 속도 저하량
        drop_threshold = HEIGHT_EKF_SPEED_DROP_DELTA  # 추가 recovery 기준
        self.log_height_post_recovery_result(
            avg_score,
            avg_ekf_speed,
            drop,
            drop_threshold,
        )

        self.height_post_recovery_score_samples = []
        self.height_post_recovery_ekf_samples = []
        self.height_post_recovery_measure_start = None
        if drop >= drop_threshold:
            self.record_height_ai_action(
                "height_post_recovery_repeat",
                avg_score=avg_score,
                avg_ekf_speed=avg_ekf_speed,
                drop=drop,
                drop_threshold=drop_threshold,
            )
            self.height_start_recovery(
                avg_score,
                avg_ekf_speed,
                recovery_reason="post_recovery_drop",
            )
            return

        self.record_height_ai_action(
            "height_post_recovery_hold",
            avg_score=avg_score,
            avg_ekf_speed=avg_ekf_speed,
            drop=drop,
            drop_threshold=drop_threshold,
        )
        self.height_state = HEIGHT_STATE_HOLD
        self.height_reset_hold_monitor()

    def height_reset_hold_monitor(self):
        self.height_hold_score_samples = []
        self.height_hold_ekf_samples = []
        self.height_hold_measure_start = None

    def height_average_traction(self, values):
        if not values:
            return 0.0

        sample_count = len(values)  # traction 평균 계산에 쓸 샘플 수
        if sample_count < HEIGHT_TRACTION_MIN_TRIM_SAMPLES:
            return self.average(values)

        sorted_values = sorted(values)  # 양끝값 제거를 위한 정렬 샘플
        trim_count = max(1, int(round(sample_count * HEIGHT_TRACTION_TRIM_RATIO)))  # 양쪽에서 버릴 샘플 수
        if trim_count * 2 >= sample_count:
            return self.average(sorted_values)

        trimmed_values = sorted_values[trim_count:-trim_count]  # 이상값을 제거한 샘플
        return self.average(trimmed_values)

    def height_reset_search(self, reason="reset_search"):
        self.record_height_ai_action("height_reset_search", reason=reason)
        self.height_state = HEIGHT_STATE_IDLE
        self.height_current_down_mm = HEIGHT_INITIAL_DOWN_MM
        self.height_hold_down_mm = HEIGHT_INITIAL_DOWN_MM
        self.height_hold_reference_score = 0.0
        self.height_hold_reference_ekf_speed = 0.0
        self.height_has_hold_reference = False
        self.pre_contact_score_samples.clear()
        self.pre_contact_ekf_samples.clear()
        self.height_hold_score_samples = []
        self.height_hold_ekf_samples = []
        self.height_hold_measure_start = None
        self.height_recovery_base_down_mm = HEIGHT_INITIAL_DOWN_MM
        self.height_recovery_degraded_score = 0.0
        self.height_recovery_degraded_ekf_speed = 0.0
        self.height_recovery_step_index = 0
        self.height_recovery_target_down_mm = HEIGHT_INITIAL_DOWN_MM
        self.height_recovery_candidates = []
        self.height_recovery_score_samples = []
        self.height_recovery_ekf_samples = []
        self.height_recovery_measure_start = None
        self.height_recovery_final_move = False
        self.height_recovery_invalid_return = False
        self.height_post_recovery_score_samples = []
        self.height_post_recovery_ekf_samples = []
        self.height_post_recovery_measure_start = None
        self.height_dataset_source_down_mm = HEIGHT_INITIAL_DOWN_MM
        self.height_dataset_target_down_mm = HEIGHT_INITIAL_DOWN_MM
        self.height_dataset_candidate_index = 0
        self.height_dataset_candidate_count = 0
        self.height_dataset_safe_candidate_count = 0
        self.height_dataset_score_samples = []
        self.height_dataset_ekf_samples = []
        self.height_dataset_measure_start = None
        self.height_bottom_contact_latched = False
        self.logged_waiting_for_bottom_contact = False
        self.write_height_down_mm(HEIGHT_INITIAL_DOWN_MM)

    # -------------------------------------------------------------------------
    # Height Dynamixel utilities
    # -------------------------------------------------------------------------
    def write_dxl_byte(self, dxl_id, address, value, context):
        try:
            dxl_comm_result, dxl_error = self.packet_handler.write1ByteTxRx(
                self.port_handler,
                dxl_id,
                address,
                value,
            )  # 1byte register write 결과
        except Exception as exc:
            self.log_dxl_exception(context, dxl_id, address, exc)
            return False

        if dxl_comm_result != COMM_SUCCESS:
            self.log_dxl_comm_failed(context, dxl_id, address, dxl_comm_result)
            return False
        if dxl_error != 0:
            self.log_dxl_error(context, dxl_id, address, dxl_error)
            return False
        return True

    def write_dxl_4byte(self, dxl_id, address, value, context):
        try:
            dxl_comm_result, dxl_error = self.packet_handler.write4ByteTxRx(
                self.port_handler,
                dxl_id,
                address,
                int(value),
            )  # 4byte register write 결과
        except Exception as exc:
            self.log_dxl_exception(context, dxl_id, address, exc)
            return False

        if dxl_comm_result != COMM_SUCCESS:
            self.log_dxl_comm_failed(context, dxl_id, address, dxl_comm_result)
            return False
        if dxl_error != 0:
            self.log_dxl_error(context, dxl_id, address, dxl_error)
            return False
        return True

    def height_position_limits_for_id(self, dxl_id):
        return HEIGHT_POSITION_LIMITS_BY_ID.get(dxl_id, (POS_MIN, POS_MAX))

    def clamp_height_position_for_id(self, dxl_id, position):
        min_pos, max_pos = self.height_position_limits_for_id(dxl_id)
        return max(min_pos, min(int(position), max_pos))

    def write_height_position_limits(self, dxl_id):
        min_pos, max_pos = self.height_position_limits_for_id(dxl_id)
        ok = self.write_dxl_4byte(
            dxl_id,
            ADDR_MAX_POSITION_LIMIT,
            max_pos,
            "Height max position limit set",
        )
        ok = self.write_dxl_4byte(
            dxl_id,
            ADDR_MIN_POSITION_LIMIT,
            min_pos,
            "Height min position limit set",
        ) and ok
        return ok

    def clamp_height_down_mm(self, down_mm):
        return clamp_height_down_mm_value(down_mm)

    def height_ticks_for_down_mm(self, down_mm):
        return height_ticks_for_down_mm_value(down_mm)

    def write_height_down_mm(self, down_mm):
        down_mm = self.clamp_height_down_mm(down_mm)  # 허용 범위로 제한한 down 거리
        front_pos, rear_pos = self.height_ticks_for_down_mm(down_mm)  # down 거리에 대응하는 앞/뒤 tick
        self.write_height_positions(front_pos, rear_pos)
        return down_mm

    def write_height_positions(self, front_pos, rear_pos):
        ok = True  # sync write 성공 여부
        target_positions = {
            DXL_HEIGHT_FRONT_ID: self.clamp_height_position_for_id(
                DXL_HEIGHT_FRONT_ID,
                front_pos,
            ),
            DXL_HEIGHT_REAR_ID: self.clamp_height_position_for_id(
                DXL_HEIGHT_REAR_ID,
                rear_pos,
            ),
        }  # 앞/뒤 높이 모터 목표 위치

        self.groupSyncWriteHeightPosition.clearParam()
        try:
            for dxl_id in DXL_HEIGHT_IDS:
                position_data = self.int_to_bytes(target_positions[dxl_id])  # 목표 위치 byte 배열
                if not self.groupSyncWriteHeightPosition.addParam(dxl_id, position_data):
                    self.log_height_position_add_param_failed(dxl_id)
                    ok = False

            dxl_comm_result = self.groupSyncWriteHeightPosition.txPacket()  # 높이 위치 sync write 결과
            if dxl_comm_result != COMM_SUCCESS:
                self.log_height_position_sync_write_failed(dxl_comm_result)
                ok = False
        except Exception as exc:
            self.log_height_position_sync_write_exception(exc)
            ok = False
        finally:
            self.groupSyncWriteHeightPosition.clearParam()

        return ok

    def write_height_position_direct(self, dxl_id, position, context):
        position = self.clamp_height_position_for_id(
            dxl_id,
            position,
        )  # 허용 범위로 제한한 목표 위치 tick
        try:
            dxl_comm_result, dxl_error = self.packet_handler.write4ByteTxRx(
                self.port_handler,
                dxl_id,
                ADDR_GOAL_POSITION,
                position,
            )  # 개별 높이 모터 goal position write 결과
        except Exception as exc:
            self.log_height_direct_goal_exception(context, dxl_id, position, exc)
            return False

        if dxl_comm_result != COMM_SUCCESS:
            self.log_height_direct_goal_failed(
                context,
                dxl_id,
                position,
                dxl_comm_result,
            )
            return False
        if dxl_error != 0:
            self.log_height_direct_goal_error(context, dxl_id, position, dxl_error)
            return False
        return True

    def read_height_register_4byte(self, dxl_id, address, context):
        try:
            value, dxl_comm_result, dxl_error = self.packet_handler.read4ByteTxRx(
                self.port_handler,
                dxl_id,
                address,
            )  # 4byte register read 결과
        except Exception as exc:
            self.log_dxl_exception(context, dxl_id, address, exc)
            return None

        if dxl_comm_result != COMM_SUCCESS:
            self.log_dxl_comm_failed(context, dxl_id, address, dxl_comm_result)
            return None
        if dxl_error != 0:
            self.log_dxl_error(context, dxl_id, address, dxl_error)
            return None
        return value

    def read_height_position_strict(self, dxl_id, context):
        pos = self.read_height_register_4byte(
            dxl_id,
            ADDR_PRESENT_POSITION,
            context,
        )  # 현재 위치 raw register 값
        if pos is None:
            return None
        return self.signed_value(pos, SIGNED_32BIT_MAX, UNSIGNED_32BIT_MAX)

    def read_height_goal_position(self, dxl_id, context):
        pos = self.read_height_register_4byte(
            dxl_id,
            ADDR_GOAL_POSITION,
            context,
        )  # 목표 위치 raw register 값
        if pos is None:
            return None
        return int(pos)

    def read_height_position(self, dxl_id, fallback_pos):
        pos = self.read_height_position_strict(dxl_id, "Height position read")
        if pos is None:
            self.log_height_position_read_fallback(dxl_id)
            return int(fallback_pos)
        return pos

    def height_target_positions_for_down_mm(self, down_mm):
        front_pos, rear_pos = self.height_ticks_for_down_mm(down_mm)  # down 거리에 대응하는 앞/뒤 tick
        return {
            DXL_HEIGHT_FRONT_ID: front_pos,
            DXL_HEIGHT_REAR_ID: rear_pos,
        }

    def height_goal_positions_match(self, target_positions, context):
        ok = True  # goal register가 목표와 일치하는지 여부
        for dxl_id in DXL_HEIGHT_IDS:
            target_pos = target_positions[dxl_id]  # 해당 높이 모터 목표 위치
            goal_pos = self.read_height_goal_position(dxl_id, context)  # 실제 goal register 값
            if goal_pos is None:
                ok = False
                continue
            if goal_pos != target_pos:
                self.log_height_goal_mismatch(context, dxl_id, goal_pos, target_pos)
                if not self.write_height_position_direct(dxl_id, target_pos, context):
                    ok = False
                    continue

                goal_pos = self.read_height_goal_position(dxl_id, context)
                if goal_pos == target_pos:
                    self.log_height_goal_recovered(context, dxl_id, target_pos)
                    continue

                self.log_height_goal_still_mismatch(
                    context,
                    dxl_id,
                    goal_pos,
                    target_pos,
                )
                ok = False
        return ok

    def height_positions_reached(self, target_positions, context):
        present_positions = {}  # 실제 현재 위치 모음
        ok = True  # 모든 높이 모터가 목표에 도달했는지 여부
        for dxl_id in DXL_HEIGHT_IDS:
            target_pos = target_positions[dxl_id]  # 해당 높이 모터 목표 위치
            present_pos = self.read_height_position_strict(dxl_id, context)  # 해당 높이 모터 현재 위치
            if present_pos is None:
                ok = False
                continue
            present_positions[dxl_id] = present_pos
            if abs(present_pos - target_pos) > HEIGHT_POSITION_TOLERANCE_TICKS:
                ok = False
        return ok, present_positions

    def height_positions_summary(self, positions):
        return (
            f"front={positions.get(DXL_HEIGHT_FRONT_ID, 'unknown')} "
            f"rear={positions.get(DXL_HEIGHT_REAR_ID, 'unknown')}"
        )

    def wait_for_height_positions(self, target_positions, timeout_sec, context):
        deadline = time.monotonic() + timeout_sec  # 대기 종료 시각
        last_positions = {}  # 마지막으로 읽은 현재 위치
        while time.monotonic() < deadline:
            reached, present_positions = self.height_positions_reached(
                target_positions,
                context,
            )  # 목표 위치 도달 여부와 현재 위치
            if present_positions:
                last_positions = present_positions
            if reached:
                return True, present_positions
            time.sleep(HEIGHT_POSITION_POLL_SEC)

        self.log_height_wait_timeout(context, target_positions, last_positions)
        return False, last_positions

    def move_height_to_down_mm_verified(self, down_mm, context, timeout_sec):
        down_mm = self.clamp_height_down_mm(down_mm)  # 허용 범위로 제한한 down 거리
        self.height_current_down_mm = down_mm
        target_positions = self.height_target_positions_for_down_mm(down_mm)  # 앞/뒤 목표 위치

        for attempt in range(1, HEIGHT_INITIALIZE_ATTEMPTS + 1):
            write_ok = self.write_height_positions(
                target_positions[DXL_HEIGHT_FRONT_ID],
                target_positions[DXL_HEIGHT_REAR_ID],
            )  # 목표 위치 sync write 성공 여부
            goal_ok = self.height_goal_positions_match(target_positions, context)  # goal register 확인 결과
            reached, present_positions = self.wait_for_height_positions(
                target_positions,
                timeout_sec,
                context,
            )  # 실제 위치 도달 여부
            if write_ok and goal_ok and reached:
                self.log_height_move_reached(
                    context,
                    down_mm,
                    target_positions,
                    present_positions,
                )
                return True

            if attempt < HEIGHT_INITIALIZE_ATTEMPTS:
                self.log_height_move_retry(context, attempt, down_mm)
                time.sleep(HEIGHT_INITIALIZE_RETRY_DELAY_SEC)

        self.log_height_move_verify_failed(context, down_mm, target_positions)
        return False

    def read_height_positions(self):
        target_front_pos, target_rear_pos = self.height_ticks_for_down_mm(
            self.height_current_down_mm
        )  # 현재 down 목표에 대응하는 앞/뒤 tick
        front_pos = self.read_height_position(DXL_HEIGHT_FRONT_ID, target_front_pos)  # 앞쪽 현재 위치
        rear_pos = self.read_height_position(DXL_HEIGHT_REAR_ID, target_rear_pos)  # 뒤쪽 현재 위치
        return front_pos, rear_pos

    def height_position_error_ticks(self, down_mm):
        target_front_pos, target_rear_pos = self.height_ticks_for_down_mm(down_mm)  # 목표 앞/뒤 위치
        front_pos, rear_pos = self.read_height_positions()  # 실제 앞/뒤 위치
        return max(
            abs(front_pos - target_front_pos),
            abs(rear_pos - target_rear_pos),
        )

    def publish_height_status(self, present_positions=None):
        target_front_pos, target_rear_pos = self.height_ticks_for_down_mm(
            self.height_current_down_mm
        )
        if present_positions is None:
            front_pos, rear_pos = self.read_height_positions()
        else:
            front_pos, rear_pos = present_positions

        state_msg = String()
        state_msg.data = self.height_state
        target_msg = Int32()
        target_msg.data = int(target_rear_pos)
        present_msg = Int32()
        present_msg.data = int(rear_pos)
        front_target_msg = Int32()
        front_target_msg.data = int(target_front_pos)
        rear_target_msg = Int32()
        rear_target_msg.data = int(target_rear_pos)
        front_present_msg = Int32()
        front_present_msg.data = int(front_pos)
        rear_present_msg = Int32()
        rear_present_msg.data = int(rear_pos)
        down_msg = Float32()
        down_msg.data = float(self.height_current_down_mm)

        self.height_state_pub.publish(state_msg)
        self.height_target_pub.publish(target_msg)
        self.height_present_pub.publish(present_msg)
        self.height_front_target_pub.publish(front_target_msg)
        self.height_rear_target_pub.publish(rear_target_msg)
        self.height_front_present_pub.publish(front_present_msg)
        self.height_rear_present_pub.publish(rear_present_msg)
        self.height_down_pub.publish(down_msg)

    def quaternion_to_yaw(self, x, y, z, w):
        return quaternion_to_yaw_value(x, y, z, w)

    def normalize_angle(self, angle):
        return normalize_angle_value(angle)

    def calculate_heading_hold_correction(self):
        correction_w, self.heading_target_yaw = (
            calculate_heading_hold_correction_value(
                self.cmd_v,
                self.cmd_w,
                self.has_imu_yaw,
                self.imu_yaw,
                self.heading_target_yaw,
                MIN_CMD_VEL,
                HEADING_HOLD_CMD_W_THRESHOLD,
                HEADING_HOLD_KP,
                HEADING_HOLD_MAX_W,
            )
        )
        return correction_w

##################################################################################
    # -------------------------------------------------------------------------
    # Wheel feedback, command, odometry, and current publishing loop
    # -------------------------------------------------------------------------
    # 메인 제어 루프
    def feedback_loop(self):
        # 1. 현재 속도 및 전류 데이터 일괄 수신
        self.groupSyncReadVel.txRxPacket()
        self.groupSyncReadCurrent.txRxPacket()

        # 2. 4개 바퀴 모터 피드백을 좌/우 그룹으로 읽고 변환
        left_feedback = [
            self.read_wheel_feedback(dxl_id, reverse=False)
            for dxl_id in DXL_LEFT_IDS
        ]  # 왼쪽 바퀴 피드백
        right_feedback = [
            self.read_wheel_feedback(dxl_id, reverse=True)
            for dxl_id in DXL_RIGHT_IDS
        ]  # 오른쪽 바퀴 피드백
        
        # 3. 오도메트리와 기존 PresentCurrent 메시지에는 좌/우 그룹 평균값 사용
        v_l = self.average([feedback[0] for feedback in left_feedback])  # 왼쪽 바퀴 평균 선속도
        v_r = self.average([feedback[0] for feedback in right_feedback])  # 오른쪽 바퀴 평균 선속도
        cu_l = self.average([feedback[1] for feedback in left_feedback])  # 왼쪽 바퀴 평균 전류
        cu_r = self.average([feedback[1] for feedback in right_feedback])  # 오른쪽 바퀴 평균 전류
        self.current_load_l = abs(cu_l)  # 왼쪽 전류 부하 절댓값
        self.current_load_r = abs(cu_r)  # 오른쪽 전류 부하 절댓값
        
        # 전류 버퍼에 현재 값 추가
        self.current_buffer_l.append(cu_l)
        self.current_buffer_r.append(cu_r)

        self.enforce_cmd_vel_timeout()
        
        # 7. 최종 모터 명령 속도 계산 (m/s -> rad/s -> Dynamixel Unit)
        heading_correction_w = self.calculate_heading_hold_correction()  # 직진 유지 보정 각속도
        corrected_target_l = (
            self.target_l - (heading_correction_w * WHEEL_SEPARATION / 2.0)
        )  # 보정 후 왼쪽 목표 속도
        corrected_target_r = (
            self.target_r + (heading_correction_w * WHEEL_SEPARATION / 2.0)
        )  # 보정 후 오른쪽 목표 속도

        cmd_rad_per_sec_l = (
            corrected_target_l / WHEEL_COMMAND_RADIUS / MOTOR_TO_WHEEL_SPEED_RATIO
        )  # 기어비를 보정한 왼쪽 목표 모터 각속도
        cmd_rad_per_sec_r = (
            corrected_target_r / WHEEL_COMMAND_RADIUS / MOTOR_TO_WHEEL_SPEED_RATIO
        )  # 기어비를 보정한 오른쪽 목표 모터 각속도
        
        dxl_cmd_l = int(cmd_rad_per_sec_l * RAD_PER_SEC_TO_DXL_VEL_FACTOR)  # 왼쪽 Dynamixel 속도 명령
        dxl_cmd_r = int(cmd_rad_per_sec_r * RAD_PER_SEC_TO_DXL_VEL_FACTOR)  # 오른쪽 Dynamixel 속도 명령

        # 8. 모터에 속도 명령 전송
        for dxl_id in DXL_LEFT_IDS:
            self.groupSyncWriteVel.addParam(dxl_id, self.int_to_bytes(dxl_cmd_l))
        for dxl_id in DXL_RIGHT_IDS:
            self.groupSyncWriteVel.addParam(dxl_id, self.int_to_bytes(-dxl_cmd_r))
        self.groupSyncWriteVel.txPacket()
        self.groupSyncWriteVel.clearParam()

        # 9. 오도메트리 계산
        v_linear, v_angular = differential_drive_twist(
            v_l,
            v_r,
            WHEEL_SEPARATION,
        )  # wheel odom 기준 차체 선속도와 각속도
        self.wheel_odom_speed = abs(v_linear)  # wheel odom 속도 크기
        
        current_time = self.get_clock().now()  # 현재 ROS 시간
        dt_sec = (current_time - self.last_time).nanoseconds / 1e9  # odom 적분 시간 간격
        if dt_sec <= 0:
            self.traction_sample_ready = False
            self.traction_sample_stamp = None
            return # 시간 흐름이 비정상적일 경우 계산 생략
        self.last_time = current_time
        self.update_traction_feedback_sample(current_time)  # 높이 제어용 최신 traction 샘플 갱신

        self.x, self.y, self.th = integrate_pose(
            self.x,
            self.y,
            self.th,
            v_linear,
            v_angular,
            dt_sec,
        )

        # 10. 오도메트리 메시지 발행
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        
        odom.pose.pose.orientation.z = math.sin(self.th / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.th / 2.0)

        odom_tf = TransformStamped()
        odom_tf.header.stamp = odom.header.stamp
        odom_tf.header.frame_id = "odom"
        odom_tf.child_frame_id = "base_link"
        odom_tf.transform.translation.x = self.x
        odom_tf.transform.translation.y = self.y
        odom_tf.transform.translation.z = 0.0
        odom_tf.transform.rotation = odom.pose.pose.orientation
        self.odom_tf_broadcaster.sendTransform(odom_tf)

        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = v_angular

        # 11. 전류 흔들림 기반으로 동적 공분산 계산
        # 버퍼가 충분히 채워졌을 때만 표준편차 계산
        if len(self.current_buffer_l) > 1:
            mean_l = sum(self.current_buffer_l) / len(self.current_buffer_l)  # 왼쪽 전류 평균
            var_l = sum((x - mean_l)**2 for x in self.current_buffer_l) / (
                len(self.current_buffer_l) - 1
            )  # 왼쪽 전류 분산
            self.std_l = math.sqrt(var_l)  # 왼쪽 전류 표준편차

        if len(self.current_buffer_r) > 1:
            mean_r = sum(self.current_buffer_r) / len(self.current_buffer_r)  # 오른쪽 전류 평균
            var_r = sum((x - mean_r)**2 for x in self.current_buffer_r) / (
                len(self.current_buffer_r) - 1
            )  # 오른쪽 전류 분산
            self.std_r = math.sqrt(var_r)  # 오른쪽 전류 표준편차

        # 좌우 std 평균으로 공분산 계산 (covariance_analyzer와 동일한 방식)
        avg_std = (self.std_l + self.std_r) / 2.0  # 좌우 평균 전류 표준편차
        (
            dynamic_cov,
            current_delta,
            current_raw_delta,
            current_mode,
            current_exceed_count,
            current_rough_count,
            current_std_baseline,
            effective_normal_std,
            baseline_updated,
            baseline_update_reason,
        ) = self.calculate_dynamic_odom_cov(avg_std)
        wheel_odom_x_cov, gps_velocity_good = self.gps_adjusted_wheel_x_covariance(
            current_time,
            dynamic_cov,
        )
        self.log_dynamic_covariance(
            current_time,
            avg_std,
            current_delta,
            current_raw_delta,
            current_mode,
            current_exceed_count,
            current_rough_count,
            current_std_baseline,
            effective_normal_std,
            baseline_updated,
            baseline_update_reason,
            dynamic_cov,
            gps_velocity_good,
            wheel_odom_x_cov,
        )

        # 최종 계산된 공분산 값을 Odometry 메시지에 적용
        odom.twist.covariance[0] = wheel_odom_x_cov   # X 전진 속도 공분산
        odom.twist.covariance[7] = BASE_COV      # Y lateral 속도 0 제약 공분산
        odom.twist.covariance[35] = dynamic_cov  # Yaw 회전 속도 공분산

        self.odom_pub.publish(odom)

        # 12. 현재 전류 값 발행
        curr_msg = PresentCurrent()
        curr_msg.data1 = cu_l
        curr_msg.data2 = cu_r
        self.current_pub.publish(curr_msg)
        self.record_height_ai_result_if_due()

####################################################################################################################################
#유틸리티 함수
    # -------------------------------------------------------------------------
    # Shared utility functions
    # -------------------------------------------------------------------------
    def signed_value(self, value, signed_max, unsigned_max):
        if value > signed_max:
            return value - unsigned_max
        return value

    def read_wheel_feedback(self, dxl_id, reverse=False):
        dxl_vel = self.groupSyncReadVel.getData(
            dxl_id,
            ADDR_PRESENT_VELOCITY,
            LEN_PRESENT_VELOCITY,
        )  # raw 현재 속도
        curr = self.groupSyncReadCurrent.getData(
            dxl_id,
            ADDR_PRESENT_CURRENT,
            LEN_PRESENT_CURRENT,
        )  # raw 현재 전류

        dxl_vel = self.signed_value(dxl_vel, SIGNED_32BIT_MAX, UNSIGNED_32BIT_MAX)  # signed 현재 속도
        curr = self.signed_value(curr, SIGNED_16BIT_MAX, UNSIGNED_16BIT_MAX)  # signed 현재 전류

        if reverse:
            dxl_vel = -dxl_vel

        velocity = (
            (dxl_vel * VELOCITY_UNIT_RPM)
            * (math.pi / 30.0)
            * MOTOR_TO_WHEEL_SPEED_RATIO
            * WHEEL_ODOM_RADIUS
        )  # 기어비를 보정한 바퀴 m/s 변환 속도
        current = curr * CURRENT_UNIT_MA  # mA 변환 전류
        return velocity, current

    def average(self, values):
        return sum(values) / len(values) if values else 0.0

    def calculate_traction_efficiency(self):
        if self.wheel_odom_speed < MIN_TRACTION_WHEEL_SPEED:
            return 0.0
        return self.ekf_speed / self.wheel_odom_speed

    def calculate_dynamic_odom_cov(self, avg_std):
        (
            current_delta,
            current_raw_delta,
            current_mode,
            current_exceed_count,
            current_rough_count,
            current_std_baseline,
            effective_normal_std,
            baseline_updated,
            baseline_update_reason,
        ) = self.calculate_current_cov_delta(avg_std)
        dynamic_cov = self.clamp(BASE_COV + current_delta, BASE_COV, MAX_COV)  # 최종 odom 공분산
        return (
            dynamic_cov,
            current_delta,
            current_raw_delta,
            current_mode,
            current_exceed_count,
            current_rough_count,
            current_std_baseline,
            effective_normal_std,
            baseline_updated,
            baseline_update_reason,
        )

    def gps_adjusted_wheel_x_covariance(self, current_time, dynamic_cov):
        gps_velocity_good = self.is_gps_velocity_good(current_time)
        wheel_odom_x_cov = apply_gps_good_wheel_covariance_floor(
            dynamic_cov,
            gps_velocity_good,
            GPS_GOOD_WHEEL_ODOM_COV,
            MAX_COV,
        )
        return wheel_odom_x_cov, gps_velocity_good

    def calculate_current_cov_delta(self, avg_std):
        state = CurrentCovarianceState(
            baseline=self.current_std_baseline,  # 현재 전류 baseline
            exceed_count=self.current_std_exceed_count,  # 기준 초과 연속 횟수
            rough_count=self.current_rough_count,  # rough 지형 누적 횟수
            shock_active=self.current_shock_active,  # shock 유지 여부
            prev_avg_std=self.prev_current_avg_std,  # 직전 평균 전류 표준편차
            baseline_sample_count=self.current_baseline_sample_count,  # baseline 갱신 샘플 수
        )  # 공분산 내부 피드백 상태
        result = calculate_current_covariance(
            avg_std=avg_std,
            state=state,
            config=CURRENT_COVARIANCE_CONFIG,
            samples_ready=(
                len(self.current_buffer_l) >= BUFFER_SIZE
                and len(self.current_buffer_r) >= BUFFER_SIZE
            ),
            cmd_v=self.cmd_v,
            cmd_w=self.cmd_w,
            wheel_odom_speed=self.wheel_odom_speed,
        )  # 전류 흔들림 기반 공분산 계산 결과
        self.current_std_baseline = result.state.baseline
        self.current_std_exceed_count = result.state.exceed_count
        self.current_rough_count = result.state.rough_count
        self.current_shock_active = result.state.shock_active
        self.prev_current_avg_std = result.state.prev_avg_std
        self.current_baseline_sample_count = result.state.baseline_sample_count
        return (
            result.current_delta,
            result.current_raw_delta,
            result.current_mode,
            self.current_std_exceed_count,
            self.current_rough_count,
            self.current_std_baseline,
            result.effective_normal_std,
            result.baseline_updated,
            result.baseline_update_reason,
        )

    def clamp(self, value, min_value, max_value):
        return max(min_value, min(value, max_value))

    def log_dynamic_covariance(
        self,
        current_time,
        avg_std,
        current_delta,
        current_raw_delta,
        current_mode,
        current_exceed_count,
        current_rough_count,
        current_std_baseline,
        effective_normal_std,
        baseline_updated,
        baseline_update_reason,
        dynamic_cov,
        gps_velocity_good,
        wheel_odom_x_cov,
    ):
        elapsed = (current_time - self.last_covariance_log_time).nanoseconds / 1e9
        if elapsed < ODOM_COV_LOG_INTERVAL:
            return
        self.last_covariance_log_time = current_time
        self.get_logger().info(
            "odom_cov: "
            f"avg_std={avg_std:.3f}, current_mode={current_mode}, "
            f"current_count={current_exceed_count}, rough_count={current_rough_count}, "
            f"baseline={current_std_baseline:.3f}, effective_std={effective_normal_std:.3f}, "
            f"baseline_updates={self.current_baseline_sample_count}, "
            f"baseline_updated={baseline_updated}, "
            f"baseline_reason={baseline_update_reason}, "
            f"current_delta={current_delta:.3f}, "
            f"current_raw_delta={current_raw_delta:.3f}, "
            f"ekf_speed={self.ekf_speed:.3f}, wheel_speed={self.wheel_odom_speed:.3f}, "
            f"traction={self.traction_efficiency:.3f}, "
            f"probe_angle={self.probe_angle:.2f}, dynamic_cov={dynamic_cov:.3f}, "
            f"gps_good={gps_velocity_good}, "
            f"gps_fix_status={self.gps_fix_status}, "
            f"gps_fix_age={self.gps_fix_age_sec(current_time):.3f}, "
            f"gps_speed={self.gps_velocity_speed:.3f}, "
            f"gps_velocity_age={self.gps_velocity_age_sec(current_time):.3f}, "
            f"wheel_x_cov={wheel_odom_x_cov:.3f}"
        )

    def int_to_bytes(self, value):
        return [DXL_LOBYTE(DXL_LOWORD(value)), DXL_HIBYTE(DXL_LOWORD(value)), 
                DXL_LOBYTE(DXL_HIWORD(value)), DXL_HIBYTE(DXL_HIWORD(value))]
######################################################################################################################################
#메인함수
def main():
    rclpy.init()
    node = DxlSyncController()
    try: rclpy.spin(node)
    except KeyboardInterrupt: 
        if rclpy.ok():
            node.log_shutdown_requested()
    finally:
        # 1. 모든 모터 속도를 0으로 설정하여 물리적 정지
        node.groupSyncWriteVel.clearParam()
        stop_val = [0, 0, 0, 0] # 4바이트 0
        for dxl_id in DXL_ALL_IDS:
            node.groupSyncWriteVel.addParam(dxl_id, stop_val)
        node.groupSyncWriteVel.txPacket()
        node.move_height_to_down_mm_verified(
            HEIGHT_INITIAL_DOWN_MM,
            "Height shutdown initialization",
            HEIGHT_SHUTDOWN_TIMEOUT_SEC,
        )
        
        # 2. 토크 OFF (모터를 손으로 돌릴 수 있는 상태로 만듦)
        for dxl_id in DXL_ALL_IDS:
            node.packet_handler.write1ByteTxRx(
                node.port_handler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL
            )
            node.packet_handler.write1ByteTxRx(
                node.port_handler, dxl_id, ADDR_PRESENT_LED, 0
            )
        for dxl_id in DXL_HEIGHT_IDS:
            node.packet_handler.write1ByteTxRx(
                node.port_handler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE_VAL
            )
        if hasattr(node, "ai_dataset_logger"):
            node.flush_height_ai_dataset_logger("shutdown")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
############################################################################################################################
