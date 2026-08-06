import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import serial
import time
import os
import math

# --- 기본 공분산 (최신 분석 결과 반영: 동적 공분산 기반) ---
BASE_AV_COV  = [4.99e-04, 8.86e-04, 1.65e-04]
BASE_LA_COV  = [2.14e-02, 5.92e-03, 1.70e-02]
BASE_ORI_COV = [1.0e-02, 1.0e-02, 5.0e-02]  # Experiment needed.

class IahrsDriver(Node):
    def __init__(self):
        super().__init__('iahrs_driver')
        
        self.accel_publisher_ = self.create_publisher(Imu, 'imu/data', 10)
        
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.ser = self.find_and_open_port()
        
        self.imu_msg = Imu()
        self.imu_msg.header.frame_id = 'imu_link'

        # --- 소프트웨어 필터용 변수 ---
        self.alpha = 0.2  
        self.filtered_accel = [0.0, 0.0, 0.0]

    def find_and_open_port(self):
        port = '/dev/ttyIMU'
        if not os.path.exists(port):
            self.get_logger().error(f'{port} 포트가 존재하지 않습니다. udev 연결을 확인하세요.')
            return None
        try:
            ser = serial.Serial(port, 115200, timeout=0.5)
            time.sleep(0.5)
            self.get_logger().info('IMU 센서 설정 및 깨우기 명령 전송 중...')
            ser.reset_input_buffer()
            ser.write(b'\r\n'); time.sleep(0.1)
            settings_commands = [
                b'al=5\r\n', b'av=1.0\r\n', b'zv=0.1\r\n',
                b'sd=0x00A8\r\n', b'sp=50\r\n'
            ]
            for cmd in settings_commands:
                ser.write(cmd); time.sleep(0.05)
            ser.write(b'c=5\r\n'); time.sleep(0.2) 
            if ser.in_waiting > 0:
                self.get_logger().info('!!! IAHRS 센서 설정 완료 및 스트리밍 시작 !!!')
                ser.timeout = 0.1; ser.reset_input_buffer()
                return ser
            else:
                ser.close(); return None
        except Exception as e:
            self.get_logger().error(f'포트 연결 오류: {e}'); return None

    def timer_callback(self):
        if self.ser is None or not self.ser.is_open: return
        try:
            if self.ser.in_waiting > 0:
                data = self.ser.read(self.ser.in_waiting)
                line = data.decode('utf-8', errors='ignore').strip().splitlines()[-1]
                if not line: return
                try:
                    vals = [float(x) for x in line.split(',')]
                    if len(vals) >= 10:
                        current_time = self.get_clock().now().to_msg()
                        self.imu_msg.header.stamp = current_time
                        
                        deg_to_rad = math.pi / 180.0
                        self.imu_msg.angular_velocity.x = vals[0] * deg_to_rad
                        self.imu_msg.angular_velocity.y = vals[1] * deg_to_rad
                        self.imu_msg.angular_velocity.z = vals[2] * deg_to_rad

                        for i in range(3):
                            self.filtered_accel[i] = (self.alpha * vals[i+3]) + ((1.0 - self.alpha) * self.filtered_accel[i])
                        
                        self.imu_msg.linear_acceleration.x = self.filtered_accel[0]
                        self.imu_msg.linear_acceleration.y = self.filtered_accel[1]
                        self.imu_msg.linear_acceleration.z = self.filtered_accel[2]

                        quat_w, quat_x, quat_y, quat_z = vals[6], vals[7], vals[8], vals[9]
                        quat_norm = math.sqrt(quat_w**2 + quat_x**2 + quat_y**2 + quat_z**2)
                        if quat_norm > 0.0:
                            self.imu_msg.orientation.x = quat_x / quat_norm
                            self.imu_msg.orientation.y = quat_y / quat_norm
                            self.imu_msg.orientation.z = quat_z / quat_norm
                            self.imu_msg.orientation.w = quat_w / quat_norm
                            self.imu_msg.orientation_covariance[0] = BASE_ORI_COV[0]
                            self.imu_msg.orientation_covariance[4] = BASE_ORI_COV[1]
                            self.imu_msg.orientation_covariance[8] = BASE_ORI_COV[2]
                        else:
                            self.imu_msg.orientation.x = 0.0
                            self.imu_msg.orientation.y = 0.0
                            self.imu_msg.orientation.z = 0.0
                            self.imu_msg.orientation.w = 1.0
                            self.imu_msg.orientation_covariance[0] = -1.0
                            self.imu_msg.orientation_covariance[4] = 0.0
                            self.imu_msg.orientation_covariance[8] = 0.0

                        self.imu_msg.angular_velocity_covariance[0] = BASE_AV_COV[0]
                        self.imu_msg.angular_velocity_covariance[4] = BASE_AV_COV[1]
                        self.imu_msg.angular_velocity_covariance[8] = BASE_AV_COV[2]

                        self.imu_msg.linear_acceleration_covariance[0] = BASE_LA_COV[0]
                        self.imu_msg.linear_acceleration_covariance[4] = BASE_LA_COV[1]
                        self.imu_msg.linear_acceleration_covariance[8] = BASE_LA_COV[2]

                        self.accel_publisher_.publish(self.imu_msg)
                except ValueError: pass
        except Exception as e:
            self.get_logger().error(f'Error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = IahrsDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser: node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
