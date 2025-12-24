import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from transforms3d.euler import euler2quat
import serial
import math
import time


#WHEEL_BASE = 0.5014  # 바퀴 바깥↔바깥 546mm -  tire width 44.6mm
#WHEEL_BASE_PHYS = 0.5014     # 실제 측정값(센터↔센터)
#WHEEL_BASE_MULT = 1.060       # 회전 스케일 보정계수 (kθ)
#WHEEL_BASE = WHEEL_BASE_PHYS * WHEEL_BASE_MULT
#ENCODER_CPR = 3200    # Counts per revolution

#MAX_RPM = 15
#WHEEL_RADIUS = 0.086  # 172mm / 2
#WHEEL_BASE_PHYS = 0.5014
#WHEEL_BASE_MULT = 1.60          # 처음엔 1.00으로
#WHEEL_BASE_CMD  = WHEEL_BASE_PHYS                # cmd_vel→rpm 변환용(물리값 고정)
#WHEEL_BASE_ODO  = WHEEL_BASE_PHYS * WHEEL_BASE_MULT  # 오도메트리 적분용(보정값)

# 변경
#MAX_RPM = 15
MAX_RPM = 30

WHEEL_RADIUS     = 0.086
WHEEL_BASE_PHYS  = 0.5014

# A2 속도 전체 스케일 보정(거리 5m → 8.171m 측정치로부터)
VEL_GLOBAL_SCALE = 0.6147   #0.6119

# yaw 유지하려고 L도 같은 비율로 보정
WHEEL_BASE_MULT  = 1.0046   # = 1.600 * 0.6119 (시작값, 이후 ktheta로 미세조정)
WHEEL_BASE_CMD   = WHEEL_BASE_PHYS
WHEEL_BASE_ODO   = WHEEL_BASE_PHYS * WHEEL_BASE_MULT


# 모터 방향 매핑 (모터 장착 방향에 따라 바뀔 수 있음) 
LEFT_FORWARD = 0x00   # CW
LEFT_REVERSE = 0x01   # CCW
RIGHT_FORWARD = 0x01  # CCW
RIGHT_REVERSE = 0x00  # CW

def cmdvel_to_rpm(linear_x, angular_z):
    v_l = linear_x - (angular_z * WHEEL_BASE_CMD / 2)
    v_r = linear_x + (angular_z * WHEEL_BASE_CMD / 2)
    rpm_l = (v_l / (2 * math.pi * WHEEL_RADIUS)) * 60
    rpm_r = (v_r / (2 * math.pi * WHEEL_RADIUS)) * 60
    return rpm_l, rpm_r


def calc_checksum(id_byte, length_byte, *data_bytes):
    total = id_byte + length_byte + sum(data_bytes)
    return (~total) & 0xFF


class RS485Driver(Node):
    def __init__(self):
        super().__init__('rs485_driver')
        self.ser = serial.Serial('/dev/ttyUSB0', 9600, timeout=0.01)     # 0.1 = 10Hz, 0.05 = 20Hz 0.01 = 100Hz
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.02, self.timer_callback)  # 50 Hz


        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()

        for mid in [0x00, 0x01]:
            self.init_motor(mid)


    
    def cmd_vel_callback(self, msg):
        #ANG_SIGN = -1.0  # ← 좌/우가 반대로 도는 경우 -1.0, 맞으면 +1.0
        #rpm_l, rpm_r = cmdvel_to_rpm(msg.linear.x, ANG_SIGN * msg.angular.z)
        rpm_l, rpm_r = cmdvel_to_rpm(msg.linear.x, msg.angular.z)
        rpm_l = max(min(rpm_l, MAX_RPM), -MAX_RPM)
        rpm_r = max(min(rpm_r, MAX_RPM), -MAX_RPM)
        self.send_velocity_packet(0x00, 0x00 if rpm_l >= 0 else 0x01, abs(rpm_l))
        self.send_velocity_packet(0x01, 0x01 if rpm_r >= 0 else 0x00, abs(rpm_r))

    '''def timer_callback(self):
        pos_l, vel_l, _ = self.read_encoder(0x00)
        pos_r, vel_r, _ = self.read_encoder(0x01)
        if pos_l is None or pos_r is None:
            return

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        v_l = vel_l * 2 * math.pi * WHEEL_RADIUS / 60
        v_r = vel_r * 2 * math.pi * WHEEL_RADIUS / 60
        v = (v_r + v_l) / 2
        w = (v_r - v_l) / WHEEL_BASE

        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt
        self.theta += w * dt'''
        
    def timer_callback(self):
        pos_l, vel_l, _ = self.read_encoder(0x00)
        pos_r, vel_r, _ = self.read_encoder(0x01)

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        # 엔코더 실패 시 0속도로 가정해서 계속 퍼블리시 (프레임 유지)
        if pos_l is None or pos_r is None:
            vel_l = 0.0 if vel_l is None else vel_l
            vel_r = 0.0 if vel_r is None else vel_r

        """# 원본
        v_l = vel_l * 2 * math.pi * WHEEL_RADIUS / 60.0
        v_r = vel_r * 2 * math.pi * WHEEL_RADIUS / 60.0
        v = (v_r + v_l) / 2.0
        w = (v_r - v_l) / WHEEL_BASE_ODO"""

        # 변경
        # A2의 rpm이 과대라면 여기서 전역 스케일 곱해 보정
        v_l = (vel_l * VEL_GLOBAL_SCALE) * 2 * math.pi * WHEEL_RADIUS / 60.0
        v_r = (vel_r * VEL_GLOBAL_SCALE) * 2 * math.pi * WHEEL_RADIUS / 60.0
        v = (v_r + v_l) / 2.0
        w   = (v_r - v_l) / WHEEL_BASE_ODO

        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt
        self.theta += w * dt
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta)) #fixed code

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        q = euler2quat(0, 0, self.theta)  # returns (w, x, y, z)
        odom.pose.pose.orientation.x = q[1]
        odom.pose.pose.orientation.y = q[2]
        odom.pose.pose.orientation.z = q[3]
        odom.pose.pose.orientation.w = q[0]
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = now.to_msg()
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = q[1]
        tf_msg.transform.rotation.y = q[2]
        tf_msg.transform.rotation.z = q[3]
        tf_msg.transform.rotation.w = q[0]
        self.tf_broadcaster.sendTransform(tf_msg)

    def send_velocity_packet(self, motor_id, direction, rpm):
        rpm_val = int(rpm * 10)
        rpm_h = (rpm_val >> 8) & 0xFF
        rpm_l = rpm_val & 0xFF
        #accel = 40
        accel = 20  # 기본 가속도
        pkt = [0xFF, 0xFE, motor_id, 0x06, 0x00, 0x03, direction, rpm_h, rpm_l, accel]
        pkt[4] = calc_checksum(pkt[2], pkt[3], *pkt[5:])
        self.ser.write(bytes(pkt))
        time.sleep(0.01)

    def init_motor(self, motor_id):
        pkt_on = [0xFF, 0xFE, motor_id, 0x03, 0x00, 0x0C, 0x00]
        pkt_on[4] = calc_checksum(pkt_on[2], pkt_on[3], *pkt_on[5:])
        self.ser.write(bytes(pkt_on))
        time.sleep(0.01)

        pkt_mode = [0xFF, 0xFE, motor_id, 0x03, 0x00, 0x0D, 0x01]
        pkt_mode[4] = calc_checksum(pkt_mode[2], pkt_mode[3], *pkt_mode[5:])
        self.ser.write(bytes(pkt_mode))
        time.sleep(0.01)

    def request_encoder(self, motor_id):
        #pkt = [0xFF, 0xFE, motor_id, 0x02, 0x00, 0xA1]
        self.ser.reset_input_buffer()   # ← 추가
        pkt = [0xFF, 0xFE, motor_id, 0x02, 0x00, 0xA2]
        pkt[4] = calc_checksum(pkt[2], pkt[3], *pkt[5:])
        self.ser.write(bytes(pkt))
        time.sleep(0.01)

    def read_encoder(self, motor_id):
        self.request_encoder(motor_id)
        buffer = bytearray()
        timeout = time.time() + 0.05
        while time.time() < timeout:
            if self.ser.in_waiting:
                buffer += self.ser.read(1)
                '''if len(buffer) >= 11:
                    for i in range(len(buffer) - 10):
                        if buffer[i] == 0xFF and buffer[i+1] == 0xFE and buffer[i+5] == 0xD1:
                            pkt = buffer[i:i+11]
                            pos = (pkt[7] << 8) | pkt[8]
                            vel = (pkt[9] << 8) | pkt[10]
                            cur = pkt[10]
                            return pos / 100.0, vel / 10.0, cur * 0.1'''
                
                if len(buffer) >= 12:
                    for i in range(len(buffer) - 11):
                        if buffer[i] == 0xFF and buffer[i+1] == 0xFE and buffer[i+5] == 0xD2 and buffer[i+2] == motor_id:            # ← 이 줄 추가 (요청한 모터 ID 확인):
                            pkt = buffer[i:i+12]
                            # D2 데이터 가정: [속도방향 1][속도 2][위치 2][전류 1]
                            dir_byte = pkt[6]
                            spd_raw  = (pkt[7] << 8) | pkt[8]     # 0.1 RPM
                            pos_raw  = (pkt[9] << 8) | pkt[10]    # 0.1 deg
                            cur_raw  = pkt[11]                    # 0.1 A

                            # 모터별 '전진' 방향 정의 (네가 명령 보낼 때 쓴 것과 일치시킴)
                            forward_dir = 0x00 if motor_id == 0x00 else 0x01  # 왼:CCW(0x00), 오른:CW(0x01)
                            sign = 1.0 if dir_byte == forward_dir else -1.0

                            pos = pos_raw / 10.0
                            vel = sign * (spd_raw / 10.0)         # RPM 단위로 환산
                            cur = cur_raw * 0.1
                            return pos, vel, cur

            else:
                time.sleep(0.001)
        return None, None, None


def main():
    rclpy.init()
    node = RS485Driver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
