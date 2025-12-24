# 파일명: measure_ktheta.py
import rclpy, math
from rclpy.node import Node
from nav_msgs.msg import Odometry

class KThetaMeter(Node):
    def __init__(self):
        super().__init__('ktheta_meter')
        self.sub = self.create_subscription(Odometry, '/odom', self.cb, 50)
        self.prev = None
        self.accum = 0.0   # 누적 라디안
        self.get_logger().info(
            '준비됨: 제자리에서 "정~확히" 1바퀴(360°) 돌린 뒤 Ctrl+C를 누르세요.'
        )

    def cb(self, msg):
        q = msg.pose.pose.orientation
        # quat -> yaw
        siny_cosp = 2*(q.w*q.z + q.x*q.y)
        cosy_cosp = 1 - 2*(q.y*q.y + q.z*q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)  # [-pi, pi]

        if self.prev is None:
            self.prev = yaw
            return

        dy = yaw - self.prev
        # unwrap
        if dy > math.pi: dy -= 2*math.pi
        elif dy < -math.pi: dy += 2*math.pi

        self.accum += dy
        self.prev = yaw

    def destroy_node(self):
        deg = abs(self.accum) * 180.0 / math.pi
        ktheta = deg / 360.0 if deg > 1e-3 else float('nan')
        print(f'\n누적 회전각(odom): {deg:.1f} deg  →  kθ = {ktheta:.3f}')
        super().destroy_node()

def main():
    rclpy.init()
    node = KThetaMeter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
