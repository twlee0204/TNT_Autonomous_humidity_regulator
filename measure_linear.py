# 파일명: measure_linear.py
# How to use : python3 measure_linear.py --true 5.0 --R_old 0.086 --L_phys 0.5014

import rclpy, math, argparse
from rclpy.node import Node
from nav_msgs.msg import Odometry

def yaw_from_quat(q):
    s = 2*(q.w*q.z + q.x*q.y)
    c = 1 - 2*(q.y*q.y + q.z*q.z)
    return math.atan2(s, c)

class LinearMeter(Node):
    def __init__(self, true_dist_m, R_old, L_phys):
        super().__init__('linear_meter')
        self.sub = self.create_subscription(Odometry, '/odom', self.cb, 50)
        self.true = true_dist_m
        self.R_old = R_old
        self.L = L_phys
        self.started = False
        self.x0 = self.y0 = 0.0
        self.yaw_prev = 0.0
        self.accum_yaw = 0.0   # 언랩 누적(rad)

    def cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = yaw_from_quat(msg.pose.pose.orientation)

        if not self.started:
            self.started = True
            self.x0, self.y0 = x, y
            self.yaw_prev = yaw
            self.get_logger().info('Start captured. Drive straight, then Ctrl+C.')
            return

        dyaw = yaw - self.yaw_prev
        if dyaw > math.pi: dyaw -= 2*math.pi
        elif dyaw < -math.pi: dyaw += 2*math.pi
        self.accum_yaw += dyaw
        self.yaw_prev = yaw

        self.x_last, self.y_last = x, y

    def finish(self):
        if not self.started:
            print("No data.")
            return
        dx = self.x_last - self.x0
        dy = self.y_last - self.y0
        d_odom = math.hypot(dx, dy)
        deg = self.accum_yaw * 180.0 / math.pi

        # 거리 스케일 제안
        kd = self.true / d_odom if d_odom > 1e-6 else float('nan')
        R_new = self.R_old * kd if d_odom > 1e-6 else float('nan')

        print(f'\n=== Linear test result ===')
        print(f'odom distance: {d_odom:.3f} m   (true: {self.true:.3f} m)')
        print(f'heading drift: {deg:+.2f} deg')
        print(f'k_d (true/odom): {kd:.4f}')
        print(f'Suggested WHEEL_RADIUS: {R_new:.5f} m (old {self.R_old:.5f})')

        # 좌/우 미세 불균형 추정(참고치): delta ≈ (|θ|_rad * L) / true
        if self.true > 1e-6:
            delta = abs(self.accum_yaw) * self.L / self.true   # ~ 상대 속도 차
            print(f'est. per-wheel scale delta ≈ {delta:.4%} (conservative adjust faster wheel by ~{delta/2:.4%})')

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--true', type=float, default=5.0, help='실제 주행 거리[m] (줄자)')
    ap.add_argument('--R_old', type=float, default=0.086, help='현재 WHEEL_RADIUS[m]')
    ap.add_argument('--L_phys', type=float, default=0.5014, help='물리 휠베이스[m]')
    args = ap.parse_args()

    rclpy.init()
    node = LinearMeter(args.true, args.R_old, args.L_phys)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
