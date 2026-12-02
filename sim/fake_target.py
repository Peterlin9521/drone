#!/usr/bin/env python3
"""假目標:不需要相機,也不需要 Gazebo 裡的人。用在 G0 半實機測試和 G3 實機假目標追蹤。

收到第一筆 /mavros/local_position/pose 後,在飛機前方 dist 公尺處放一個虛擬的人,
讓他以 speed m/s 走長方形(預設 12 x 8 m)。
  /target/meas  (PoseStamped)  加雜訊、偶爾丟幀的量測,給 mpc_follow2.py 當目標
  /walker/pose  (PoseStamped)  真實位置,mpc_follow2.py 拿來算距離統計(不參與控制)

用法:
  python3 fake_target.py
  python3 fake_target.py --ros-args -p speed:=0.8 -p L:=8.0 -p W:=5.0
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped


class FakeTarget(Node):
    def __init__(self):
        super().__init__('fake_target')
        P = lambda n, d: self.declare_parameter(n, d).value
        self.speed, self.L, self.W = P('speed', 1.3), P('L', 12.0), P('W', 8.0)
        self.dist, self.noise, self.drop, self.rate = P('dist', 4.0), P('noise', 0.3), P('drop', 0.05), P('rate', 15.0)
        self.origin = None; self.R = np.eye(2); self.t0 = None
        self.rng = np.random.default_rng()
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_pose, qos_profile_sensor_data)
        self.pub_meas = self.create_publisher(PoseStamped, '/target/meas', 10)
        self.pub_true = self.create_publisher(PoseStamped, '/walker/pose', 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info('等待 /mavros/local_position/pose ...')

    def on_pose(self, m):
        if self.origin is not None: return
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        f = np.array([math.cos(yaw), math.sin(yaw)])                 # 飛機正前方
        self.origin = np.array([m.pose.position.x, m.pose.position.y]) + self.dist * f
        self.R = np.array([[f[0], -f[1]], [f[1], f[0]]])               # 路徑第一段朝飛機前方
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info('虛擬的人放在 (%.1f, %.1f),速度 %.1f m/s,路徑 %.0f x %.0f m' % (
            self.origin[0], self.origin[1], self.speed, self.L, self.W))

    def walker(self, t):
        per = 2 * (self.L + self.W); s = (self.speed * t) % per
        for (x0, y0, dx, dy, n) in [(0, 0, 1, 0, self.L), (self.L, 0, 0, 1, self.W),
                                    (self.L, self.W, -1, 0, self.L), (0, self.W, 0, -1, self.W)]:
            if s <= n: return self.origin + self.R @ np.array([x0 + dx * s, y0 + dy * s])
            s -= n
        return self.origin

    def _msg(self, xy):
        m = PoseStamped(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y = float(xy[0]), float(xy[1]); m.pose.orientation.w = 1.0
        return m

    def tick(self):
        if self.origin is None: return
        w = self.walker(self.get_clock().now().nanoseconds * 1e-9 - self.t0)
        self.pub_true.publish(self._msg(w))
        if self.rng.random() > self.drop:
            self.pub_meas.publish(self._msg(w + self.rng.normal(0, self.noise, 2)))


def main():
    rclpy.init(); n = FakeTarget()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass


if __name__ == '__main__':
    main()
