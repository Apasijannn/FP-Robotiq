"""Node explorer: baca /scan, jalankan state machine, kirim /cmd_vel.

Dipakai di Fase 1 (bersama SLAM Toolbox) supaya robot memetakan world sendiri.
Referensi awal: github.com/DaffaAufaAfif/TurtleBot (obstacle_avoider), dikembangkan
jadi state machine + wall following + recovery + parameter.
"""
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from tb3_explorer.explorer_logic import Memory, Params, sector_min, step


class Explorer(Node):

    def __init__(self):
        super().__init__('explorer')
        defaults = Params()
        for name, value in vars(defaults).items():
            self.declare_parameter(name, value)
        self.params = Params(**{
            name: self.get_parameter(name).value for name in vars(defaults)
        })

        self.mem = Memory(since=self._now())
        self.scan = None
        self.distance = 0.0  # perkiraan jarak tempuh (m), untuk statistik akhir

        # TurtleBot3 di Jazzy (bridge ros_gz) memakai TwistStamped, bukan Twist.
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/explorer/state', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.period = 0.1
        self.create_timer(self.period, self._loop)
        self.get_logger().info(f'Explorer siap. Parameter: {self.params}')

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_scan(self, msg):
        self.scan = msg

    def _loop(self):
        if self.scan is None:
            return  # belum ada data LiDAR, jangan gerak
        s = self.scan
        args = (s.ranges, s.angle_min, s.angle_increment)
        front = sector_min(*args, -30, 30, s.range_max)
        left = sector_min(*args, 30, 100, s.range_max)
        right = sector_min(*args, -100, -30, s.range_max)

        prev_state = self.mem.state
        linear, angular = step(self.mem, self._now(), front, left, right, self.params)
        if self.mem.state != prev_state:
            self.get_logger().info(
                f'{prev_state} -> {self.mem.state} '
                f'(depan={front:.2f} kiri={left:.2f} kanan={right:.2f})')

        self.distance += abs(linear) * self.period
        self._publish(linear, angular)
        self.state_pub.publish(String(data=self.mem.state))

    def _publish(self, linear, angular):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = float(linear)
        cmd.twist.angular.z = float(angular)
        self.cmd_pub.publish(cmd)

    def stop(self):
        self._publish(0.0, 0.0)
        self.get_logger().info(f'Berhenti. Perkiraan jarak tempuh: {self.distance:.1f} m')


def main(args=None):
    rclpy.init(args=args)
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
