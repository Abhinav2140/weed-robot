"""Drive the robot over the whole field in three lanes, always the same way."""
import argparse
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# Corner points (x, y) in metres, measured from the robot's start point
ROUTE = [(7.4, 0.0), (7.4, 1.0), (0.3, 1.0), (0.3, -1.0), (7.4, -1.0)]


class Driver(Node):
    def __init__(self, speed):
        super().__init__('drive_field')
        self.speed, self.route, self.pose, self.stops = speed, list(ROUTE), None, 0
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_timer(0.05, self.step)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = p.x, p.y, 2 * math.atan2(q.z, q.w)

    def step(self):
        if self.pose is None:
            return
        cmd = Twist()
        if self.route:
            x, y, heading = self.pose
            dx, dy = self.route[0][0] - x, self.route[0][1] - y
            turn = math.remainder(math.atan2(dy, dx) - heading, math.tau)
            if math.hypot(dx, dy) < 0.08:
                self.route.pop(0)
                self.get_logger().info(f'Corner reached, {len(self.route)} left')
            else:
                cmd.angular.z = max(-0.5, min(0.5, 1.5 * turn))
                cmd.linear.x = self.speed if abs(turn) < 0.2 else 0.0
        else:
            self.stops += 1
        self.pub.publish(cmd)
        if self.stops > 20:
            self.get_logger().info('Finished')
            raise SystemExit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.2, help='m/s')
    args = ap.parse_args()
    rclpy.init()
    node = Driver(args.speed)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            node.pub.publish(Twist())
    except SystemExit:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
