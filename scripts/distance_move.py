import math
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class DistanceMover(Node):

    def __init__(self, target_distance):
        super().__init__('distance_mover')

        self.target_distance = target_distance

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.subscription = self.create_subscription(
            Odometry,
            '/model/mobile_robot/odometry',
            self.odom_callback,
            10
        )

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.start_x = None
        self.start_y = None
        self.start_yaw = None

        self.done = False

        self.timer = self.create_timer(0.05, self.move_robot)

        self.get_logger().info(
            f'Target distance: {target_distance:.2f} metres'
        )

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        if self.start_x is None:
            self.start_x = self.x
            self.start_y = self.y
            self.start_yaw = self.yaw

            self.get_logger().info(
                'Starting position recorded. Moving forward!'
            )

    def move_robot(self):

        msg = Twist()

        if self.done:
            return

        if self.start_x is None:
            self.publisher.publish(msg)
            return

        dx = self.x - self.start_x
        dy = self.y - self.start_y

        distance = (
            dx * math.cos(self.start_yaw)
            + dy * math.sin(self.start_yaw)
        )

        remaining = self.target_distance - distance

        if remaining <= 0.03:
            self.done = True
            self.publisher.publish(Twist())
            self.timer.cancel()

            self.get_logger().info(
                f'Target reached! Distance travelled: {distance:.2f} metres.'
            )
            self.get_logger().info('Robot stopped!')
            return

        msg.linear.x = 0.12 if remaining > 0.20 else 0.06

        heading_error = math.atan2(
            math.sin(self.start_yaw - self.yaw),
            math.cos(self.start_yaw - self.yaw)
        )

        msg.angular.z = max(
            -0.15, min(0.15, 1.2 * heading_error)
        )

        self.publisher.publish(msg)


def main(args=None):

    try:
        distance = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0

        if not math.isfinite(distance) or distance <= 0:
            raise ValueError('Distance must be a positive number.')

    except ValueError as error:
        print(f'Invalid distance: {error}')
        return

    rclpy.init(args=args)

    node = DistanceMover(distance)

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
