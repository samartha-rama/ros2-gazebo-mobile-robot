import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class SquareMover(Node):

    def __init__(self):
        super().__init__('square_mover')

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
        self.odom_received = False

        self.side = 0
        self.side_length = 2.0
        self.state = 'forward'
        self.done = False

        self.start_x = 0.0
        self.start_y = 0.0
        self.segment_yaw = 0.0
        self.target_yaw = 0.0

        self.timer = self.create_timer(0.05, self.move_robot)

        self.get_logger().info('Waiting for odometry...')

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y**2 + q.z**2)

        self.yaw = math.atan2(sin_yaw, cos_yaw)

        if not self.odom_received:
            self.start_x = self.x
            self.start_y = self.y
            self.segment_yaw = self.yaw
            self.odom_received = True
            self.get_logger().info(
                'Odometry received. Starting 2m x 2m square.'
            )

    def move_robot(self):

        msg = Twist()

        if self.done:
            self.publisher.publish(msg)
            return

        if not self.odom_received:
            self.publisher.publish(msg)
            return

        if self.state == 'forward':

            dx = self.x - self.start_x
            dy = self.y - self.start_y

            distance = (
                dx * math.cos(self.segment_yaw)
                + dy * math.sin(self.segment_yaw)
            )

            if distance < self.side_length:
                msg.linear.x = 0.10

                error = self.normalize_angle(
                    self.segment_yaw - self.yaw
                )

                msg.angular.z = max(-0.15, min(0.15, error))

            else:
                self.target_yaw = self.normalize_angle(
                    self.segment_yaw + math.pi / 2
                )

                self.state = 'turn'

                self.get_logger().info(
                    f'Side {self.side + 1}/4 completed: '
                    f'{distance:.2f} metres. Turning 90 degrees.'
                )

        elif self.state == 'turn':

            error = self.normalize_angle(
                self.target_yaw - self.yaw
            )

            if abs(error) > 0.03:
                msg.angular.z = max(-0.25, min(0.25, 1.5 * error))

            else:
                self.side += 1

                if self.side >= 4:
                    self.done = True
                    self.get_logger().info(
                        'All four sides completed. Robot stopped!'
                    )
                else:
                    self.start_x = self.x
                    self.start_y = self.y
                    self.segment_yaw = self.target_yaw
                    self.state = 'forward'

                    self.get_logger().info(
                        f'Turn completed. Starting side {self.side + 1}/4.'
                    )

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SquareMover()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
