import pygame
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class ArrowRemote(Node):
    def __init__(self):
        super().__init__('arrow_remote')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear = 0.0
        self.angular = 0.0
        self.timer = self.create_timer(0.05, self.publish_velocity)

    def publish_velocity(self):
        msg = Twist()
        msg.linear.x = self.linear
        msg.angular.z = self.angular
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = ArrowRemote()
    pygame.init()
    screen = pygame.display.set_mode((420, 300))
    pygame.display.set_caption("ROS 2 Robot Remote - Arrow Keys")
    font = pygame.font.Font(None, 30)
    clock = pygame.time.Clock()
    running = True

    while running and rclpy.ok():
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

        keys = pygame.key.get_pressed()
        node.linear = 0.0
        node.angular = 0.0

        if keys[pygame.K_UP]:
            node.linear = 0.15
        elif keys[pygame.K_DOWN]:
            node.linear = -0.15

        if keys[pygame.K_LEFT]:
            node.angular = 0.4
        elif keys[pygame.K_RIGHT]:
            node.angular = -0.4

        rclpy.spin_once(node, timeout_sec=0)
        screen.fill((30, 35, 45))
        lines = [
            "ROBOT REMOTE",
            "",
            "UP    : Forward",
            "DOWN  : Reverse",
            "LEFT  : Turn left",
            "RIGHT : Turn right",
            "",
            "Release keys to STOP",
            "Close window to exit"
        ]
        for i, line in enumerate(lines):
            screen.blit(font.render(line, True, (255, 255, 255)), (45, 20 + i * 30))
        pygame.display.flip()
        clock.tick(30)

    node.linear = 0.0
    node.angular = 0.0
    node.publish_velocity()
    pygame.quit()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
