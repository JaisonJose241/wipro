import rclpy
from rclpy.node import Node


class Orchestrator(Node):
    def __init__(self):
        super().__init__('orchestrator')
        self.get_logger().info('Orchestrator placeholder running')


def main():
    rclpy.init()
    node = Orchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()