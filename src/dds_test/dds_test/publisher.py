import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TestPublisher(Node):
    def __init__(self):
        super().__init__('test_publisher')

        self.publisher = self.create_publisher(
            String,
            '/dds_test',
            10
        )

        self.counter = 0
        self.timer = self.create_timer(0.5, self.publish_message)

    def publish_message(self):
        msg = String()
        msg.data = f'Ping360 Test Message {self.counter}'

        self.publisher.publish(msg)

        self.get_logger().info(f'Mengirim: {msg.data}')
        self.counter += 1


def main(args=None):
    rclpy.init(args=args)

    node = TestPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()