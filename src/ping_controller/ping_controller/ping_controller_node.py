import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class PingControllerNode(Node):

    def __init__(self):
        super().__init__('ping_controller_node')

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.publisher = self.create_publisher(
            String,
            '/ping360/command',
            qos
        )

        self.sequence = 0

        # Mengirim command setiap 200 ms (5 Hz)
        self.timer = self.create_timer(
            0.2,
            self.publish_command
        )

        self.get_logger().info('Ping Controller Node started')

    def publish_command(self):

        command = {
            'sequence': self.sequence,
            'timestamp': time.time(),
            'command': 'PING360_SCAN',
            'angle': (self.sequence * 10) % 360
        }

        msg = String()
        msg.data = json.dumps(command)

        self.publisher.publish(msg)

        self.get_logger().info(
            f"Command sent | Seq: {self.sequence}"
        )

        self.sequence += 1


def main(args=None):

    rclpy.init(args=args)
    node = PingControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()