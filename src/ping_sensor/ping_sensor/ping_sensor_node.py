import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy
)


class PingSensorNode(Node):

    def __init__(self):
        super().__init__('ping_sensor_node')

        # Parameter konfigurasi
        self.declare_parameter('monitoring_enabled', True)
        self.declare_parameter('monitoring_rate_hz', 20.0)
        self.declare_parameter('log_every_n', 100)

        self.monitoring_enabled = bool(
            self.get_parameter('monitoring_enabled').value
        )

        self.monitoring_rate = float(
            self.get_parameter('monitoring_rate_hz').value
        )

        self.log_every_n = int(
            self.get_parameter('log_every_n').value
        )

        if self.monitoring_rate <= 0:
            raise ValueError('monitoring_rate_hz harus lebih dari 0')

        if self.log_every_n < 0:
            raise ValueError('log_every_n tidak boleh negatif')

        # QoS monitoring: BEST_EFFORT
        monitoring_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        # QoS command dan ACK: RELIABLE
        command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        # Publisher monitoring
        self.monitoring_pub = self.create_publisher(
            String,
            '/ping/monitoring',
            monitoring_qos
        )

        # Subscriber command dari GCS
        self.command_sub = self.create_subscription(
            String,
            '/ping360/command',
            self.command_callback,
            command_qos
        )

        # Publisher konfirmasi penerimaan command
        self.ack_pub = self.create_publisher(
            String,
            '/ping360/command_ack',
            command_qos
        )

        self.sequence = 0
        self.start_time = time.monotonic()

        self.timer = None

        if self.monitoring_enabled:
            self.start_monitoring()

        self.get_logger().info('Ping Sensor Node started')
        self.get_logger().info(
            f'Monitoring enabled: {self.monitoring_enabled}'
        )
        self.get_logger().info(
            f'Monitoring rate: {self.monitoring_rate} Hz'
        )

    def start_monitoring(self):

        if self.timer is not None:
            self.timer.cancel()

        period = 1.0 / self.monitoring_rate

        self.timer = self.create_timer(
            period,
            self.publish_monitoring
        )

        self.get_logger().info(
            f'Monitoring started at {self.monitoring_rate} Hz'
        )

    def publish_monitoring(self):

        elapsed = time.monotonic() - self.start_time

        data = {
            'sequence': self.sequence,
            'timestamp': time.time(),
            'angle': (self.sequence * 5) % 360,
            'distance': 5.0 + math.sin(elapsed) * 0.5,
            'intensity': 100 + int(20 * math.sin(elapsed * 2))
        }

        msg = String()
        msg.data = json.dumps(data)

        self.monitoring_pub.publish(msg)

        # Kurangi log agar tidak membebani benchmark
        if (
            self.log_every_n > 0
            and self.sequence % self.log_every_n == 0
        ):
            self.get_logger().info(
                f'Monitoring sent | Seq: {self.sequence}'
            )

        self.sequence += 1

    def command_callback(self, msg):

        received_time = time.time()

        try:
            command_data = json.loads(msg.data)

            command_sequence = int(command_data['sequence'])
            command_timestamp = float(command_data['timestamp'])

            command_name = command_data.get(
                'command',
                'UNKNOWN'
            )

            self.get_logger().info(
                f'Command received | Seq: {command_sequence} '
                f'| Command: {command_name}'
            )

            # Kirim konfirmasi penerimaan ke GCS
            ack_data = {
                'sequence': command_sequence,
                'command': command_name,
                'status': 'RECEIVED',
                'command_timestamp': command_timestamp,
                'received_timestamp': received_time
            }

        except (ValueError, KeyError, TypeError, json.JSONDecodeError):

            self.get_logger().warning(
                'Invalid command received'
            )

            ack_data = {
                'status': 'INVALID',
                'received_timestamp': received_time
            }

        ack_msg = String()
        ack_msg.data = json.dumps(ack_data)

        self.ack_pub.publish(ack_msg)


def main(args=None):

    rclpy.init(args=args)

    node = PingSensorNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()