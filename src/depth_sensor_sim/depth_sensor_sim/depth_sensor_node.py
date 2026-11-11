import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from depth_sensor_sim.protocol import encode_depth_sample
from depth_sensor_sim.qos import create_depth_qos


class DepthSensorNode(Node):
    """Publish a fixed run of synthetic depth samples."""

    def __init__(self):
        super().__init__('depth_sensor_node')
        self.declare_parameter('reliability', 'BEST_EFFORT')
        self.declare_parameter('frequency_hz', 10.0)
        self.declare_parameter('total_messages', 1000)
        self.declare_parameter('depth_step_m', 0.01)
        self.declare_parameter('startup_timeout_sec', 30.0)

        self.reliability = str(
            self.get_parameter('reliability').value
        ).upper()
        self.frequency_hz = float(
            self.get_parameter('frequency_hz').value
        )
        self.total_messages = int(
            self.get_parameter('total_messages').value
        )
        self.depth_step_m = float(
            self.get_parameter('depth_step_m').value
        )
        self.startup_timeout_sec = float(
            self.get_parameter('startup_timeout_sec').value
        )
        if (
            self.frequency_hz <= 0
            or self.total_messages <= 0
            or self.depth_step_m <= 0
            or self.startup_timeout_sec <= 0
        ):
            raise ValueError('All numeric parameters must be greater than 0')

        self.publisher = self.create_publisher(
            String,
            '/depth/data',
            create_depth_qos(self.reliability),
        )
        self.sequence = 0
        self.started_at = time.monotonic()
        self.streaming = False
        self.final_published_at = None
        self.finished = False
        self.timer = self.create_timer(
            1.0 / self.frequency_hz,
            self.publish_depth,
        )
        self.get_logger().info(
            f'Waiting for 2 subscribers; reliability={self.reliability}'
        )

    def publish_depth(self):
        if self.final_published_at is not None:
            if time.monotonic() - self.final_published_at >= 1.0:
                self.finished = True
            return

        if not self.streaming:
            if self.publisher.get_subscription_count() < 2:
                if (
                    time.monotonic() - self.started_at
                    >= self.startup_timeout_sec
                ):
                    self.get_logger().error(
                        'Timed out waiting for both matching subscribers'
                    )
                    self.finished = True
                return

            self.streaming = True
            self.get_logger().info(
                f'Starting {self.total_messages} messages at '
                f'{self.frequency_hz:g} Hz'
            )

        self.sequence += 1
        depth_m = self.sequence * self.depth_step_m
        message = String()
        message.data = encode_depth_sample(
            self.sequence,
            time.monotonic_ns(),
            depth_m,
        )
        self.publisher.publish(message)
        self.get_logger().info(
            f'Sent #{self.sequence}/{self.total_messages}: '
            f'depth={depth_m:.2f} m'
        )

        if self.sequence == self.total_messages:
            self.final_published_at = time.monotonic()
            self.get_logger().info(
                f'Published all {self.total_messages} messages; '
                'allowing final delivery to complete'
            )


def main(args=None):
    rclpy.init(args=args)
    node = DepthSensorNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
