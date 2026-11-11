import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from depth_sensor_sim.protocol import decode_depth_sample
from depth_sensor_sim.qos import create_depth_qos


class GcsSubscriberNode(Node):
    """Receive depth samples at the ground control station."""

    def __init__(self):
        super().__init__('gcs_subscriber_node')
        self.declare_parameter('reliability', 'BEST_EFFORT')
        self.declare_parameter('idle_timeout_sec', 2.0)
        self.declare_parameter('test_timeout_sec', 150.0)
        reliability = str(
            self.get_parameter('reliability').value
        ).upper()
        self.idle_timeout_sec = float(
            self.get_parameter('idle_timeout_sec').value
        )
        self.test_timeout_sec = float(
            self.get_parameter('test_timeout_sec').value
        )
        if (
            self.idle_timeout_sec <= 0
            or self.test_timeout_sec <= self.idle_timeout_sec
        ):
            raise ValueError(
                'idle_timeout_sec must be positive and test_timeout_sec '
                'must exceed it'
            )
        self.received = 0
        self.started_at = time.monotonic()
        self.last_received_ns = None
        self.finished = False
        self.subscription = self.create_subscription(
            String,
            '/depth/data',
            self.receive_depth,
            create_depth_qos(reliability),
        )
        self.check_timer = self.create_timer(
            min(0.5, self.idle_timeout_sec / 2.0),
            self.check_completion,
        )
        self.get_logger().info(
            f'Subscribed to /depth/data; reliability={reliability}'
        )

    def receive_depth(self, message):
        sequence, sent_ns, depth_m = decode_depth_sample(message.data)
        self.received += 1
        received_ns = time.monotonic_ns()
        self.last_received_ns = received_ns
        latency_ms = (received_ns - sent_ns) / 1_000_000.0
        self.get_logger().info(
            f'Received #{sequence}: depth={depth_m:.2f} m | '
            f'latency={latency_ms:.3f} ms | total={self.received}'
        )

    def check_completion(self):
        if self.last_received_ns is not None:
            idle_sec = (
                time.monotonic_ns() - self.last_received_ns
            ) / 1_000_000_000.0
            if idle_sec >= self.idle_timeout_sec:
                self.get_logger().info(
                    f'No data for {self.idle_timeout_sec:g} seconds; '
                    f'total received={self.received}'
                )
                self.check_timer.cancel()
                self.finished = True
                return

        if time.monotonic() - self.started_at >= self.test_timeout_sec:
            self.get_logger().error(
                'Timed out before receiving depth data'
            )
            self.check_timer.cancel()
            self.finished = True


def main(args=None):
    rclpy.init(args=args)
    node = GcsSubscriberNode()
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
