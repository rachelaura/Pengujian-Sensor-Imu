import csv
import os
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from depth_sensor_sim.protocol import decode_depth_sample
from depth_sensor_sim.qos import create_depth_qos


class DepthBenchmarkNode(Node):
    """Measure one-way depth topic delivery and write one CSV result."""

    def __init__(self):
        super().__init__('depth_benchmark_node')
        self.declare_parameter('reliability', 'BEST_EFFORT')
        self.declare_parameter('expected_messages', 1000)
        self.declare_parameter('idle_timeout_sec', 2.0)
        self.declare_parameter('test_timeout_sec', 150.0)
        self.declare_parameter('report_interval_sec', 1.0)
        self.declare_parameter(
            'csv_directory',
            os.path.expanduser('~/ros2_ws/benchmark_results'),
        )

        self.reliability = str(
            self.get_parameter('reliability').value
        ).upper()
        self.expected_messages = int(
            self.get_parameter('expected_messages').value
        )
        self.idle_timeout_sec = float(
            self.get_parameter('idle_timeout_sec').value
        )
        self.test_timeout_sec = float(
            self.get_parameter('test_timeout_sec').value
        )
        self.report_interval_sec = float(
            self.get_parameter('report_interval_sec').value
        )
        self.csv_directory = os.path.expanduser(
            str(self.get_parameter('csv_directory').value)
        )
        if (
            self.expected_messages <= 0
            or self.idle_timeout_sec <= 0
            or self.test_timeout_sec <= self.idle_timeout_sec
            or self.report_interval_sec <= 0
        ):
            raise ValueError(
                'expected_messages and idle_timeout_sec must be positive; '
                'test_timeout_sec must exceed idle_timeout_sec and '
                'report_interval_sec must be positive'
            )

        os.makedirs(self.csv_directory, exist_ok=True)
        self.csv_path = os.path.join(
            self.csv_directory,
            'depth_benchmark_{}_{}.csv'.format(
                self.reliability,
                datetime.now().strftime('%Y%m%d_%H%M%S_%f'),
            ),
        )

        self.sequences = set()
        self.latencies_ms = []
        self.jitter_samples_ms = []
        self.previous_latency_ms = None
        self.payload_bytes = 0
        self.first_received_ns = None
        self.last_received_ns = None
        self.started_at = time.monotonic()
        self.last_report_at = self.started_at
        self.finished = False

        self.subscription = self.create_subscription(
            String,
            '/depth/data',
            self.receive_depth,
            create_depth_qos(self.reliability),
        )
        self.check_timer = self.create_timer(
            min(0.5, self.idle_timeout_sec / 2.0),
            self.check_completion,
        )
        self.get_logger().info(
            f'Benchmarking /depth/data; reliability={self.reliability}, '
            f'expected={self.expected_messages}'
        )

    def receive_depth(self, message):
        sequence, sent_ns, _ = decode_depth_sample(message.data)
        if sequence < 1 or sequence > self.expected_messages:
            self.get_logger().warning(
                f'Ignoring out-of-range sequence number: {sequence}'
            )
            return
        if sequence in self.sequences:
            return

        received_ns = time.monotonic_ns()
        self.sequences.add(sequence)
        latency_ms = (received_ns - sent_ns) / 1_000_000.0
        self.latencies_ms.append(latency_ms)
        if self.previous_latency_ms is not None:
            self.jitter_samples_ms.append(
                abs(latency_ms - self.previous_latency_ms)
            )
        self.previous_latency_ms = latency_ms
        self.payload_bytes += len(message.data.encode('utf-8'))
        if self.first_received_ns is None:
            self.first_received_ns = received_ns
            self.last_report_at = time.monotonic()
        self.last_received_ns = received_ns

    def check_completion(self):
        if self.finished:
            return

        now = time.monotonic()
        receiving_recently = (
            self.last_received_ns is not None
            and (
                time.monotonic_ns() - self.last_received_ns
            ) / 1_000_000_000.0 < self.idle_timeout_sec
        )
        if (
            self.first_received_ns is not None
            and len(self.sequences) < self.expected_messages
            and receiving_recently
            and now - self.last_report_at >= self.report_interval_sec
        ):
            self.print_live_status()
            self.last_report_at = now

        if self.last_received_ns is not None:
            idle_sec = (
                time.monotonic_ns() - self.last_received_ns
            ) / 1_000_000_000.0
            if idle_sec >= self.idle_timeout_sec:
                self.write_result()
                self.finished = True
                self.check_timer.cancel()
                return

        if now - self.started_at >= self.test_timeout_sec:
            self.get_logger().error(
                'Timed out before receiving depth data; no CSV was written'
            )
            self.finished = True
            self.check_timer.cancel()

    def print_live_status(self):
        elapsed_sec = 0.0
        if self.first_received_ns is not None:
            elapsed_sec = max(
                (time.monotonic_ns() - self.first_received_ns)
                / 1_000_000_000.0,
                0.0,
            )
        received = len(self.sequences)
        lost = max(
            (max(self.sequences) if self.sequences else 0) - received,
            0,
        )
        loss_rate = (
            lost / max(self.sequences) * 100.0 if self.sequences else 0.0
        )
        publishing_rate = (
            max(received - 1, 0) / elapsed_sec if elapsed_sec > 0 else 0.0
        )
        throughput = (
            self.payload_bytes / elapsed_sec if elapsed_sec > 0 else 0.0
        )
        print(
            f'\rBenchmark {self.reliability} | '
            f'Durasi {elapsed_sec:6.1f} dtk | '
            f'Seq {max(self.sequences) if self.sequences else 0:4d}/'
            f'{self.expected_messages} | '
            f'Diterima {received:4d} | Loss {loss_rate:6.2f}% | '
            f'Rate {publishing_rate:5.2f} pesan/dtk | '
            f'Throughput {throughput:7.1f} byte/dtk',
            end='',
            flush=True,
        )

    def write_result(self):
        received = len(self.sequences)
        lost = self.expected_messages - received
        loss_rate = lost / self.expected_messages * 100.0
        duration_sec = 0.0
        if (
            self.first_received_ns is not None
            and self.last_received_ns is not None
        ):
            duration_sec = (
                self.last_received_ns - self.first_received_ns
            ) / 1_000_000_000.0

        communication_rate_hz = (
            max(received - 1, 0) / duration_sec if duration_sec > 0 else 0.0
        )
        throughput_bytes_per_sec = (
            self.payload_bytes / duration_sec if duration_sec > 0 else 0.0
        )
        average_latency_ms = (
            sum(self.latencies_ms) / len(self.latencies_ms)
            if self.latencies_ms
            else 0.0
        )
        minimum_latency_ms = (
            min(self.latencies_ms) if self.latencies_ms else 0.0
        )
        maximum_latency_ms = (
            max(self.latencies_ms) if self.latencies_ms else 0.0
        )
        average_jitter_ms = (
            sum(self.jitter_samples_ms) / len(self.jitter_samples_ms)
            if self.jitter_samples_ms
            else 0.0
        )
        bandwidth_kbps = throughput_bytes_per_sec * 8.0 / 1000.0
        columns = [
            'timestamp_local',
            'topic',
            'reliability',
            'history',
            'depth',
            'durability',
            'expected_messages',
            'received_messages',
            'lost_messages',
            'loss_rate_percent',
            'average_latency_ms',
            'minimum_latency_ms',
            'maximum_latency_ms',
            'average_jitter_ms',
            'communication_rate_hz',
            'throughput_payload_bytes_per_sec',
            'bandwidth_kbps',
            'payload_bytes_received',
            'measurement_duration_sec',
        ]
        values = [
            datetime.now().isoformat(timespec='seconds'),
            '/depth/data',
            self.reliability,
            'KEEP_LAST',
            5,
            'VOLATILE',
            self.expected_messages,
            received,
            lost,
            f'{loss_rate:.6f}',
            f'{average_latency_ms:.6f}',
            f'{minimum_latency_ms:.6f}',
            f'{maximum_latency_ms:.6f}',
            f'{average_jitter_ms:.6f}',
            f'{communication_rate_hz:.6f}',
            f'{throughput_bytes_per_sec:.6f}',
            f'{bandwidth_kbps:.6f}',
            self.payload_bytes,
            f'{duration_sec:.6f}',
        ]
        with open(self.csv_path, 'w', newline='', encoding='utf-8') as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(columns)
            writer.writerow(values)

        print()
        separator = '=' * 54
        print(separator)
        print('          HASIL BENCHMARK DEPTH SENSOR')
        print(separator)
        print(f'QoS reliability       : {self.reliability}')
        print(f'Durasi                : {duration_sec:.2f} detik')
        print(
            f'Pesan diterima        : {received}/{self.expected_messages}'
        )
        print(f'Pesan sequence        : {max(self.sequences) if self.sequences else 0}')
        print(f'Packet loss seq.      : {lost}')
        print(f'Packet loss           : {loss_rate:.2f} %')
        print(f'Publishing rate       : {communication_rate_hz:.2f} pesan/detik')
        print(f'Throughput            : {throughput_bytes_per_sec:.2f} byte/detik')
        print(f'Bandwidth             : {bandwidth_kbps:.2f} kbit/detik')
        print(f'Latency rata-rata     : {average_latency_ms:.3f} ms')
        print(f'Latency minimum       : {minimum_latency_ms:.3f} ms')
        print(f'Latency maksimum      : {maximum_latency_ms:.3f} ms')
        print(f'Jitter                : {average_jitter_ms:.3f} ms')
        print(separator)
        print(f'CSV                   : {self.csv_path}')
        print(separator, flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = DepthBenchmarkNode()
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
