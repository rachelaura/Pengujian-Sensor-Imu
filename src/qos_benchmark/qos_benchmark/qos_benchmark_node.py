import json
import time
import csv
import os
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy
)


class QoSBenchmarkNode(Node):

    def __init__(self):
        super().__init__('qos_benchmark_node')

        # Parameter pengujian
        self.declare_parameter('duration_sec', 60.0)
        self.declare_parameter('report_interval_sec', 1.0)
        self.declare_parameter('connection_timeout_sec', 2.0)
        self.declare_parameter(
            'csv_path',
            os.path.expanduser('~/ros2_ws/benchmark_results')
        )

        self.duration_sec = float(
            self.get_parameter('duration_sec').value
        )
        self.report_interval = float(
            self.get_parameter('report_interval_sec').value
        )
        self.connection_timeout = float(
            self.get_parameter('connection_timeout_sec').value
        )
        output_dir = os.path.expanduser(
            self.get_parameter('csv_path').value
        )

        if (
            self.duration_sec <= 0
            or self.report_interval <= 0
            or self.connection_timeout <= 0
        ):
            raise ValueError(
                'Duration, report interval, dan connection timeout harus > 0'
            )

        os.makedirs(output_dir, exist_ok=True)

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_file = os.path.join(
            output_dir,
            f'dds_benchmark_{timestamp}.csv'
        )

        # QoS monitoring: BEST_EFFORT
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        self.subscription = self.create_subscription(
            String,
            '/ping/monitoring',
            self.monitoring_callback,
            qos
        )

        reliable_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.command_subscription = self.create_subscription(
            String,
            '/ping360/command',
            self.command_callback,
            reliable_qos
        )

        self.ack_subscription = self.create_subscription(
            String,
            '/ping360/command_ack',
            self.ack_callback,
            reliable_qos
        )

        # Statistik kumulatif
        self.received = 0
        self.lost = 0
        self.last_sequence = None
        self.total_bytes = 0
        self.latencies = []
        self.commands_observed = 0
        self.commands_acknowledged = 0
        self.command_ack_latencies = []
        self.latest_monitoring = None

        # Statistik interval
        self.interval_received = 0
        self.interval_lost = 0
        self.interval_bytes = 0
        self.interval_latencies = []
        self.interval_commands_observed = 0
        self.interval_commands_acknowledged = 0
        self.interval_command_ack_latencies = []

        self.start_time = time.monotonic()
        self.last_report = self.start_time
        self.last_monitoring_time = None
        self.last_command_time = None
        self.last_ack_time = None
        self.finished = False

        # Siapkan CSV
        self.csv_handle = open(
            self.csv_file,
            mode='w',
            newline=''
        )

        self.csv_writer = csv.writer(self.csv_handle)
        self.csv_columns = [
            'record_type',
            'elapsed_sec',
            'duration_sec',
            'ping360_status',
            'gcs_status',
            'ack_status',
            'link_status',
            'monitoring_sequence',
            'monitoring_angle_deg',
            'monitoring_distance_m',
            'monitoring_intensity',
            'monitoring_received_total',
            'monitoring_received_interval',
            'lost_detected_total',
            'lost_detected_interval',
            'packet_loss_percent_detected',
            'communication_rate_hz',
            'interval_communication_rate_hz',
            'throughput_kbps',
            'interval_throughput_kbps',
            'latency_avg_ms',
            'latency_min_ms',
            'latency_max_ms',
            'latency_p95_ms',
            'interval_latency_avg_ms',
            'interval_latency_min_ms',
            'interval_latency_max_ms',
            'interval_latency_p95_ms',
            'commands_observed_total',
            'commands_observed_interval',
            'commands_acknowledged_total',
            'commands_acknowledged_interval',
            'command_ack_latency_avg_ms',
            'command_ack_latency_min_ms',
            'command_ack_latency_max_ms',
            'command_ack_latency_p95_ms',
            'interval_command_ack_latency_avg_ms',
            'interval_command_ack_latency_min_ms',
            'interval_command_ack_latency_max_ms',
            'interval_command_ack_latency_p95_ms'
        ]
        self.csv_writer.writerow(self.csv_columns)

        self.get_logger().info('QoS Benchmark Node started')
        self.get_logger().info(
            f'Duration: {self.duration_sec:.1f} seconds'
        )
        self.get_logger().info(
            f'Connection timeout: {self.connection_timeout:.1f} seconds'
        )
        self.get_logger().info(
            f'CSV output: {self.csv_file}'
        )

        self.timer = self.create_timer(
            self.report_interval,
            self.report_metrics
        )

    def monitoring_callback(self, msg):

        if self.finished:
            return

        receive_time = time.time()

        try:
            data = json.loads(msg.data)

            sequence = int(data['sequence'])
            sent_time = float(data['timestamp'])

            latency = (receive_time - sent_time) * 1000

            # Abaikan latency negatif akibat perbedaan jam
            # atau timestamp yang tidak valid.
            if latency < 0:
                return

            self.last_monitoring_time = time.monotonic()
            self.latest_monitoring = data
            message_size = len(msg.data.encode('utf-8'))

            self.latencies.append(latency)
            self.interval_latencies.append(latency)

            self.received += 1
            self.interval_received += 1

            self.total_bytes += message_size
            self.interval_bytes += message_size

            # Deteksi paket hilang berdasarkan sequence gap.
            if self.last_sequence is not None:
                if sequence > self.last_sequence + 1:
                    missing = sequence - self.last_sequence - 1
                    self.lost += missing
                    self.interval_lost += missing

            if self.last_sequence is None or sequence > self.last_sequence:
                self.last_sequence = sequence

        except (ValueError, KeyError, TypeError, json.JSONDecodeError):
            self.get_logger().warning(
                'Invalid monitoring message received'
            )

    def command_callback(self, msg):

        if self.finished:
            return

        try:
            data = json.loads(msg.data)
            int(data['sequence'])
            float(data['timestamp'])

            self.last_command_time = time.monotonic()
            self.commands_observed += 1
            self.interval_commands_observed += 1

        except (ValueError, KeyError, TypeError, json.JSONDecodeError):
            self.get_logger().warning(
                'Invalid command message received by benchmark'
            )

    def ack_callback(self, msg):

        if self.finished:
            return

        try:
            data = json.loads(msg.data)
            if data['status'] != 'RECEIVED':
                self.get_logger().warning(
                    'Command acknowledgement status is not RECEIVED'
                )
                return

            int(data['sequence'])
            command_timestamp = float(data['command_timestamp'])

            latency = (time.time() - command_timestamp) * 1000
            if latency < 0:
                self.get_logger().warning(
                    'Ignoring negative command acknowledgement latency'
                )
                return

            self.last_ack_time = time.monotonic()
            self.commands_acknowledged += 1
            self.interval_commands_acknowledged += 1
            self.command_ack_latencies.append(latency)
            self.interval_command_ack_latencies.append(latency)

        except (ValueError, KeyError, TypeError, json.JSONDecodeError):
            self.get_logger().warning(
                'Invalid command acknowledgement received'
            )

    def get_connection_status(self, last_seen, now):

        if last_seen is None:
            return 'WAITING'

        if now - last_seen <= self.connection_timeout:
            return 'CONNECTED'

        return 'DISCONNECTED'

    def get_link_status(self, now):

        ping360_status = self.get_connection_status(
            self.last_monitoring_time,
            now
        )
        gcs_status = self.get_connection_status(
            self.last_command_time,
            now
        )
        ack_status = self.get_connection_status(self.last_ack_time, now)

        if all(
            status == 'CONNECTED'
            for status in (ping360_status, gcs_status, ack_status)
        ):
            link_status = 'CONNECTED'
        elif 'DISCONNECTED' in (ping360_status, gcs_status, ack_status):
            link_status = 'DISCONNECTED'
        else:
            link_status = 'WAITING'

        return ping360_status, gcs_status, ack_status, link_status

    def calculate_latency(self, values):

        if not values:
            return 0.0, 0.0, 0.0, 0.0

        sorted_values = sorted(values)

        avg = sum(sorted_values) / len(sorted_values)
        minimum = sorted_values[0]
        maximum = sorted_values[-1]

        # Percentile 95 menggunakan nearest-rank method.
        index = max(0, int(0.95 * len(sorted_values) + 0.999999) - 1)
        p95 = sorted_values[index]

        return avg, minimum, maximum, p95

    def save_csv_row(self, values):

        self.csv_writer.writerow([
            values.get(column, '')
            for column in self.csv_columns
        ])

        self.csv_handle.flush()

    def build_metrics_row(
        self,
        record_type,
        elapsed,
        interval,
        interval_latency,
        interval_ack_latency
    ):

        expected_detected = self.received + self.lost
        loss_rate = (
            self.lost / expected_detected * 100
            if expected_detected > 0 else 0
        )
        total_latency = self.calculate_latency(self.latencies)
        total_ack_latency = self.calculate_latency(
            self.command_ack_latencies
        )
        latest = self.latest_monitoring or {}
        ping360_status, gcs_status, ack_status, link_status = (
            self.get_link_status(time.monotonic())
        )

        return {
            'record_type': record_type,
            'elapsed_sec': f'{elapsed:.2f}',
            'duration_sec': f'{self.duration_sec:.2f}',
            'ping360_status': ping360_status,
            'gcs_status': gcs_status,
            'ack_status': ack_status,
            'link_status': link_status,
            'monitoring_sequence': latest.get('sequence', ''),
            'monitoring_angle_deg': latest.get('angle', ''),
            'monitoring_distance_m': latest.get('distance', ''),
            'monitoring_intensity': latest.get('intensity', ''),
            'monitoring_received_total': self.received,
            'monitoring_received_interval': self.interval_received,
            'lost_detected_total': self.lost,
            'lost_detected_interval': self.interval_lost,
            'packet_loss_percent_detected': f'{loss_rate:.2f}',
            'communication_rate_hz': (
                f'{self.received / elapsed:.2f}' if elapsed > 0 else '0.00'
            ),
            'interval_communication_rate_hz': (
                f'{self.interval_received / interval:.2f}'
                if interval > 0 else '0.00'
            ),
            'throughput_kbps': (
                f'{self.total_bytes / elapsed / 1024:.2f}'
                if elapsed > 0 else '0.00'
            ),
            'interval_throughput_kbps': (
                f'{self.interval_bytes / interval / 1024:.2f}'
                if interval > 0 else '0.00'
            ),
            'latency_avg_ms': f'{total_latency[0]:.3f}',
            'latency_min_ms': f'{total_latency[1]:.3f}',
            'latency_max_ms': f'{total_latency[2]:.3f}',
            'latency_p95_ms': f'{total_latency[3]:.3f}',
            'interval_latency_avg_ms': f'{interval_latency[0]:.3f}',
            'interval_latency_min_ms': f'{interval_latency[1]:.3f}',
            'interval_latency_max_ms': f'{interval_latency[2]:.3f}',
            'interval_latency_p95_ms': f'{interval_latency[3]:.3f}',
            'commands_observed_total': self.commands_observed,
            'commands_observed_interval': self.interval_commands_observed,
            'commands_acknowledged_total': self.commands_acknowledged,
            'commands_acknowledged_interval': (
                self.interval_commands_acknowledged
            ),
            'command_ack_latency_avg_ms': (
                f'{total_ack_latency[0]:.3f}'
            ),
            'command_ack_latency_min_ms': (
                f'{total_ack_latency[1]:.3f}'
            ),
            'command_ack_latency_max_ms': (
                f'{total_ack_latency[2]:.3f}'
            ),
            'command_ack_latency_p95_ms': (
                f'{total_ack_latency[3]:.3f}'
            ),
            'interval_command_ack_latency_avg_ms': (
                f'{interval_ack_latency[0]:.3f}'
            ),
            'interval_command_ack_latency_min_ms': (
                f'{interval_ack_latency[1]:.3f}'
            ),
            'interval_command_ack_latency_max_ms': (
                f'{interval_ack_latency[2]:.3f}'
            ),
            'interval_command_ack_latency_p95_ms': (
                f'{interval_ack_latency[3]:.3f}'
            )
        }

    def format_monitoring_data(self):

        if self.latest_monitoring is None:
            return 'No monitoring data received'

        data = self.latest_monitoring
        return (
            f"Seq: {data.get('sequence', 'N/A')} | "
            f"Angle: {data.get('angle', 'N/A')} deg | "
            f"Distance: {data.get('distance', 'N/A')} m | "
            f"Intensity: {data.get('intensity', 'N/A')}"
        )

    def report_metrics(self):

        if self.finished:
            return

        now = time.monotonic()
        elapsed = now - self.start_time
        interval = now - self.last_report

        if elapsed >= self.duration_sec:
            self.finish_test(elapsed)
            return

        if interval <= 0:
            return

        interval_latency = self.calculate_latency(
            self.interval_latencies
        )
        interval_ack_latency = self.calculate_latency(
            self.interval_command_ack_latencies
        )
        row = self.build_metrics_row(
            'interval',
            elapsed,
            interval,
            interval_latency,
            interval_ack_latency
        )
        ping360_status, gcs_status, ack_status, link_status = (
            self.get_link_status(now)
        )

        self.get_logger().info(
            f'\n===== DDS BENCHMARK =====\n'
            f'Duration             : {elapsed:.1f} / '
            f'{self.duration_sec:.1f} s\n'
            f'Ping360-GCS Link     : {link_status}\n'
            f'Ping360 / GCS / ACK  : {ping360_status} / '
            f'{gcs_status} / {ack_status}\n'
            f'Monitoring (latest)  : {self.format_monitoring_data()}\n'
            f'Commands observed    : {self.commands_observed}\n'
            f'Command ACK received : {self.commands_acknowledged}\n'
            f'Monitoring received  : {self.received}\n'
            f'Lost (sequence gap)  : {self.lost}\n'
            f'Packet Loss detected : {row["packet_loss_percent_detected"]} %\n'
            f'Communication rate   : {row["communication_rate_hz"]} Hz\n'
            f'Interval rate        : '
            f'{row["interval_communication_rate_hz"]} Hz\n'
            f'Monitoring latency   : avg {row["latency_avg_ms"]} ms, '
            f'P95 {row["latency_p95_ms"]} ms '
            f'(interval avg {row["interval_latency_avg_ms"]} ms)\n'
            f'Command ACK latency  : '
            f'avg {row["command_ack_latency_avg_ms"]} ms '
            f'(interval avg '
            f'{row["interval_command_ack_latency_avg_ms"]} ms)\n'
            f'Throughput           : {row["throughput_kbps"]} KB/s\n'
            f'Interval throughput : '
            f'{row["interval_throughput_kbps"]} KB/s\n'
            f'========================'
        )

        self.save_csv_row(row)

        # Reset statistik interval
        self.interval_received = 0
        self.interval_lost = 0
        self.interval_bytes = 0
        self.interval_latencies = []
        self.interval_commands_observed = 0
        self.interval_commands_acknowledged = 0
        self.interval_command_ack_latencies = []
        self.last_report = now

    def finish_test(self, elapsed):

        if self.finished:
            return

        self.finished = True

        now = time.monotonic()
        interval = now - self.last_report
        row = self.build_metrics_row(
            'final',
            elapsed,
            interval,
            self.calculate_latency(self.interval_latencies),
            self.calculate_latency(self.interval_command_ack_latencies)
        )
        self.save_csv_row(row)

        ping360_status, gcs_status, ack_status, link_status = (
            self.get_link_status(now)
        )
        avg, minimum, maximum, p95 = self.calculate_latency(self.latencies)
        ack_avg = self.calculate_latency(self.command_ack_latencies)[0]

        self.get_logger().info(
            f'\n===== FINAL DDS BENCHMARK =====\n'
            f'Duration             : {elapsed:.2f} s\n'
            f'Ping360-GCS Link     : {link_status}\n'
            f'Ping360 / GCS / ACK  : {ping360_status} / '
            f'{gcs_status} / {ack_status}\n'
            f'Monitoring (latest)  : {self.format_monitoring_data()}\n'
            f'Commands observed    : {self.commands_observed}\n'
            f'Command ACK received : {self.commands_acknowledged}\n'
            f'Monitoring received  : {self.received}\n'
            f'Lost (sequence gap)  : {self.lost}\n'
            f'Packet Loss detected : '
            f'{row["packet_loss_percent_detected"]} %\n'
            f'Communication rate   : '
            f'{row["communication_rate_hz"]} Hz\n'
            f'Latency avg/min/max  : {avg:.2f} / {minimum:.2f} / '
            f'{maximum:.2f} ms\n'
            f'Latency P95          : {p95:.2f} ms\n'
            f'Command ACK latency  : {ack_avg:.2f} ms avg\n'
            f'Throughput           : {row["throughput_kbps"]} KB/s\n'
            f'CSV Saved            : {self.csv_file}\n'
            f'=============================='
        )

        self.timer.cancel()
        self.csv_handle.close()

    def destroy_node(self):

        if hasattr(self, 'csv_handle') and not self.csv_handle.closed:
            self.csv_handle.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)
    node = QoSBenchmarkNode()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if not node.finished:
            node.finish_test(time.monotonic() - node.start_time)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
