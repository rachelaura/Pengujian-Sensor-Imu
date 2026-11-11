import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message

from sensor_msgs.msg import Imu
from std_msgs.msg import UInt32


DURATION = 60.0


class IMUMonitor(Node):

    def __init__(self):
        super().__init__('imu_dds_monitor')

        self.imu_count = 0
        self.sequence_count = 0
        self.received_bytes = 0
        self.latencies = []
        self.arrival_intervals = []
        self.last_arrival = None
        self.first_sequence = None
        self.last_sequence = None
        self.current_sequence = None
        self.lost_packets = 0
        self.finished = False
        self.summary_printed = False
        self.last_wait_notice = 0.0

        self.start_time = time.monotonic()
        self.end_time = self.start_time + DURATION

        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('sequence_topic', '/imu/sequence')
        self.imu_topic = self.get_parameter('imu_topic').value
        self.sequence_topic = self.get_parameter('sequence_topic').value

        self.imu_sub = self.create_subscription(
            Imu,
            self.imu_topic,
            self.imu_callback,
            qos_profile_sensor_data
        )
        self.sequence_sub = self.create_subscription(
            UInt32,
            self.sequence_topic,
            self.sequence_callback,
            qos_profile_sensor_data
        )
        self.timer = self.create_timer(0.1, self.check_duration)

        print('\n========== LIVE IMU MONITORING ==========')
        print(f'Durasi pengujian : {DURATION:.0f} detik')
        print(f'Topic IMU        : {self.imu_topic}')
        print(f'Topic Sequence   : {self.sequence_topic}')
        print('=========================================\n')
        print('Menunggu data IMU...')

    @staticmethod
    def quaternion_to_euler(quaternion):
        x = quaternion.x
        y = quaternion.y
        z = quaternion.z
        w = quaternion.w

        sin_roll = 2.0 * (w * x + y * z)
        cos_roll = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sin_roll, cos_roll)

        sin_pitch = 2.0 * (w * y - z * x)
        pitch = math.copysign(
            math.pi / 2.0,
            sin_pitch
        ) if abs(sin_pitch) >= 1.0 else math.asin(sin_pitch)

        sin_yaw = 2.0 * (w * z + x * y)
        cos_yaw = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(sin_yaw, cos_yaw)

        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

    def sequence_callback(self, message):
        sequence = message.data
        self.sequence_count += 1
        self.current_sequence = sequence
        if self.first_sequence is None:
            self.first_sequence = sequence

        if self.last_sequence is None:
            self.lost_packets += max(0, sequence - 1)
        else:
            sequence_delta = (sequence - self.last_sequence) & 0xFFFFFFFF
            if 1 < sequence_delta < 0x80000000:
                self.lost_packets += sequence_delta - 1

        self.last_sequence = sequence

    def imu_callback(self, message):
        now = time.monotonic()
        self.imu_count += 1
        self.received_bytes += len(serialize_message(message))

        interval_ms = None
        if self.last_arrival is not None:
            interval_ms = (now - self.last_arrival) * 1000.0
            self.arrival_intervals.append(interval_ms)
        self.last_arrival = now

        orientation = message.orientation
        orientation_available = (
            message.orientation_covariance[0] != -1.0
            and math.sqrt(
                orientation.x**2
                + orientation.y**2
                + orientation.z**2
                + orientation.w**2
            ) > 1e-12
        )
        if orientation_available:
            roll, pitch, yaw = self.quaternion_to_euler(orientation)
            euler = (
                f'Roll: {roll:.2f} deg | Pitch: {pitch:.2f} deg | '
                f'Yaw: {yaw:.2f} deg'
            )
        else:
            euler = 'Roll/Pitch/Yaw: N/A'

        latency_ms = self.get_message_latency_ms(message)
        if latency_ms is not None:
            self.latencies.append(latency_ms)

        sequence = (
            str(self.current_sequence)
            if self.current_sequence is not None
            else 'N/A'
        )
        duration = f'{interval_ms:.3f} ms' if interval_ms is not None else 'N/A'
        latency = f'{latency_ms:.3f} ms' if latency_ms is not None else 'N/A'
        print(
            f'Seq {sequence} | Duration: {duration} | '
            f'Accel: x={message.linear_acceleration.x:.3f}, '
            f'y={message.linear_acceleration.y:.3f}, '
            f'z={message.linear_acceleration.z:.3f} m/s^2 | '
            f'Gyro: x={message.angular_velocity.x:.3f}, '
            f'y={message.angular_velocity.y:.3f}, '
            f'z={message.angular_velocity.z:.3f} rad/s | '
            f'{euler} | Latency: {latency}',
            flush=True
        )

    def get_message_latency_ms(self, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns == 0:
            return None

        latency_ms = (self.get_clock().now().nanoseconds - stamp_ns) / 1_000_000.0
        if latency_ms < 0:
            return None
        return latency_ms

    def check_duration(self):
        now = time.monotonic()
        if self.imu_count == 0 and now - self.last_wait_notice >= 5.0:
            publisher_count = self.count_publishers(self.imu_topic)
            self.get_logger().warning(
                f'Belum menerima pesan IMU dari {self.imu_topic} '
                f'(publisher aktif: {publisher_count}). '
                'Pastikan node publisher berjalan dan topic-nya benar.'
            )
            self.last_wait_notice = now

        if time.monotonic() >= self.end_time:
            self.print_summary()
            self.finished = True
            self.timer.cancel()

    def print_summary(self):
        if self.summary_printed:
            return
        self.summary_printed = True

        duration = time.monotonic() - self.start_time
        sent_count = self.sequence_count + self.lost_packets
        packet_loss = (
            self.lost_packets / sent_count * 100.0
            if sent_count
            else None
        )
        rate = self.imu_count / duration if duration else 0.0
        throughput = (
            self.received_bytes * 8.0 / duration / 1_000_000.0
            if duration
            else 0.0
        )

        print('\n=================================')
        print('          TEST RESULT')
        print('=================================')
        print(f'IMU Received   : {self.imu_count}')
        print(f'Sequence Count : {self.sequence_count}')
        if packet_loss is None:
            print('Sent           : N/A (sequence topic tidak menerima data)')
            print('First Seq      : N/A')
            print('Last Seq       : N/A')
            print('Lost           : N/A')
            print('Packet Loss    : N/A')
        else:
            first_sequence = (
                self.first_sequence
                if self.first_sequence is not None
                else 'N/A'
            )
            last_sequence = (
                self.last_sequence
                if self.last_sequence is not None
                else 'N/A'
            )
            print(f'Sent           : {sent_count}')
            print(f'First Seq      : {first_sequence}')
            print(f'Last Seq       : {last_sequence}')
            print(f'Lost           : {self.lost_packets}')
            print(f'Packet Loss    : {packet_loss:.2f} %')
        print(f'Duration       : {duration:.3f} s')
        print(f'Rate           : {rate:.2f} samples/s')
        print(f'Throughput     : {throughput:.6f} Mb/s')
        self._print_interval_statistics()
        print('=================================')

    def _print_interval_statistics(self):
        if not self.arrival_intervals:
            print('Min Duration   : N/A')
            print('Max Duration   : N/A')
            print('Avg Duration   : N/A')
            return

        print(f'Min Duration   : {min(self.arrival_intervals):.3f} ms')
        print(f'Max Duration   : {max(self.arrival_intervals):.3f} ms')
        print(
            f'Avg Duration   : '
            f'{statistics.mean(self.arrival_intervals):.3f} ms'
        )


def main(args=None):
    rclpy.init(args=args)
    node = IMUMonitor()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.print_summary()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
