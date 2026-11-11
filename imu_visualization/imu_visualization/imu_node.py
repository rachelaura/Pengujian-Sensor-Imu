#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    HistoryPolicy,
    QoSReliabilityPolicy,
)

from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker, MarkerArray


class IMUVisualizerNode(Node):
    def __init__(self):
        super().__init__('imu_visualizer_node')

        self.declare_parameter('imu_topic', '/imu/data_raw')
        self.declare_parameter('marker_topic', '/imu_viz/markers_array')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('use_orientation', False)
        self.declare_parameter('status_interval', 0.05)
        self.declare_parameter('orientation_filter_time_constant', 0.1)

        imu_topic = self.get_parameter('imu_topic').value
        marker_topic = self.get_parameter('marker_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.use_orientation = self.get_parameter('use_orientation').value
        self.status_interval = self.get_parameter('status_interval').value
        self.orientation_filter_time_constant = self.get_parameter(
            'orientation_filter_time_constant'
        ).value

        if self.status_interval <= 0.0:
            raise ValueError('status_interval harus lebih besar dari 0')
        if self.orientation_filter_time_constant <= 0.0:
            raise ValueError(
                'orientation_filter_time_constant harus lebih besar dari 0'
            )

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        marker_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.subscription = self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            sensor_qos,
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            marker_topic,
            marker_qos,
        )

        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.last_time = None
        self.last_status_time = time.monotonic()
        self.last_zero_warning_time = 0.0
        self.has_acceleration_reference = False
        self.sample_count = 0

        self.get_logger().info(
            f'IMU Visualizer aktif. Topic IMU: {imu_topic}; '
            f'MarkerArray: {marker_topic}; '
            'RViz Marker display Topic harus memakai '
            f'{marker_topic.removesuffix("_array")}'
        )

    def imu_callback(self, msg):
        now = time.monotonic()

        dt = (
            now - self.last_time
            if self.last_time is not None
            else 0.0
        )
        self.last_time = now
        self.sample_count += 1

        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        az = msg.linear_acceleration.z
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z
        accel_norm = math.sqrt(ax**2 + ay**2 + az**2)
        gyro_norm = math.sqrt(gx**2 + gy**2 + gz**2)

        if self.use_orientation:
            q = msg.orientation

            norm = math.sqrt(
                q.x**2 + q.y**2 + q.z**2 + q.w**2
            )

            if norm < 1e-6:
                return

            qx = q.x / norm
            qy = q.y / norm
            qz = q.z / norm
            qw = q.w / norm

            self.roll = math.atan2(
                2.0 * (qw * qx + qy * qz),
                1.0 - 2.0 * (qx**2 + qy**2),
            )

            sin_pitch = 2.0 * (qw * qy - qz * qx)

            self.pitch = math.asin(
                max(-1.0, min(1.0, sin_pitch))
            )

            self.yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy**2 + qz**2),
            )

        else:
            if accel_norm > 1e-6:
                accel_roll = math.atan2(ay, az)
                accel_pitch = math.atan2(
                    -ax,
                    math.hypot(ay, az),
                )

                if not self.has_acceleration_reference:
                    self.roll = accel_roll
                    self.pitch = accel_pitch
                    self.has_acceleration_reference = True

                elif 0.0 < dt <= 1.0:
                    gyro_roll = (
                        self.roll + msg.angular_velocity.x * dt
                    )
                    gyro_pitch = (
                        self.pitch + msg.angular_velocity.y * dt
                    )

                    weight = 1.0 - math.exp(
                        -dt / self.orientation_filter_time_constant
                    )

                    self.roll = (
                        (1.0 - weight) * gyro_roll
                        + weight * accel_roll
                    )

                    self.pitch = (
                        (1.0 - weight) * gyro_pitch
                        + weight * accel_pitch
                    )
                else:
                    self.roll = accel_roll
                    self.pitch = accel_pitch

            elif 0.0 < dt <= 1.0:
                self.roll += gx * dt
                self.pitch += gy * dt

            if 0.0 < dt <= 1.0:
                self.yaw += gz * dt

        if now - self.last_status_time >= self.status_interval:
            self.get_logger().info(
                f'Sampel IMU: {self.sample_count} | '
                f'Roll={math.degrees(self.roll):.1f}°, '
                f'Pitch={math.degrees(self.pitch):.1f}°, '
                f'Yaw={math.degrees(self.yaw):.1f}° | '
                f'|a|={accel_norm:.3f} m/s^2 | '
                f'|gyro|={gyro_norm:.3f} rad/s'
            )
            self.last_status_time = now

        if accel_norm <= 1e-6 and gyro_norm <= 1e-6:
            if now - self.last_zero_warning_time >= 3.0:
                self.get_logger().warning(
                    'Data akselerometer dan gyroscope bernilai nol; '
                    'periksa pembacaan MPU6050 di node ESP32.'
                )
                self.last_zero_warning_time = now

        self.publish_marker()

    def make_marker(
        self,
        marker_id,
        namespace,
        marker_type,
        position,
        scale,
        color,
        orientation,
        text='',
    ):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD

        qx, qy, qz, qw = orientation
        tx = 2.0 * (qy * position[2] - qz * position[1])
        ty = 2.0 * (qz * position[0] - qx * position[2])
        tz = 2.0 * (qx * position[1] - qy * position[0])
        marker.pose.position.x = (
            position[0] + qw * tx + qy * tz - qz * ty
        )
        marker.pose.position.y = (
            position[1] + qw * ty + qz * tx - qx * tz
        )
        marker.pose.position.z = (
            position[2] + qw * tz + qx * ty - qy * tx
        )
        marker.pose.orientation.x = qx
        marker.pose.orientation.y = qy
        marker.pose.orientation.z = qz
        marker.pose.orientation.w = qw
        marker.scale.x, marker.scale.y, marker.scale.z = scale
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.text = text
        return marker

    def publish_marker(self):
        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)
        cp = math.cos(self.pitch * 0.5)
        sp = math.sin(self.pitch * 0.5)
        cr = math.cos(self.roll * 0.5)
        sr = math.sin(self.roll * 0.5)

        orientation = (
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        )
        marker_array = MarkerArray()
        marker_array.markers = [
            self.make_marker(
                0, 'board', Marker.CUBE,
                (0.0, 0.0, 0.0), (2.0, 1.0, 0.12),
                (0.05, 0.35, 0.95, 1.0), orientation,
            ),
            self.make_marker(
                1, 'esp32', Marker.CUBE,
                (-0.45, 0.0, 0.20), (0.65, 0.48, 0.28),
                (1.0, 0.82, 0.05, 1.0), orientation,
            ),
            self.make_marker(
                2, 'mpu6050', Marker.CUBE,
                (0.55, 0.0, 0.16), (0.42, 0.38, 0.20),
                (1.0, 0.30, 0.02, 1.0), orientation,
            ),
            self.make_marker(
                3, 'labels', Marker.TEXT_VIEW_FACING,
                (-0.45, 0.0, 0.39), (0.0, 0.0, 0.16),
                (1.0, 1.0, 1.0, 1.0), orientation, 'ESP32',
            ),
            self.make_marker(
                4, 'labels', Marker.TEXT_VIEW_FACING,
                (0.55, 0.0, 0.30), (0.0, 0.0, 0.14),
                (1.0, 1.0, 1.0, 1.0), orientation, 'MPU6050',
            ),
        ]
        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = IMUVisualizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
