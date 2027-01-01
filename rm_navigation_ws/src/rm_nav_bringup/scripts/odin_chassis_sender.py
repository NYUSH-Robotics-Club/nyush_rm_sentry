#!/usr/bin/env python3
"""Send Nav2 translation and gimbal yaw requests to the sentry bridge PTY.

The radar frame carries normalized chassis translation with zero body yaw.
The A3 frame carries the Nav2 yaw rate in degrees per second for the gimbal.
Only the bridge opens the physical USB CDC device.
"""

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from odin_chassis_protocol import (
    GIMBAL_YAW_MAX_DEG_S, gimbal_scan_frame, normalized_velocity, odin_autonomy_frame,
    odin_navigation_frames, radar_frame, turret_heading_rate_deg_s, write_all_nonblocking,
)


def _quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OdinChassisSender(Node):
    def __init__(self):
        super().__init__('odin_chassis_sender')
        self.declare_parameter('input_topic', '/cmd_vel_chassis')
        self.declare_parameter('radar_pty', '/tmp/nyush-rm-sentry-radar')
        self.declare_parameter('max_translation_mps', 1.50)
        self.declare_parameter('max_rotation_radps', 2.0943951024)
        self.declare_parameter('min_translation_norm', 0.09)
        self.declare_parameter('min_translation_input_mps', 0.05)
        self.declare_parameter('command_timeout_sec', 0.20)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('drive_frame', 'gimbal')
        self.declare_parameter('yaw_mode', 'gimbal')
        self.declare_parameter('heading_control_mode', 'nav2')
        self.declare_parameter('minor_yaw_topic', '/sentry/minor_yaw_rad')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('heading_kp', 2.0)
        self.declare_parameter('heading_deadband_rad', 0.025)
        self.declare_parameter('heading_max_rate_deg_s', 70.0)
        self.declare_parameter('minor_yaw_timeout_sec', 0.5)
        self.input_topic = str(self.get_parameter('input_topic').value)
        self.radar_pty = str(self.get_parameter('radar_pty').value)
        self.max_translation = float(self.get_parameter('max_translation_mps').value)
        self.max_rotation = float(self.get_parameter('max_rotation_radps').value)
        self.min_translation_norm = float(self.get_parameter('min_translation_norm').value)
        self.min_translation_input_mps = float(self.get_parameter('min_translation_input_mps').value)
        self.timeout = float(self.get_parameter('command_timeout_sec').value)
        rate = float(self.get_parameter('rate_hz').value)
        self.drive_frame = str(self.get_parameter('drive_frame').value)
        self.yaw_mode = str(self.get_parameter('yaw_mode').value)
        self.heading_control_mode = str(self.get_parameter('heading_control_mode').value)
        self.minor_yaw_topic = str(self.get_parameter('minor_yaw_topic').value)
        self.goal_topic = str(self.get_parameter('goal_topic').value)
        self.heading_kp = float(self.get_parameter('heading_kp').value)
        self.heading_deadband_rad = float(self.get_parameter('heading_deadband_rad').value)
        self.heading_max_rate_deg_s = float(self.get_parameter('heading_max_rate_deg_s').value)
        self.minor_yaw_timeout_sec = float(self.get_parameter('minor_yaw_timeout_sec').value)
        if self.drive_frame not in ('gimbal', 'chassis'):
            raise ValueError('drive_frame must be gimbal or chassis')
        if self.yaw_mode not in ('gimbal', 'chassis'):
            raise ValueError('yaw_mode must be gimbal or chassis')
        if self.heading_control_mode not in ('nav2', 'turret'):
            raise ValueError('heading_control_mode must be nav2 or turret')
        if not all(math.isfinite(value) for value in
                   (self.max_translation, self.max_rotation, self.timeout, rate)):
            raise ValueError('speed, timeout and rate parameters must be finite')
        if self.max_translation <= 0 or self.max_rotation <= 0 or not 0 < self.timeout < 0.25:
            raise ValueError('speed limits must be positive and command timeout must be under 0.25 s')
        if rate < 10 or rate > 100:
            raise ValueError('rate_hz must be between 10 and 100')

        # (vx_norm, vy_norm, gimbal_yaw_deg_s, chassis_wz_norm)
        self.last_cmd = (0.0, 0.0, 0.0, 0.0)
        self.last_cmd_at = None
        self.minor_yaw_rad = 0.0
        self.minor_yaw_at = 0.0
        self.target_yaw = None
        self.tf_buffer = None
        self.tf_listener = None
        self.tf_broadcaster = None
        self.fd = None
        self.last_error_at = 0.0
        self.last_minor_yaw_warn_at = 0.0
        self.last_status_at = 0.0
        self.consecutive_backpressure = 0
        self.last_write_error = ''
        self.status_pub = self.create_publisher(String, '/odin_dashboard/chassis_link', 10)
        self.create_subscription(Twist, self.input_topic, self.on_velocity, 10)
        if self.heading_control_mode == 'turret':
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_broadcaster = TransformBroadcaster(self)
            self.create_subscription(Float32, self.minor_yaw_topic, self.on_minor_yaw, 10)
            self.create_subscription(PoseStamped, self.goal_topic, self.on_goal, 10)
            status_qos = QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(
                String, '/odin_dashboard/status', self.on_dashboard_status, status_qos)
        self.create_timer(1.0 / rate, self.send_current)
        self.get_logger().info(
            'Chassis sender: %s -> %s (drive_frame=%s, yaw_mode=%s, heading=%s, max_v=%.2f m/s, max_w=%.2f rad/s)'
            % (self.input_topic, self.radar_pty, self.drive_frame, self.yaw_mode,
               self.heading_control_mode, self.max_translation, self.max_rotation))

    def on_minor_yaw(self, message):
        if math.isfinite(message.data):
            self.minor_yaw_rad = float(message.data)
            self.minor_yaw_at = time.monotonic()

    def on_goal(self, message):
        if message.header.frame_id != 'map':
            return
        q = message.pose.orientation
        if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
            return
        self.target_yaw = _quat_yaw(q)

    def on_dashboard_status(self, message):
        try:
            payload = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if payload.get('active_mode') != 'nav' or payload.get('goal_state') in (
                'idle', 'rejected', 'canceled', 'aborted', 'error'):
            self.target_yaw = None

    def on_velocity(self, message):
        try:
            vx, vy, normalized_wz = normalized_velocity(
                message.linear.x, message.linear.y, message.angular.z,
                self.max_translation, self.max_rotation,
                min_translation_norm=self.min_translation_norm,
                min_translation_input_mps=self.min_translation_input_mps)
            if self.yaw_mode == 'chassis':
                gimbal_rate = 0.0
                chassis_wz = normalized_wz
            else:
                gimbal_rate = max(-GIMBAL_YAW_MAX_DEG_S, min(GIMBAL_YAW_MAX_DEG_S,
                                           math.degrees(normalized_wz * self.max_rotation)))
                chassis_wz = 0.0
            self.last_cmd = (vx, vy, gimbal_rate, chassis_wz)
            self.last_cmd_at = time.monotonic()
        except ValueError as exc:
            self.last_cmd_at = None
            self.get_logger().error(str(exc))

    def ensure_port(self):
        try:
            if self.fd is not None and os.stat(self.radar_pty).st_ino == os.fstat(self.fd).st_ino:
                return True
        except OSError:
            pass
        self.close_port()
        try:
            self.fd = os.open(self.radar_pty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            return True
        except OSError as exc:
            now = time.monotonic()
            if now - self.last_error_at >= 5.0:
                self.get_logger().warning('Radar PTY unavailable: %s' % exc)
                self.last_error_at = now
            return False

    def close_port(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def _current_minor_yaw(self, now):
        if self.minor_yaw_at > 0.0 and now - self.minor_yaw_at <= self.minor_yaw_timeout_sec:
            return self.minor_yaw_rad, True
        return 0.0, False

    def _publish_turret_tf(self, minor_yaw_rad):
        if self.tf_broadcaster is None:
            return
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = 'base_link'
        tf_msg.child_frame_id = 'turret_link'
        tf_msg.transform.rotation.z = math.sin(minor_yaw_rad * 0.5)
        tf_msg.transform.rotation.w = math.cos(minor_yaw_rad * 0.5)
        self.tf_broadcaster.sendTransform(tf_msg)

    def _compute_turret_gimbal_rate(self, minor_yaw_rad):
        if self.target_yaw is None or self.tf_buffer is None:
            return 0.0
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return 0.0
        base_yaw = _quat_yaw(tf.transform.rotation)
        return turret_heading_rate_deg_s(
            self.target_yaw, base_yaw, minor_yaw_rad,
            kp=self.heading_kp,
            deadband_rad=self.heading_deadband_rad,
            max_rate_deg_s=self.heading_max_rate_deg_s,
        )

    def send_current(self):
        now = time.monotonic()
        fresh = self.last_cmd_at is not None and now - self.last_cmd_at <= self.timeout
        command = self.last_cmd if fresh else (0.0, 0.0, 0.0, 0.0)
        minor_yaw_rad = 0.0
        minor_yaw_fresh = False
        if self.heading_control_mode == 'turret':
            minor_yaw_rad, minor_yaw_fresh = self._current_minor_yaw(now)
            if minor_yaw_fresh:
                self._publish_turret_tf(minor_yaw_rad)
                turret_rate = self._compute_turret_gimbal_rate(minor_yaw_rad)
            else:
                turret_rate = 0.0
                if self.target_yaw is not None and now - self.last_minor_yaw_warn_at >= 5.0:
                    self.get_logger().warning(
                        'Stale minor_yaw telemetry (%s); holding turret yaw rate at 0'
                        % self.minor_yaw_topic)
                    self.last_minor_yaw_warn_at = now
            command = (command[0], command[1], turret_rate, 0.0)
        connected = self.ensure_port()
        write_ok = False
        if connected:
            try:
                control, velocity = odin_navigation_frames(
                    command[0], command[1], command[2],
                    chassis_wz=command[3],
                    chassis_frame=(self.drive_frame == 'chassis'),
                )
                write_all_nonblocking(self.fd, control + velocity, timeout_sec=0.04)
                write_ok = True
                self.consecutive_backpressure = 0
                self.last_write_error = ''
            except BlockingIOError as exc:
                self.consecutive_backpressure += 1
                self.last_write_error = str(exc)
                if self.consecutive_backpressure >= 5:
                    self.close_port()
                    connected = False
                    self.consecutive_backpressure = 0
                if now - self.last_error_at >= 5.0:
                    self.get_logger().warning('Radar PTY backpressure (EAGAIN): %s' % exc)
                    self.last_error_at = now
            except OSError as exc:
                self.close_port()
                connected = False
                self.consecutive_backpressure = 0
                self.last_write_error = str(exc)
                if now - self.last_error_at >= 5.0:
                    self.get_logger().warning('Radar PTY write failed: %s' % exc)
                    self.last_error_at = now
        if now - self.last_status_at >= 0.5:
            status = String()
            status.data = json.dumps({
                'connected': connected, 'write_ok': write_ok,
                'last_write_error': self.last_write_error,
                'nav_command_fresh': fresh,
                'normalized_vx': command[0], 'normalized_vy': command[1],
                'normalized_wz': command[3], 'gimbal_yaw_deg_s': command[2],
                'drive_frame': self.drive_frame, 'yaw_mode': self.yaw_mode,
                'heading_control_mode': self.heading_control_mode,
                'minor_yaw_rad': minor_yaw_rad, 'minor_yaw_fresh': minor_yaw_fresh,
                'radar_pty': self.radar_pty,
            })
            self.status_pub.publish(status)
            self.last_status_at = now

    def shutdown(self):
        if self.fd is not None:
            try:
                stop_payload = (
                    radar_frame(0.0, 0.0, 0.0)
                    + gimbal_scan_frame(0.0)
                    + odin_autonomy_frame(False)
                )
                write_all_nonblocking(self.fd, stop_payload, timeout_sec=0.05)
            except OSError:
                pass
        self.close_port()


def main():
    rclpy.init()
    node = OdinChassisSender()
    try:
        rclpy.spin(node)
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
