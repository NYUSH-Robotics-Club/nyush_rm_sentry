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
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from odin_chassis_protocol import (
    GIMBAL_YAW_MAX_DEG_S, gimbal_scan_frame, normalized_velocity, odin_autonomy_frame,
    odin_navigation_frames, radar_frame,
)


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
        if self.drive_frame not in ('gimbal', 'chassis'):
            raise ValueError('drive_frame must be gimbal or chassis')
        if self.yaw_mode not in ('gimbal', 'chassis'):
            raise ValueError('yaw_mode must be gimbal or chassis')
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
        self.fd = None
        self.last_error_at = 0.0
        self.last_status_at = 0.0
        self.status_pub = self.create_publisher(String, '/odin_dashboard/chassis_link', 10)
        self.create_subscription(Twist, self.input_topic, self.on_velocity, 10)
        self.create_timer(1.0 / rate, self.send_current)
        self.get_logger().info(
            'Chassis sender: %s -> %s (drive_frame=%s, yaw_mode=%s, max_v=%.2f m/s, max_w=%.2f rad/s)'
            % (self.input_topic, self.radar_pty, self.drive_frame, self.yaw_mode,
               self.max_translation, self.max_rotation))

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

    def send_current(self):
        now = time.monotonic()
        fresh = self.last_cmd_at is not None and now - self.last_cmd_at <= self.timeout
        command = self.last_cmd if fresh else (0.0, 0.0, 0.0, 0.0)
        connected = self.ensure_port()
        if connected:
            try:
                control, velocity = odin_navigation_frames(
                    command[0], command[1], command[2],
                    chassis_wz=command[3],
                    chassis_frame=(self.drive_frame == 'chassis'),
                )
                if os.write(self.fd, control) != 16 or \
                        os.write(self.fd, velocity) != 19:
                    raise OSError('short radar control frame write')
            except OSError as exc:
                self.close_port()
                connected = False
                if now - self.last_error_at >= 5.0:
                    self.get_logger().warning('Radar PTY write failed: %s' % exc)
                    self.last_error_at = now
        if now - self.last_status_at >= 0.5:
            status = String()
            status.data = json.dumps({
                'connected': connected, 'nav_command_fresh': fresh,
                'normalized_vx': command[0], 'normalized_vy': command[1],
                'normalized_wz': command[3], 'gimbal_yaw_deg_s': command[2],
                'drive_frame': self.drive_frame, 'yaw_mode': self.yaw_mode,
                'radar_pty': self.radar_pty,
            })
            self.status_pub.publish(status)
            self.last_status_at = now

    def shutdown(self):
        if self.fd is not None:
            try:
                os.write(self.fd, radar_frame(0.0, 0.0, 0.0))
                os.write(self.fd, gimbal_scan_frame(0.0))
                os.write(self.fd, odin_autonomy_frame(False))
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
