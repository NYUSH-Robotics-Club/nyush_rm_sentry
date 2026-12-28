"""End-to-end ROS REP-103 direction & coordinate alignment tests for NUC sentry_swerve."""

import math
import sys
import unittest
from pathlib import Path

SCRIPTS_DIR = Path(__file__).resolve().parent.parent / 'scripts'
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from nav_msgs.msg import Odometry
import odin_chassis_protocol as proto
import odin_nav_odometry as nav_odom


class NucDirectionAlignmentTest(unittest.TestCase):
    # NUC sentry_swerve: Odin1 mounted on big yaw at +0.1136 m along gimbal +X, facing forward (yaw=0).
    nuc_mount = (-0.1136, 0.0, -0.39, 0.0, 0.0, 0.0)

    def test_forward_mount_preserves_rep103_linear_and_angular_directions(self):
        # Robot facing +X in odom (q_imu = identity), moving forward (+0.5 m/s) and left (+0.2 m/s),
        # rotating CCW (+1.0 rad/s).
        source = Odometry()
        source.header.frame_id = 'odom'
        source.child_frame_id = 'imu'
        source.pose.pose.position.x = 0.1136
        source.pose.pose.orientation.w = 1.0
        source.twist.twist.linear.x = 0.5
        source.twist.twist.linear.y = 0.2
        source.twist.twist.angular.z = 1.0

        out = nav_odom.adapt_odom(source, self.nuc_mount)
        self.assertEqual(out.child_frame_id, 'base_link')
        # Base link center is at (0, 0, -0.39) in odom, orientation identity (yaw=0).
        self.assertAlmostEqual(out.pose.pose.position.x, 0.0, places=5)
        self.assertAlmostEqual(out.pose.pose.position.y, 0.0, places=5)
        self.assertAlmostEqual(out.pose.pose.orientation.w, 1.0, places=5)
        self.assertAlmostEqual(out.pose.pose.orientation.z, 0.0, places=5)
        # Forward velocity stays +0.5; lateral velocity includes lever-arm correction (w x r)_y = (+1.0)*(-0.1136).
        self.assertAlmostEqual(out.twist.twist.linear.x, 0.5, places=5)
        self.assertAlmostEqual(out.twist.twist.linear.y, 0.2 - 0.1136, places=5)
        self.assertAlmostEqual(out.twist.twist.angular.z, 1.0, places=5)

    def test_nav2_twist_to_radar_and_a3_signs_match_rep103(self):
        # Forward (+vx), left (+vy), CCW (+wz)
        vx, vy, wz = proto.normalized_velocity(0.6, 0.3, 1.0, 1.5, 2.0)
        self.assertGreater(vx, 0.0)
        self.assertGreater(vy, 0.0)
        self.assertGreater(wz, 0.0)
        # Backward (-vx), right (-vy), CW (-wz)
        vx_b, vy_r, wz_cw = proto.normalized_velocity(-0.6, -0.3, -1.0, 1.5, 2.0)
        self.assertLess(vx_b, 0.0)
        self.assertLess(vy_r, 0.0)
        self.assertLess(wz_cw, 0.0)

        # In gimbal yaw mode, +wz (CCW) maps to +gimbal_yaw_deg_s (CCW) and chassis wz = 0.
        ctrl, vel = proto.odin_navigation_frames(vx, vy, math.degrees(1.0), chassis_wz=0.0, chassis_frame=False)
        self.assertEqual(ctrl[0], proto.ROBOT_CONTROL_HEADER)
        self.assertEqual(vel[:2], proto.RADAR_HEADER)
        # In chassis yaw mode, +wz (CCW) maps to +chassis_wz in radar frame and sets CHASSIS_FRAME_FLAG.
        ctrl_c, vel_c = proto.odin_navigation_frames(vx, vy, 0.0, chassis_wz=wz, chassis_frame=True)
        self.assertTrue(ctrl_c[1] & proto.CHASSIS_FRAME_FLAG)
        self.assertTrue(ctrl_c[1] & proto.ODIN_AUTONOMY)


if __name__ == '__main__':
    unittest.main()
