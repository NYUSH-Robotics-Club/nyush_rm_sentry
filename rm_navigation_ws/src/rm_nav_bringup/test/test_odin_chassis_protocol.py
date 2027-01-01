import errno
import math
import os
from pathlib import Path
import struct
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from odin_chassis_protocol import (  # noqa: E402
    crc8, crc16_x25, gimbal_scan_frame, normalized_velocity,
    odin_autonomy_frame, odin_navigation_frames, radar_frame,
    turret_heading_rate_deg_s, write_all_nonblocking,
)


class ChassisProtocolTest(unittest.TestCase):
    def test_crc_and_radar_packet(self):
        self.assertEqual(crc8(b'123456789'), 0xF4)
        frame = radar_frame(0.25, -0.5, 0.0)
        self.assertEqual(len(frame), 19)
        self.assertEqual(frame[:2], b'\xa5\x5a')
        self.assertEqual(struct.unpack('<4f', frame[2:18]), (0.25, -0.5, 0.0, 0.0))
        self.assertEqual(frame[-1], crc8(frame[:-1]))

    def test_diagonal_limit_preserves_direction(self):
        x, y, wz = normalized_velocity(0.9, 0.9, 0.6, 0.9, 1.2)
        self.assertAlmostEqual(math.hypot(x, y), 1.0)
        self.assertAlmostEqual(x, y)
        self.assertAlmostEqual(wz, 0.5)

    def test_rejects_invalid_velocity(self):
        with self.assertRaises(ValueError):
            normalized_velocity(float('nan'), 0, 0, 0.9, 1.2)

    def test_localization_scan_bridge_frame_and_stop(self):
        # The bridge uses the raw CRC register (no final XOR).
        self.assertEqual(crc16_x25(b'123456789'), 0x6f91)
        scan = gimbal_scan_frame(60.0)
        stop = gimbal_scan_frame(0.0)
        self.assertEqual(len(scan), 16)
        self.assertEqual(scan[:2], b'\xa3\x65')  # valid, enabled, Odin-only, autonomous
        self.assertEqual(stop[:2], b'\xa3\x23')  # valid, stop, Odin-only
        self.assertEqual(struct.unpack('<f', scan[6:10])[0], 60.0)
        self.assertEqual(struct.unpack('<f', stop[6:10])[0], 0.0)
        self.assertEqual(struct.unpack('<H', scan[-2:])[0], crc16_x25(scan[:-2]))
        with self.assertRaises(ValueError):
            gimbal_scan_frame(121.0)

    def test_gimbal_yaw_accepts_120_degrees_per_second(self):
        control, velocity = odin_navigation_frames(0.0, 0.0, 120.0)
        self.assertEqual(control[:2], b'\xa3\xe5')
        self.assertAlmostEqual(struct.unpack('<f', control[6:10])[0], 120.0)
        self.assertEqual(struct.unpack('<f', velocity[10:14])[0], 0.0)

    def test_nav_autonomy_keepalive_and_release(self):
        start = odin_autonomy_frame()
        stop = odin_autonomy_frame(False)
        self.assertEqual(start[:2], b'\xa3\x40')
        self.assertEqual(stop[:2], b'\xa3\x00')
        self.assertEqual(struct.unpack('<H', start[-2:])[0], crc16_x25(start[:-2]))

    def test_nav_yaw_only_reaches_gimbal(self):
        control, velocity = odin_navigation_frames(0.25, -0.5, -45.0)
        self.assertEqual(control[:2], b'\xa3\xe5')  # scan + autonomous translation
        self.assertAlmostEqual(struct.unpack('<f', control[6:10])[0], -45.0)
        self.assertEqual(struct.unpack('<4f', velocity[2:18]), (0.25, -0.5, 0.0, 0.0))
        hold, stopped = odin_navigation_frames(0.0, 0.0, 0.0)
        self.assertEqual(hold[:2], b'\xa3\x40')
        self.assertEqual(struct.unpack('<4f', stopped[2:18]), (0.0, 0.0, 0.0, 0.0))


    def test_deadband_lift_preserves_heading_and_zero(self):
        # 0.06 m/s at max 1.50 m/s is 0.04 norm (< C-board 0.08 deadband) -> lifted to 0.09
        x, y, wz = normalized_velocity(
            0.06, 0.08, 0.0, 1.50, 2.0,
            min_translation_norm=0.09, min_translation_input_mps=0.02,
        )
        self.assertAlmostEqual(math.hypot(x, y), 0.09)
        self.assertAlmostEqual(x / y, 0.06 / 0.08)
        self.assertAlmostEqual(wz, 0.0)
        # Below input threshold stays exact zero (no creep)
        x0, y0, _ = normalized_velocity(
            0.01, 0.0, 0.0, 1.50, 2.0,
            min_translation_norm=0.09, min_translation_input_mps=0.02,
        )
        self.assertEqual((x0, y0), (0.0, 0.0))

    def test_turret_heading_accounts_for_minor_yaw_and_wraps_pi(self):
        # Base at 0 rad, minor yaw already at +0.2 rad -> turret at +0.2 rad, target +0.2 rad -> 0 deg/s
        self.assertEqual(turret_heading_rate_deg_s(0.2, 0.0, 0.2), 0.0)
        # Base at 0 rad, minor yaw +0.1 rad -> turret at +0.1 rad, target +0.3 rad -> error +0.2 rad (CCW+)
        rate = turret_heading_rate_deg_s(0.3, 0.0, 0.1, kp=2.0, deadband_rad=0.02, max_rate_deg_s=70.0)
        self.assertAlmostEqual(rate, math.degrees(0.4), places=5)
        # Wrap across +/-pi: base +3.0 rad, minor +0.05 rad -> turret +3.05 rad, target -3.05 rad -> shortest path is +0.183 rad CCW
        rate_wrap = turret_heading_rate_deg_s(-3.05, 3.0, 0.05, kp=2.0, deadband_rad=0.02, max_rate_deg_s=70.0)
        self.assertGreater(rate_wrap, 0.0)
        # Clamping at max_rate_deg_s
        self.assertEqual(turret_heading_rate_deg_s(math.pi, 0.0, 0.0, kp=2.0, max_rate_deg_s=60.0), 60.0)

    def test_write_all_nonblocking_full_bundle_on_pipe(self):
        r_fd, w_fd = os.pipe()
        try:
            os.set_blocking(w_fd, False)
            control, velocity = odin_navigation_frames(0.2, -0.1, 15.0)
            payload = control + velocity
            written = write_all_nonblocking(w_fd, payload, timeout_sec=0.05)
            self.assertEqual(written, len(payload))
            self.assertEqual(os.read(r_fd, len(payload)), payload)
        finally:
            os.close(r_fd)
            os.close(w_fd)

    def test_write_all_nonblocking_resumes_partial_writes_and_eagain(self):
        chunks = []
        plan = [BlockingIOError(errno.EAGAIN, 'busy'), 10, BlockingIOError(errno.EAGAIN, 'busy'), 25]
        now = [0.0]

        def fake_write(_fd, buf):
            step = plan.pop(0)
            if isinstance(step, Exception):
                raise step
            data = bytes(buf[:step])
            chunks.append(data)
            return len(data)

        def fake_select(_r, w, _x, _timeout):
            now[0] += 0.005
            return ([], w, [])

        payload = b'A' * 35
        written = write_all_nonblocking(
            99, payload, timeout_sec=0.04,
            write_fn=fake_write, select_fn=fake_select, clock_fn=lambda: now[0],
        )
        self.assertEqual(written, 35)
        self.assertEqual(b''.join(chunks), payload)

    def test_write_all_nonblocking_distinguishes_clean_eagain_vs_partial_timeout(self):
        now = [0.0]

        def always_eagain(_fd, _buf):
            raise BlockingIOError(errno.EAGAIN, 'busy')

        def fake_select_timeout(_r, _w, _x, timeout):
            now[0] += timeout + 0.001
            return ([], [], [])

        with self.assertRaises(BlockingIOError):
            write_all_nonblocking(
                99, b'X' * 35, timeout_sec=0.02,
                write_fn=always_eagain, select_fn=fake_select_timeout,
                clock_fn=lambda: now[0],
            )

        now[0] = 0.0
        first = [True]

        def partial_then_eagain(_fd, _buf):
            if first[0]:
                first[0] = False
                return 16
            raise BlockingIOError(errno.EAGAIN, 'busy')

        with self.assertRaises(OSError) as ctx:
            write_all_nonblocking(
                99, b'X' * 35, timeout_sec=0.02,
                write_fn=partial_then_eagain, select_fn=fake_select_timeout,
                clock_fn=lambda: now[0],
            )
        self.assertNotIsInstance(ctx.exception, BlockingIOError)


if __name__ == '__main__':
    unittest.main()
