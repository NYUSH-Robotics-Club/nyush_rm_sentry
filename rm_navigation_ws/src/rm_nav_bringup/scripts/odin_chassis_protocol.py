"""Pure helpers for the Odin/Nav2 to sentry bridge velocity contract."""

import errno
import math
import os
import select
import struct
import time


RADAR_HEADER = b'\xa5\x5a'
ROBOT_CONTROL_HEADER = 0xa3
SCAN_CONTROL_VALID = 0x01
STOP_GIMBAL_SCAN = 0x02
SCAN_ENABLED = 0x04
CHASSIS_FRAME_FLAG = 0x08
ODIN_LOCALIZATION_SCAN = 0x20
ODIN_AUTONOMY = 0x40
ODIN_NAV_GIMBAL = 0x80
GIMBAL_YAW_MAX_DEG_S = 120.0


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xff
    return crc


def crc16_x25(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc & 0xffff


def gimbal_scan_frame(yaw_rate_deg_s, navigation=False, chassis_frame=False):
    """A3 bridge control: yaw rate in deg/s; zero explicitly stops scanning."""
    if not math.isfinite(yaw_rate_deg_s) or abs(yaw_rate_deg_s) > GIMBAL_YAW_MAX_DEG_S:
        raise ValueError('gimbal yaw rate must be within +/-120 deg/s')
    flags = SCAN_CONTROL_VALID | ODIN_LOCALIZATION_SCAN | (SCAN_ENABLED | ODIN_AUTONOMY if yaw_rate_deg_s else STOP_GIMBAL_SCAN)
    if navigation and yaw_rate_deg_s:
        flags |= ODIN_NAV_GIMBAL
    if chassis_frame:
        flags |= CHASSIS_FRAME_FLAG
    payload = struct.pack('<BBfff', ROBOT_CONTROL_HEADER, flags,
                          0.0, yaw_rate_deg_s, float('nan'))
    return payload + struct.pack('<H', crc16_x25(payload))


def odin_autonomy_frame(enabled=True, chassis_frame=False):
    """Keepalive for Odin Nav2 control without an RC transmitter."""
    flags = (ODIN_AUTONOMY if enabled else 0)
    if enabled and chassis_frame:
        flags |= CHASSIS_FRAME_FLAG
    payload = struct.pack('<BBfff', ROBOT_CONTROL_HEADER,
                          flags,
                          0.0, 0.0, float('nan'))
    return payload + struct.pack('<H', crc16_x25(payload))


def radar_frame(vx, vy, wz):
    payload = struct.pack('<2s4f', RADAR_HEADER, vx, vy, wz, 0.0)
    return payload + bytes((crc8(payload),))


def odin_navigation_frames(vx, vy, gimbal_yaw_deg_s, chassis_wz=0.0, chassis_frame=False):
    """Build A3 control + radar velocity frames for Nav2 autonomous driving.

    In gimbal yaw mode (default), gimbal_yaw_deg_s drives the gimbal and chassis_wz is 0.
    In chassis yaw mode, chassis_wz drives the swerve chassis rotation directly.
    """
    control = (gimbal_scan_frame(gimbal_yaw_deg_s, navigation=True, chassis_frame=chassis_frame)
               if gimbal_yaw_deg_s != 0.0
               else odin_autonomy_frame(True, chassis_frame=chassis_frame))
    return control, radar_frame(vx, vy, chassis_wz)


def normalized_velocity(vx, vy, wz, max_translation, max_rotation,
                        min_translation_norm=0.0, min_translation_input_mps=0.0):
    if not all(math.isfinite(value) for value in (vx, vy, wz)):
        raise ValueError('Nav2 velocity contains NaN or infinity')
    if max_translation <= 0 or max_rotation <= 0:
        raise ValueError('configured speed limits must be positive')
    if not (0.0 <= min_translation_norm < 1.0) or min_translation_input_mps < 0.0:
        raise ValueError('deadband lift parameters out of range')
    length = math.hypot(vx, vy)
    if length < min_translation_input_mps:
        vx, vy, length = 0.0, 0.0, 0.0
    elif length > max_translation:
        factor = max_translation / length
        vx *= factor
        vy *= factor
        length = max_translation
    vx_norm = vx / max_translation
    vy_norm = vy / max_translation
    norm_len = length / max_translation
    # Lift small non-zero Nav2 translation requests above C-board vel_deadband (0.08)
    # without altering heading or turning true-zero commands into creep.
    if min_translation_norm > 0.0 and 0.0 < norm_len < min_translation_norm:
        lift = min_translation_norm / norm_len
        vx_norm *= lift
        vy_norm *= lift
    wz = max(-max_rotation, min(max_rotation, wz))
    return vx_norm, vy_norm, wz / max_rotation


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def turret_heading_rate_deg_s(target_yaw, base_yaw, minor_yaw,
                              kp=2.0, deadband_rad=0.025, max_rate_deg_s=70.0):
    """Compute gimbal yaw rate (deg/s) to align turret (base_yaw + minor_yaw) with target_yaw."""
    if not all(math.isfinite(v) for v in (
            target_yaw, base_yaw, minor_yaw, kp, deadband_rad, max_rate_deg_s)):
        raise ValueError('turret heading inputs must be finite')
    if kp <= 0.0 or deadband_rad < 0.0 or max_rate_deg_s <= 0.0:
        raise ValueError('turret heading control parameters must be positive')
    turret_yaw = wrap_pi(base_yaw + minor_yaw)
    error = wrap_pi(target_yaw - turret_yaw)
    if abs(error) < deadband_rad:
        return 0.0
    rate = math.degrees(kp * error)
    limit = min(max_rate_deg_s, GIMBAL_YAW_MAX_DEG_S)
    return max(-limit, min(limit, rate))


def write_all_nonblocking(fd, payload, timeout_sec=0.04, *,
                          write_fn=os.write, select_fn=select.select,
                          clock_fn=time.monotonic):
    """Write an entire frame bundle to a non-blocking PTY/fd without splitting on EAGAIN.

    Raises BlockingIOError if zero bytes could be written before timeout_sec (stream
    boundary remains intact). Raises OSError if a partial write times out or on any
    fatal I/O error (caller should close and reopen the fd).
    """
    view = memoryview(payload)
    total = len(view)
    if total == 0:
        return 0
    written = 0
    deadline = clock_fn() + max(0.0, float(timeout_sec))
    while written < total:
        try:
            n = write_fn(fd, view[written:])
        except BlockingIOError:
            remaining = deadline - clock_fn()
            if remaining <= 0.0:
                if written == 0:
                    raise BlockingIOError(errno.EAGAIN, 'PTY write timed out (backpressure)')
                raise OSError(errno.EIO, f'partial PTY write ({written}/{total} bytes) timed out')
            _, writable, _ = select_fn([], [fd], [], remaining)
            if not writable:
                if written == 0:
                    raise BlockingIOError(errno.EAGAIN, 'PTY write timed out waiting for writable fd')
                raise OSError(errno.EIO, f'partial PTY write ({written}/{total} bytes) timed out')
            continue
        except InterruptedError:
            continue
        if n <= 0 or n > total - written:
            raise OSError(errno.EPIPE, f'PTY write returned {n} after {written}/{total} bytes')
        written += n
    return written
