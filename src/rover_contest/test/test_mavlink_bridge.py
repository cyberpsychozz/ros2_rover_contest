import math
import struct

from rover_contest.mavlink_bridge import (
    ATTITUDE_TARGET_MASK_YAW_RATE_THRUST,
    MSG_HEARTBEAT,
    MSG_SET_ATTITUDE_TARGET,
    MSG_SET_POSITION_TARGET_LOCAL_NED,
    decode_frames,
    encode_frame,
    ned_to_ros_planar,
    ned_vel_to_body_vw,
    ros_vw_to_ned_yaw_rate,
)


def test_decode_captured_pixhawk_heartbeat():
    raw = bytes.fromhex('fd 09 00 00 49 01 01 00 00 00 0a 00 00 00 0a 03 09 04 03 c0 76')
    buf = bytearray(raw)
    frames = decode_frames(buf)
    assert len(frames) == 1
    assert len(buf) == 0
    sysid, compid, msgid, payload = frames[0]
    assert (sysid, compid, msgid) == (1, 1, MSG_HEARTBEAT)
    cmode, vtype, ap, bmode, status, ver = struct.unpack('<IBBBBB', payload.ljust(9, b'\x00'))
    assert cmode == 10
    assert vtype == 10
    assert ap == 3
    assert not (bmode & 0x80)
    assert status == 4
    assert ver == 3


def test_encode_decode_roundtrip():
    payload = struct.pack('<IfffffffffffHBBB', 123, 0, 0, 0, 0.1, 0, 0, 0, 0, 0, 0, -0.3, 0x05E7, 1, 1, 8)
    wire = encode_frame(MSG_SET_POSITION_TARGET_LOCAL_NED, payload, seq=7)
    buf = bytearray(b'\x00\xaa' + wire)
    frames = decode_frames(buf)
    assert len(frames) == 1
    assert len(buf) == 0
    sysid, compid, msgid, decoded = frames[0]
    assert (sysid, compid, msgid) == (255, 190, MSG_SET_POSITION_TARGET_LOCAL_NED)
    unpacked = struct.unpack('<IfffffffffffHBBB', decoded.ljust(53, b'\x00'))
    assert unpacked[0] == 123
    assert math.isclose(unpacked[4], 0.1, rel_tol=1e-6)
    assert math.isclose(unpacked[11], -0.3, rel_tol=1e-6)
    assert unpacked[12] == 0x05E7
    assert unpacked[15] == 8


def test_ned_ros_planar_and_signs():
    origin = (1.0, 2.0, 0.0)
    # 1m North from North-facing origin -> x=+1, y=0, yaw=0
    x, y, yaw = ned_to_ros_planar(2.0, 2.0, 0.0, origin)
    assert math.isclose(x, 1.0, abs_tol=1e-9)
    assert math.isclose(y, 0.0, abs_tol=1e-9)
    assert math.isclose(yaw, 0.0, abs_tol=1e-9)

    # Turn left (CCW in ROS => yaw_ned = -pi/2) and move 1m West (y_e = 1.0)
    x, y, yaw = ned_to_ros_planar(2.0, 1.0, -math.pi / 2, origin)
    assert math.isclose(x, 1.0, abs_tol=1e-9)
    assert math.isclose(y, 1.0, abs_tol=1e-9)
    assert math.isclose(yaw, math.pi / 2, abs_tol=1e-9)

    v, w = ned_vel_to_body_vw(0.0, -0.1, -math.pi / 2, yawspeed_ned=-0.3)
    assert math.isclose(v, 0.1, abs_tol=1e-9)
    assert math.isclose(w, 0.3, abs_tol=1e-9)
    assert math.isclose(ros_vw_to_ned_yaw_rate(0.3), -0.3, abs_tol=1e-9)


def test_attitude_target_roundtrip():
    payload = struct.pack(
        '<IffffffffBBB',
        456, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.3, 0.35, 1, 1, ATTITUDE_TARGET_MASK_YAW_RATE_THRUST,
    )
    wire = encode_frame(MSG_SET_ATTITUDE_TARGET, payload, seq=12)
    frames = decode_frames(bytearray(wire))
    assert len(frames) == 1
    assert frames[0][2] == MSG_SET_ATTITUDE_TARGET
    unpacked = struct.unpack('<IffffffffBBB', frames[0][3].ljust(39, b'\x00'))
    assert unpacked[0] == 456
    assert math.isclose(unpacked[7], -0.3, rel_tol=1e-6)
    assert math.isclose(unpacked[8], 0.35, rel_tol=1e-6)
    assert unpacked[11] == ATTITUDE_TARGET_MASK_YAW_RATE_THRUST
