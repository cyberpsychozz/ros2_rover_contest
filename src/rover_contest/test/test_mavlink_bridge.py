import json
import math
import struct
from types import SimpleNamespace

from nav_msgs.msg import Odometry

from rover_contest.mavlink_bridge import (
    ATTITUDE_TARGET_MASK_YAW_RATE_THRUST,
    MSG_HEARTBEAT,
    MSG_SET_ATTITUDE_TARGET,
    MSG_SET_POSITION_TARGET_LOCAL_NED,
    MavlinkBridgeNode,
    decode_frames,
    encode_frame,
    ned_to_ros_planar,
    ned_vel_to_body_vw,
    ros_vw_to_ned_yaw_rate,
    scale_odom,
    speed_to_thrust,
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


def test_speed_to_thrust():
    # Before the bench test: 3.5 asked for more than the motors can do.
    assert math.isclose(speed_to_thrust(0.10, 3.5, 0.85), 0.35)
    assert speed_to_thrust(0.26, 3.5, 0.85) == 0.85   # 0.91 is cut: more speed is not possible
    assert speed_to_thrust(-0.26, 3.5, 0.85) == -0.85
    # A calibrated number below the limit keeps different speeds different.
    assert speed_to_thrust(0.20, 2.0, 0.85) < speed_to_thrust(0.30, 2.0, 0.85) < 0.85
    assert speed_to_thrust(0.0, 3.5, 0.85) == 0.0


def test_odom_scale_corrects_position_and_speed():
    assert scale_odom(1.2, -0.4, 0.44, 1.0) == (1.2, -0.4, 0.44)
    x, y, v = scale_odom(1.217, 0.0, 0.44, 0.90 / 1.217)
    assert math.isclose(x, 0.90)
    assert math.isclose(v, 0.325, abs_tol=0.001)


class Recorder:
    """Stands in for ROS publishers: remembers what was sent."""

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)

    sendTransform = publish


def bare_bridge(**values):
    """The bridge node without a serial port and without starting ROS."""
    node = MavlinkBridgeNode.__new__(MavlinkBridgeNode)
    vars(node).update(values)
    return node


def test_published_odometry_is_scaled_but_heading_is_not():
    stamp = Odometry().header.stamp
    node = bare_bridge(
        odom_scale=0.75, ned_pos=(2.0, 0.0), ned_vel=(0.4, 0.0), yaw_ned=0.0, yawspeed_ned=-0.2,
        origin=(0.0, 0.0, 0.0), odom_pub=Recorder(), tf_pub=Recorder(),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp)),
    )
    node.publish_odom()
    odom, tf = node.odom_pub.sent[0], node.tf_pub.sent[0]
    assert math.isclose(odom.pose.pose.position.x, 1.5)
    assert math.isclose(tf.transform.translation.x, 1.5)
    assert math.isclose(odom.twist.twist.linear.x, 0.3)
    assert math.isclose(odom.twist.twist.angular.z, 0.2)


def test_status_reports_odom_scale():
    node = bare_bridge(
        odom_scale=0.75, thrust=0.0, pos_mono=None, hb_mono=None, armed=False, mode=4, yaw_ned=None, servo=None,
        enabled=False, att_mono=None, scan_mono=None, status_pub=Recorder(),
    )
    node.publish_status()
    status = json.loads(node.status_pub.sent[0].data)
    assert status['odom_scale'] == 0.75
    assert {'hb_ok', 'armed', 'mode', 'odom_ok', 'yaw_deg', 'servo', 'enabled', 'problems'} <= set(status)
