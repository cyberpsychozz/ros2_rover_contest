"""Zero-dependency MAVLink v2 serial bridge to ROS 2 (/odom, /tf, /cmd_vel).

Allows rover_contest to talk directly to ArduPilot Rover over /dev/ttyS3 @ 57600
using MAVLink v2 without requiring XRCE-DDS reflashing or pymavlink/mavros.
"""

import json
import math
import os
import select
import struct
import termios
import time

from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster


MAVLINK_STX_V2 = 0xFD
MSG_HEARTBEAT = 0
MSG_ATTITUDE = 30
MSG_LOCAL_POSITION_NED = 32
MSG_SERVO_OUTPUT_RAW = 36
MSG_COMMAND_LONG = 76
MSG_SET_ATTITUDE_TARGET = 82
MSG_SET_POSITION_TARGET_LOCAL_NED = 84

CRC_EXTRA = {
    MSG_HEARTBEAT: 50,
    MSG_ATTITUDE: 39,
    MSG_LOCAL_POSITION_NED: 185,
    MSG_SERVO_OUTPUT_RAW: 222,
    MSG_COMMAND_LONG: 152,
    MSG_SET_ATTITUDE_TARGET: 49,
    MSG_SET_POSITION_TARGET_LOCAL_NED: 143,
}

MAV_CMD_DO_SET_MODE = 176
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
ATTITUDE_TARGET_MASK_YAW_RATE_THRUST = 0x83  # ignore q, roll_rate, pitch_rate; use yaw_rate & thrust

ROVER_MODE_HOLD = 4
ROVER_MODE_GUIDED = 15


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def mavlink_crc(data: bytes, crc_extra: int) -> int:
    """Compute MAVLink X.25 CRC-16/MCRF4XX over header[1:] + payload + crc_extra."""
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    tmp = crc_extra ^ (crc & 0xFF)
    tmp ^= (tmp << 4) & 0xFF
    crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def encode_frame(msgid: int, payload: bytes, seq: int, sysid: int = 255, compid: int = 190) -> bytes:
    """Encode a MAVLink v2 frame with trailing-zero truncation."""
    crc_extra = CRC_EXTRA[msgid]
    trimmed = payload.rstrip(b'\x00')
    if not trimmed:
        trimmed = payload[:1]
    header = struct.pack(
        '<BBBBBBBBB',
        MAVLINK_STX_V2,
        len(trimmed),
        0,
        0,
        seq & 0xFF,
        sysid & 0xFF,
        compid & 0xFF,
        msgid & 0xFF,
        (msgid >> 8) & 0xFF,
    ) + bytes([(msgid >> 16) & 0xFF])
    crc = mavlink_crc(header[1:] + trimmed, crc_extra)
    return header + trimmed + struct.pack('<H', crc)


def decode_frames(buffer: bytearray):
    """Extract valid MAVLink v2 frames (sysid, compid, msgid, payload) from buffer."""
    frames = []
    idx = 0
    n = len(buffer)
    while idx < n:
        if buffer[idx] != MAVLINK_STX_V2:
            idx += 1
            continue
        if idx + 12 > n:
            break
        plen = buffer[idx + 1]
        incompat = buffer[idx + 2]
        frame_len = 12 + plen + (13 if (incompat & 0x01) else 0)
        if idx + frame_len > n:
            break
        msgid = buffer[idx + 7] | (buffer[idx + 8] << 8) | (buffer[idx + 9] << 16)
        payload = bytes(buffer[idx + 10:idx + 10 + plen])
        crc_got = struct.unpack_from('<H', buffer, idx + 10 + plen)[0]
        if msgid in CRC_EXTRA:
            crc_exp = mavlink_crc(bytes(buffer[idx + 1:idx + 10 + plen]), CRC_EXTRA[msgid])
            if crc_got == crc_exp:
                frames.append((buffer[idx + 5], buffer[idx + 6], msgid, payload))
        idx += frame_len
    if idx > 0:
        del buffer[:idx]
    return frames


def ned_to_ros_planar(
    x_n: float, y_e: float, yaw_ned: float, origin: tuple[float, float, float]
) -> tuple[float, float, float]:
    """Convert NED (x_n, y_e, yaw_ned) to local ROS ENU planar (x, y, yaw) relative to origin."""
    x0_n, y0_e, yaw0_ned = origin
    dx_n = x_n - x0_n
    dy_e = y_e - y0_e
    c0, s0 = math.cos(yaw0_ned), math.sin(yaw0_ned)
    x_rel = c0 * dx_n + s0 * dy_e
    y_rel = s0 * dx_n - c0 * dy_e
    yaw_rel = wrap_angle(-(yaw_ned - yaw0_ned))
    return x_rel, y_rel, yaw_rel


def ned_vel_to_body_vw(vx_n: float, vy_e: float, yaw_ned: float, yawspeed_ned: float) -> tuple[float, float]:
    """Project NED velocity onto body forward axis and convert yaw rate to ROS (+CCW)."""
    v_fwd = vx_n * math.cos(yaw_ned) + vy_e * math.sin(yaw_ned)
    w_ros = -yawspeed_ned
    return v_fwd, w_ros


def ros_vw_to_ned_yaw_rate(angular_z: float) -> float:
    """Convert ROS angular.z (+CCW) to MAVLink NED yaw_rate (+CW)."""
    return -angular_z


def speed_to_thrust(v: float, thrust_per_ms: float, max_thrust: float) -> float:
    """Convert a speed in m/s to the Pixhawk thrust number (-1..1), limited to max_thrust."""
    if abs(v) < 1e-4:
        return 0.0
    return clamp(v * thrust_per_ms, max_thrust)


def scale_odom(x: float, y: float, v: float, scale: float) -> tuple[float, float, float]:
    """Turn reported wheel distances into real metres. The heading comes from the gyro: not scaled."""
    return x * scale, y * scale, v * scale


class SpeedController:
    """Turn the wanted speed into thrust, using the speed the wheels really have.

    The Pixhawk treats thrust as a requested speed and builds up motor power slowly: after a
    small request the robot stands still for seconds. So this controller
      1. asks for a lot (start_thrust) until the wheels turn, for start_boost_s at most;
      2. asks for more than needed while too slow and for less while too fast (gain);
      3. remembers a lasting error and removes it (integral), within a limit;
      4. on a stop asks for a little reverse (brake_thrust) until the robot is slow. On a plain
         zero the Pixhawk lets go of its built-up motor power slowly and the robot rolls on.
    All speeds are real m/s. With the last four arguments at 0 it is a plain conversion.
    """

    MOVING = 0.04          # m/s: the wheels certainly turn
    STANDING = 0.02        # m/s: the wheels certainly stand
    MAX_CORRECTION = 0.5   # m/s, limit of the remembered error

    def __init__(self, thrust_per_ms: float, max_thrust: float,
                 gain: float = 0.0, integral: float = 0.0, start_thrust: float = 0.0,
                 brake_thrust: float = 0.0, start_boost_s: float = 1.5, brake_until: float = 0.08,
                 brake_max_s: float = 1.5) -> None:
        self.thrust_per_ms, self.max_thrust = thrust_per_ms, max_thrust
        self.start_boost_s = start_boost_s   # a blocked robot must not be pushed at start_thrust forever
        self.brake_until = brake_until       # m/s: below this the Pixhawk switches the motors off by itself
        self.brake_max_s = brake_max_s       # so that a wrong speed report cannot drive us back
        self.gain, self.integral = gain, integral
        self.start_thrust, self.brake_thrust = start_thrust, brake_thrust
        self.reset()

    def reset(self) -> None:
        self.direction = 0
        self.moving = False
        self.standing_s = 0.0
        self.correction = 0.0
        self.braking = 0       # direction we are stopping from, 0 when not braking
        self.braking_s = 0.0

    def step(self, wanted: float, measured: float | None, dt: float) -> float:
        """measured is None when the odometry is stale: then there is no boost and no correction."""
        direction = 0 if abs(wanted) < 1e-4 else (1 if wanted > 0.0 else -1)
        if direction != self.direction:  # a stop or a change of direction starts from scratch
            stopping_from = self.direction if direction == 0 else 0
            self.reset()
            self.direction, self.braking = direction, stopping_from
        if direction == 0:
            return self._brake(measured, dt)
        if measured is None:
            self.reset()
            return speed_to_thrust(wanted, self.thrust_per_ms, self.max_thrust)

        # From here on speeds count in the wanted direction, so reversing works the same way.
        wanted, measured = abs(wanted), measured * direction
        if measured > self.MOVING:
            self.moving, self.standing_s = True, 0.0
        elif measured < self.STANDING:
            self.moving = False
            self.standing_s += dt
        error = wanted - measured
        thrust = self.thrust_per_ms * (wanted + self.gain * error + self.correction)
        # Remember the error only while rolling and while more or less thrust can still help.
        useless = (thrust >= self.max_thrust and error > 0.0) or (thrust <= 0.0 and error < 0.0)
        if self.moving and not useless:
            self.correction = clamp(self.correction + self.integral * error * dt, self.MAX_CORRECTION)
        if not self.moving and self.standing_s <= self.start_boost_s:
            thrust = max(thrust, self.start_thrust)
        # Never ask for the opposite direction to slow down.
        return direction * min(max(thrust, 0.0), self.max_thrust)

    def _brake(self, measured: float | None, dt: float) -> float:
        self.braking_s += dt
        if measured is None or measured * self.braking < self.brake_until or self.braking_s > self.brake_max_s:
            self.braking = 0   # done: from now on it is a plain zero
        return -self.braking * min(self.brake_thrust, self.max_thrust)


class SerialPort:
    """Non-blocking POSIX serial wrapper using termios."""

    def __init__(self, device: str, baudrate: int) -> None:
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        baud_const = getattr(termios, f'B{baudrate}')
        attrs[4] = baud_const
        attrs[5] = baud_const
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = (attrs[2] & ~termios.CSIZE) | termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read(self, max_bytes: int = 4096) -> bytes:
        r, _, _ = select.select([self.fd], [], [], 0.0)
        if not r:
            return b''
        try:
            return os.read(self.fd, max_bytes)
        except BlockingIOError:
            return b''

    def write(self, data: bytes) -> None:
        if self.fd >= 0:
            os.write(self.fd, data)

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


class MavlinkBridgeNode(Node):
    """Bridges ArduPilot Rover MAVLink v2 (/dev/ttyS3) to /odom, /tf, and /cmd_vel."""

    def setting(self, name, default):
        """A value from config/settings.yaml; the default is used only without that file."""
        # Without dynamic typing ROS refuses to start for a 2 where the default is 2.0.
        value = self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value
        return type(default)(value)

    def __init__(self) -> None:
        super().__init__('mavlink_bridge')
        port = self.setting('serial_port', '/dev/ttyS3')
        baud = self.setting('baudrate', 57600)
        self.max_linear = self.setting('max_linear', 0.10)
        self.start_linear = self.setting('start_linear', 0.0)
        self.max_angular = self.setting('max_angular', 0.30)
        self.thrust_per_ms = self.setting('thrust_per_ms', 3.5)
        self.max_thrust = self.setting('max_thrust', 0.60)
        # Real metres / reported metres, from the push test. 1.0 = no correction.
        # Use this OR correct WENC_CPR / WENC_RADIUS on the Pixhawk, never both.
        self.odom_scale = self.setting('odom_scale', 1.0)
        for name in ('thrust_per_ms', 'max_thrust', 'odom_scale'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be a positive number, got {value}')
        # Speed control, see SpeedController. All four at 0 = off, thrust is v * thrust_per_ms.
        self.speed = SpeedController(
            self.thrust_per_ms, self.max_thrust,
            gain=self.setting('speed_gain', 0.0),
            integral=self.setting('speed_integral', 0.0),
            start_thrust=self.setting('start_thrust', 0.0),
            brake_thrust=self.setting('brake_thrust', 0.0),
            start_boost_s=self.setting('start_boost_s', 1.5),
            brake_until=self.setting('brake_until', 0.08),
            brake_max_s=self.setting('brake_max_s', 1.5),
        )
        for name in ('gain', 'integral', 'start_thrust', 'brake_thrust', 'start_boost_s', 'brake_until', 'brake_max_s'):
            value = getattr(self.speed, name)
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f'speed control: {name} must be 0 or more, got {value}')
        self.speed_mono = None
        self.thrust = 0.0
        self.cmd_timeout = self.setting('cmd_timeout_s', 0.50)
        self.stream_hz = self.setting('stream_hz', 20.0)
        self.stop_on_zero = self.setting('stop_on_zero', False)

        self.serial = SerialPort(port, baud)
        self.rx_buf = bytearray()
        self.tx_seq = 0
        self.boot_time = time.monotonic()

        self.target_sysid = 1
        self.target_compid = 1
        self.hb_mono = None
        self.armed = False
        self.mode = -1
        self.servo = None
        self.att_mono = None
        self.yaw_ned = None
        self.yawspeed_ned = 0.0
        self.pos_mono = None
        self.ned_pos = None
        self.ned_vel = (0.0, 0.0)
        self.origin = None

        self.scan_mono = None
        self.enabled = False
        self.last_cmd = None  # (v, w, mono)
        self.last_stream_req = 0.0
        self.last_gcs_hb = 0.0
        self.last_status_pub = 0.0

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.status_pub = self.create_publisher(String, '/mavlink/status', 10)
        self.tf_pub = TransformBroadcaster(self)

        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)

        self.create_service(Trigger, '/robocar/check_ready', self.on_check_ready)
        self.create_service(SetBool, '/robocar/enable_control', self.on_enable)
        self.create_service(Trigger, '/robocar/set_guided', self.on_set_guided)
        self.create_service(Trigger, '/robocar/set_hold', self.on_set_hold)

        self.create_timer(0.02, self.poll_serial)
        self.create_timer(0.10, self.control_tick)
        self.get_logger().info(f'MAVLink v2 bridge opened {port} @ {baud} baud')

    def send_frame(self, msgid: int, payload: bytes) -> None:
        raw = encode_frame(msgid, payload, self.tx_seq)
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        self.serial.write(raw)

    def send_gcs_heartbeat(self) -> None:
        payload = struct.pack('<IBBBBB', 0, 6, 8, 0, 0, 3)
        self.send_frame(MSG_HEARTBEAT, payload)

    def send_command_long(self, cmd: int, p1=0.0, p2=0.0, p3=0.0, p4=0.0, p5=0.0, p6=0.0, p7=0.0) -> None:
        payload = struct.pack(
            '<fffffffHBBB',
            float(p1), float(p2), float(p3), float(p4), float(p5), float(p6), float(p7),
            int(cmd), self.target_sysid, self.target_compid, 0,
        )
        self.send_frame(MSG_COMMAND_LONG, payload)

    def request_streams(self) -> None:
        interval_us = int(round(1_000_000.0 / max(1.0, self.stream_hz)))
        self.send_command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MSG_ATTITUDE, interval_us)
        self.send_command_long(MAV_CMD_SET_MESSAGE_INTERVAL, MSG_LOCAL_POSITION_NED, interval_us)

    def measured_speed(self) -> float | None:
        """Real forward speed from the wheels, or None if it is older than 0.3 s."""
        if self.pos_mono is None or self.yaw_ned is None or time.monotonic() - self.pos_mono > 0.3:
            return None
        v, _w = ned_vel_to_body_vw(self.ned_vel[0], self.ned_vel[1], self.yaw_ned, self.yawspeed_ned)
        return v * self.odom_scale

    def thrust_for(self, v: float) -> float:
        now = time.monotonic()
        dt = 0.0 if self.speed_mono is None else min(now - self.speed_mono, 0.2)
        self.speed_mono = now
        return self.speed.step(v, self.measured_speed(), dt)

    def send_velocity(self, v: float, w: float) -> None:
        t_ms = int((time.monotonic() - self.boot_time) * 1000.0) & 0xFFFFFFFF
        thrust = self.thrust = self.thrust_for(v)
        yaw_rate = ros_vw_to_ned_yaw_rate(w)
        payload = struct.pack(
            '<IffffffffBBB',
            t_ms,
            1.0, 0.0, 0.0, 0.0,
            0.0, 0.0, float(yaw_rate),
            float(thrust),
            self.target_sysid,
            self.target_compid,
            ATTITUDE_TARGET_MASK_YAW_RATE_THRUST,
        )
        self.send_frame(MSG_SET_ATTITUDE_TARGET, payload)

    def set_mode(self, mode: int) -> None:
        self.send_command_long(MAV_CMD_DO_SET_MODE, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)

    def on_scan(self, _msg: LaserScan) -> None:
        self.scan_mono = time.monotonic()

    def on_cmd(self, msg: TwistStamped) -> None:
        if msg.header.frame_id not in ('base_link', 'base_footprint', ''):
            self.disable('invalid cmd frame_id')
            return
        v = float(msg.twist.linear.x)
        w = float(msg.twist.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            self.disable('non-finite cmd_vel')
            return
        if self.enabled and self.stop_on_zero and abs(v) < 1e-9 and abs(w) < 1e-9:
            self.disable('explicit zero command')
            return
        if self.enabled:
            self.last_cmd = (clamp(v, max(self.max_linear, self.start_linear)), clamp(w, self.max_angular), time.monotonic())

    def disable(self, reason: str, request_hold: bool = True) -> None:
        was_enabled = self.enabled
        self.enabled = False
        self.last_cmd = None
        self.speed.reset()
        if was_enabled:
            self.send_velocity(0.0, 0.0)
            if request_hold:
                self.set_mode(ROVER_MODE_HOLD)
            self.publish_status()
            self.get_logger().info(f'Control disabled ({reason})')

    def readiness_problems(self) -> list[str]:
        now = time.monotonic()
        problems = []
        if self.hb_mono is None or (now - self.hb_mono) > 2.5:
            problems.append('no MAVLink HEARTBEAT from Pixhawk')
        else:
            if not self.armed:
                problems.append('Rover is Disarmed')
            if self.mode != ROVER_MODE_GUIDED:
                problems.append(f'Rover mode={self.mode}, expected Guided={ROVER_MODE_GUIDED}')
        if self.att_mono is None or self.pos_mono is None or (now - self.pos_mono) > 0.8:
            problems.append('no fresh EKF /odom from Pixhawk')
        if self.scan_mono is None or (now - self.scan_mono) > 0.8:
            problems.append('no fresh /scan from LiDAR')
        return problems

    def on_check_ready(self, _req, resp):
        problems = self.readiness_problems()
        resp.success = not problems
        resp.message = '; '.join(problems) if problems else 'Ready; call enable_control to drive'
        return resp

    def on_enable(self, req, resp):
        if not req.data:
            self.disable('explicit disable')
            resp.success = True
            resp.message = 'Control disabled, Hold requested'
            return resp
        problems = self.readiness_problems()
        if problems:
            self.enabled = False
            resp.success = False
            resp.message = '; '.join(problems)
            return resp
        self.enabled = True
        self.last_cmd = None
        self.speed.reset()
        self.publish_status()
        resp.success = True
        resp.message = 'Control enabled; streaming /cmd_vel to Pixhawk Guided'
        return resp

    def on_set_guided(self, _req, resp):
        self.set_mode(ROVER_MODE_GUIDED)
        resp.success = True
        resp.message = 'Requested Guided=15'
        return resp

    def on_set_hold(self, _req, resp):
        self.disable('set_hold service', request_hold=True)
        self.set_mode(ROVER_MODE_HOLD)
        resp.success = True
        resp.message = 'Requested Hold=4'
        return resp

    def poll_serial(self) -> None:
        chunk = self.serial.read()
        if chunk:
            self.rx_buf.extend(chunk)
        for sysid, compid, msgid, payload in decode_frames(self.rx_buf):
            if msgid == MSG_HEARTBEAT:
                cmode, vtype, _ap, bmode, _status, _ver = struct.unpack(
                    '<IBBBBB', payload.ljust(9, b'\x00')[:9]
                )
                if vtype == 6:  # ignore echoed GCS heartbeats
                    continue
                self.target_sysid = sysid
                self.target_compid = compid
                self.mode = cmode
                self.armed = bool(bmode & 0x80)
                self.hb_mono = time.monotonic()
            elif msgid == MSG_ATTITUDE:
                _t_ms, _roll, _pitch, yaw, _rs, _ps, ys = struct.unpack(
                    '<Iffffff', payload.ljust(28, b'\x00')[:28]
                )
                if math.isfinite(yaw) and math.isfinite(ys):
                    self.yaw_ned = yaw
                    self.yawspeed_ned = ys
                    self.att_mono = time.monotonic()
            elif msgid == MSG_LOCAL_POSITION_NED:
                _t_ms, x_n, y_e, _z, vx_n, vy_e, _vz = struct.unpack(
                    '<Iffffff', payload.ljust(28, b'\x00')[:28]
                )
                if all(math.isfinite(val) for val in (x_n, y_e, vx_n, vy_e)):
                    self.ned_pos = (x_n, y_e)
                    self.ned_vel = (vx_n, vy_e)
                    self.pos_mono = time.monotonic()
                    self.publish_odom()
            elif msgid == MSG_SERVO_OUTPUT_RAW:
                vals = struct.unpack('<IHHHHHHHHB', payload.ljust(21, b'\x00')[:21])
                self.servo = vals[1:5]

    def publish_odom(self) -> None:
        if self.ned_pos is None or self.yaw_ned is None:
            return
        if self.origin is None:
            self.origin = (self.ned_pos[0], self.ned_pos[1], self.yaw_ned)
        x, y, yaw = ned_to_ros_planar(self.ned_pos[0], self.ned_pos[1], self.yaw_ned, self.origin)
        v_fwd, w_ros = ned_vel_to_body_vw(self.ned_vel[0], self.ned_vel[1], self.yaw_ned, self.yawspeed_ned)
        x, y, v_fwd = scale_odom(x, y, v_fwd, self.odom_scale)
        stamp = self.get_clock().now().to_msg()
        qz = math.sin(0.5 * yaw)
        qw = math.cos(0.5 * yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v_fwd
        odom.twist.twist.angular.z = w_ros
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_pub.sendTransform(tf)

    def publish_status(self) -> None:
        now = time.monotonic()
        odom_ok = self.pos_mono is not None and (now - self.pos_mono) < 0.8
        payload = {
            'hb_ok': self.hb_mono is not None and (now - self.hb_mono) < 2.5,
            'armed': self.armed,
            'mode': self.mode,
            'odom_ok': odom_ok,
            'yaw_deg': None if self.yaw_ned is None else round(math.degrees(self.yaw_ned), 1),
            'servo': None if self.servo is None else list(self.servo),
            'enabled': self.enabled,
            'odom_scale': self.odom_scale,
            'thrust': round(self.thrust, 2),
            'problems': self.readiness_problems(),
        }
        self.status_pub.publish(String(data=json.dumps(payload)))
        self.last_status_pub = now

    def control_tick(self) -> None:
        now = time.monotonic()
        if now - self.last_gcs_hb >= 1.0:
            self.send_gcs_heartbeat()
            self.last_gcs_hb = now
        if now - self.last_stream_req >= 5.0:
            self.request_streams()
            self.last_stream_req = now

        if self.enabled:
            if not self.armed or self.mode != ROVER_MODE_GUIDED:
                self.disable('Pixhawk left Armed+Guided', request_hold=False)
            elif self.last_cmd is not None:
                v, w, cmd_t = self.last_cmd
                if (now - cmd_t) > self.cmd_timeout:
                    self.disable('cmd_vel timeout')
                else:
                    self.send_velocity(v, w)

        if now - self.last_status_pub >= 0.5:
            self.publish_status()

    def destroy_node(self) -> None:
        self.disable('shutdown')
        self.serial.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = MavlinkBridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
