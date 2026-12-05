"""Strict VCU simulator over SocketCAN.

FSD side (can_interface) sends 0x210 at 100 ms and 0x301 at 50 ms.  This node
plays the VCU/RES role: 0x501 mission mode at 1 Hz, 0x211 state at 10 Hz and
one-shot 0x1E4 GO/emergency frames.  Decoded 0x210 commands are forwarded to
vehicle_model on /sim/can_control_command.
"""

import os
import socket
import struct
import time

import rclpy
from rclpy.node import Node
from autoware_msgs.msg import Command
from std_msgs.msg import UInt8

MISSION_MODE_IDS = {
    'acceleration': 2,
    'trackdrive': 3,
    'skidpad': 4,
    'ebs_test': 5,
    'inspection': 6,
}

STATE_SILENT = 0
STATE_WAIT_HV = 6
STATE_SELF_CHECK = 7
STATE_SELF_CHECK_DONE = 8

RES_EMERGENCY = 0x10
RES_REMOTE_ONLINE = 0x11
RES_START = 0x13
RES_SENSOR_FAILURE = 18  # /sim/can_res_command：模拟 0x301 心跳丢失


class CANBusSimulator(Node):
    def __init__(self):
        super().__init__('can_simulator')

        self.declare_parameter('channel', 'vcan0')
        self.declare_parameter('poll_interval_sec', 0.02)
        self.declare_parameter('frames.control.id', 0x210)
        self.declare_parameter('frames.heartbeat.id', 0x301)
        self.declare_parameter('frames.vcu.id', 0x501)
        self.declare_parameter('frames.vcu_state.id', 0x211)
        self.declare_parameter('frames.res.id', 0x1E4)
        self.declare_parameter('vcu_period_sec', 1.0)
        self.declare_parameter('vcu_state_period_sec', 0.1)
        self.declare_parameter('mission_mode', 'trackdrive')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('go_gate.enabled', True)
        self.declare_parameter('go_gate.wait_sec', 5.0)
        self.declare_parameter('go_gate.stale_sec', 1.0)
        self.declare_parameter('control_timeout_sec', 0.5)
        self.declare_parameter('heartbeat_timeout_sec', 0.5)
        self.declare_parameter('steer.max_steer_angle', 28.0)
        self.declare_parameter('res_command_topic', '/sim/can_res_command')
        self.declare_parameter('actuation_topic', '/sim/can_control_command')

        self.channel = str(self.get_parameter('channel').value)
        self.poll_interval = max(
            float(self.get_parameter('poll_interval_sec').value), 0.001)
        self.control_id = int(self.get_parameter('frames.control.id').value)
        self.heartbeat_id = int(
            self.get_parameter('frames.heartbeat.id').value)
        self.vcu_id = int(self.get_parameter('frames.vcu.id').value)
        self.vcu_state_id = int(
            self.get_parameter('frames.vcu_state.id').value)
        self.res_id = int(self.get_parameter('frames.res.id').value)
        self.vcu_period = max(
            float(self.get_parameter('vcu_period_sec').value), 0.01)
        self.vcu_state_period = max(
            float(self.get_parameter('vcu_state_period_sec').value), 0.01)
        mode_name = str(self.get_parameter('mission_mode').value)
        self.mission_mode = MISSION_MODE_IDS.get(mode_name, 3)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.go_gate_enabled = bool(
            self.get_parameter('go_gate.enabled').value)
        self.go_gate_wait = max(
            float(self.get_parameter('go_gate.wait_sec').value), 0.0)
        self.go_gate_stale = float(
            self.get_parameter('go_gate.stale_sec').value)
        self.control_timeout = float(
            self.get_parameter('control_timeout_sec').value)
        self.heartbeat_timeout = float(
            self.get_parameter('heartbeat_timeout_sec').value)
        self.max_steer_angle = float(
            self.get_parameter('steer.max_steer_angle').value)
        res_topic = str(self.get_parameter('res_command_topic').value)
        actuation_topic = str(
            self.get_parameter('actuation_topic').value)

        try:
            self.sock = socket.socket(
                socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            self.sock.bind((self.channel,))
            self.sock.setblocking(False)
        except OSError as error:
            self.get_logger().error(
                f'cannot open CAN interface {self.channel}: {error}')
            raise

        self.actuation_pub = self.create_publisher(
            Command, actuation_topic, 10)
        self.res_sub = self.create_subscription(
            UInt8, res_topic, self.on_res_command, 10)

        self._start_time = time.monotonic()
        self._state = STATE_WAIT_HV
        self._go_ready_time = None
        self._go_sent = False
        self._emergency = False
        self._last_state_tx = None
        self._last_mode_tx = None
        self._last_control_rx = None
        self._last_heartbeat_rx = None
        self._heartbeat_seen = False
        self._sensor_failure_at = None
        self._last_timeout_pub = None
        self._throttle = 0.0
        self._steer = 0.0
        self._online = False

        self._log_dir = os.environ.get('WUTA_RUN_DIR', '')
        self._log_files = {}

        self.timer = self.create_timer(self.poll_interval, self.tick)
        self.get_logger().info(
            f'can_simulator started on {self.channel}: '
            f'0x{self.vcu_id:X}/0x{self.vcu_state_id:X}/0x{self.res_id:X} '
            f'-> 0x{self.control_id:X}/0x{self.heartbeat_id:X}, '
            f'mode={mode_name}({self.mission_mode})')

    # ------------------------------------------------------------------ CAN
    def _log_frame(self, direction, can_id, data):
        if not self._log_dir:
            return
        path = os.path.join(self._log_dir, 'can', direction,
                            f'0x{can_id:03X}.log')
        handle = self._log_files.get(path)
        if handle is None:
            try:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                handle = open(path, 'a', encoding='utf-8')
                self._log_files[path] = handle
            except OSError:
                return
        stamp = time.strftime('%Y-%m-%d %H:%M:%S')
        payload = ' '.join(f'{byte:02X}' for byte in data)
        handle.write(f'{stamp} {direction} 0x{can_id:03X} [{len(data)}] '
                     f'{payload}\n')
        handle.flush()

    def _send(self, can_id, data):
        payload = bytes(data).ljust(8, b'\x00')[:8]
        frame = struct.pack('=IB3x8s', can_id, len(payload), payload)
        try:
            self.sock.send(frame)
        except OSError as error:
            self.get_logger().warn(
                f'send 0x{can_id:X} failed: {error}')
            return
        self._log_frame('vcu2fsd', can_id, payload)

    def _recv(self):
        while True:
            try:
                frame, _ = self.sock.recvfrom(16)
            except BlockingIOError:
                return
            except OSError:
                return
            can_id, dlc, data = struct.unpack('=IB3x8s', frame)
            can_id &= 0x1FFFFFFF
            data = data[:dlc]
            self._log_frame('fsd2vcu', can_id, data)
            if can_id == self.control_id and len(data) >= 6:
                self._handle_control(data)
            elif can_id == self.heartbeat_id:
                self._heartbeat_seen = True
                self._last_heartbeat_rx = time.monotonic()

    def _handle_control(self, data):
        s1 = (data[0] << 8) | data[1]
        s2 = (data[2] << 8) | data[3]
        if s1 <= 32767:
            throttle = (s1 - 32767.0) / 32767.0
        else:
            throttle = (s1 - 32767.0) / 32768.0
        if s2 <= 32767:
            steer = (32767.0 - s2) / 32767.0 * self.max_steer_angle
        else:
            steer = (32767.0 - s2) / 32768.0 * self.max_steer_angle
        online = data[4] == 1
        self._online = online
        self._last_control_rx = time.monotonic()
        if online:
            self._throttle = max(-1.0, min(1.0, throttle))
            self._steer = max(-self.max_steer_angle,
                              min(steer, self.max_steer_angle))
        else:
            self._throttle = 0.0
            self._steer = 0.0
        self._publish_actuation()

    def _publish_actuation(self):
        command = Command()
        if self._emergency:
            # VCU 急停：本地强制满制动，不再跟随 0x210 的零开度滑行。
            command.throttle_brake = -1.0
            command.angle = 0.0
        else:
            command.throttle_brake = self._throttle
            command.angle = self._steer
        command.speed = 0.0
        self.actuation_pub.publish(command)

    # ------------------------------------------------------------- mission
    def on_res_command(self, msg: UInt8):
        value = int(msg.data)
        if value == RES_EMERGENCY:
            self._trigger_emergency('RES emergency')
        elif value == RES_REMOTE_ONLINE:
            self._send(self.res_id, [RES_REMOTE_ONLINE])
        elif value == RES_START:
            self._try_start(manual=True)
        elif value == RES_SENSOR_FAILURE:
            self._sensor_failure_at = time.monotonic()
            self.get_logger().error(
                'sensor failure injected: simulating 0x301 heartbeat loss')

    def _trigger_emergency(self, reason):
        if self._emergency:
            return
        self._emergency = True
        self._send(self.res_id, [RES_EMERGENCY])
        self.get_logger().error(f'emergency latched: {reason}')

    def _gate_open(self):
        if self._go_sent or self._emergency:
            return False
        if not self.go_gate_enabled:
            return True
        if self._state != STATE_SELF_CHECK_DONE:
            return False
        if self._go_ready_time is None:
            return False
        now = time.monotonic()
        if now - self._go_ready_time < self.go_gate_wait:
            return False
        if (self.go_gate_stale > 0.0 and
                (self._last_state_tx is None or
                 now - self._last_state_tx > self.go_gate_stale)):
            return False
        return True

    def _try_start(self, manual=False):
        if self._emergency or self._go_sent:
            return
        if not self._gate_open():
            if manual:
                self.get_logger().warn('GO ignored: gate not ready')
            return
        self._go_sent = True
        self._send(self.res_id, [RES_START])
        self.get_logger().info('GO sent (0x1E4=0x13)')

    # ---------------------------------------------------------------- loop
    def tick(self):
        now = time.monotonic()
        self._recv()

        # 0x301 心跳监控：注入传感器失效或真实断流后触发急停。
        if not self._emergency and self._sensor_failure_at is not None:
            if now - self._sensor_failure_at >= self.heartbeat_timeout:
                self._trigger_emergency('0x301 heartbeat lost (simulated)')
        if (not self._emergency and self._heartbeat_seen and
                self._last_heartbeat_rx is not None and
                now - self._last_heartbeat_rx > self.heartbeat_timeout):
            self._trigger_emergency('0x301 heartbeat timeout')

        elapsed = now - self._start_time
        if self._state == STATE_WAIT_HV and elapsed >= 1.0:
            self._state = STATE_SELF_CHECK
        if self._state == STATE_SELF_CHECK and elapsed >= 3.0:
            self._state = STATE_SELF_CHECK_DONE
            self._go_ready_time = now
            self.get_logger().info('self-check complete (state 8)')

        if (self._last_state_tx is None or
                now - self._last_state_tx >= self.vcu_state_period):
            self._send(self.vcu_state_id, [self._state])
            self._last_state_tx = now

        if (self._last_mode_tx is None or
                now - self._last_mode_tx >= self.vcu_period):
            self._send(self.vcu_id, [self.mission_mode])
            self._last_mode_tx = now

        if self.auto_start:
            self._try_start()

        if self._last_control_rx is not None:
            if now - self._last_control_rx > self.control_timeout:
                self._throttle = 0.0
                self._steer = 0.0
                if (self._last_timeout_pub is None or
                        now - self._last_timeout_pub >= 0.1):
                    self._publish_actuation()
                    self._last_timeout_pub = now
        else:
            if (self._last_timeout_pub is None or
                    now - self._last_timeout_pub >= 0.1):
                self._publish_actuation()
                self._last_timeout_pub = now

    def destroy_node(self):
        self._send(self.vcu_state_id, [STATE_SILENT])
        self.sock.close()
        for handle in self._log_files.values():
            handle.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CANBusSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down can_simulator...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
