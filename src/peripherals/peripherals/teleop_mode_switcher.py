#!/usr/bin/env python3
# encoding: utf-8
"""
Teleop Mode Switcher, command gateway and latched e-stop for AnZym_ROSOrin.

This node is the ONLY publisher of /controller/cmd_vel (the drive node listens to
nothing else). All velocity commands use the standard ROS convention:
linear.x in m/s, angular.z = body yaw rate in rad/s.

Sources:
 1. LOCAL      onboard wireless joystick   /controller/cmd_vel_local, /joy/cmd_vel
 2. GCS_REMOTE GCS gamepad over rosbridge   /gcs/cmd_vel
 3. AUTO       Nav2 / autonomy / GCS stops  /cmd_vel  (only while LOCAL mode is idle)

Rules:
 - A moving local joystick always wins: it takes over from GCS_REMOTE and AUTO.
 - GCS_REMOTE requires a command stream (the GCS sends keep-alive zeros while idle).
   If it stops for heartbeat_timeout_sec (2.0 s), the robot halts and reverts to LOCAL.
 - E-stop is latched. Engage with service /emergency_stop (SetBool data=true) or by
   publishing std_msgs/Bool true on /emergency_stop. While engaged every source is
   ignored and zero velocity is published at 10 Hz. Only an explicit release
   (data=false) clears it. State is published on /emergency_stop_state.
 - The drive node additionally stops the motors if /controller/cmd_vel goes quiet
   for 0.5 s, so a dead source can never leave the robot driving.
"""

import json
import socket
import threading
import time
import urllib.request

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ros_robot_controller_msgs.msg import BuzzerState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


def is_moving(msg: Twist, eps: float = 0.01) -> bool:
    return abs(msg.linear.x) > eps or abs(msg.linear.y) > eps or abs(msg.angular.z) > eps


class TeleopModeSwitcher(Node):
    def __init__(self):
        super().__init__('teleop_mode_switcher')

        self.declare_parameter('default_mode', 'LOCAL')  # 'LOCAL' or 'GCS_REMOTE'
        self.declare_parameter('heartbeat_timeout_sec', 2.0)
        self.declare_parameter('local_idle_sec', 0.5)
        self.declare_parameter('gcs_host', '')  # empty disables auto-registration beacon

        self.mode = self.get_parameter('default_mode').value.upper()
        self.heartbeat_timeout = float(self.get_parameter('heartbeat_timeout_sec').value)
        self.local_idle = float(self.get_parameter('local_idle_sec').value)
        self.gcs_host = str(self.get_parameter('gcs_host').value)

        self.last_gcs_msg_time = 0.0
        self.last_local_motion_time = 0.0
        self.estop = False

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 1)
        self.mode_status_pub = self.create_publisher(String, '/teleop_mode_status', 1)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.estop_state_pub = self.create_publisher(Bool, '/emergency_stop_state', latched)

        # Sources
        self.create_subscription(Twist, '/controller/cmd_vel_local', self.local_cmd_callback, 1)
        self.create_subscription(Twist, '/joy/cmd_vel', self.local_cmd_callback, 1)
        self.create_subscription(Twist, '/gcs/cmd_vel', self.gcs_cmd_callback, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.auto_cmd_callback, 1)

        # E-stop (service for ROS callers, topic for rosbridge clients)
        self.create_service(SetBool, '/emergency_stop', self.handle_estop_srv)
        self.create_subscription(Bool, '/emergency_stop', self.handle_estop_topic, 10)

        # Mode service
        self.create_service(SetBool, '/set_teleop_mode', self.handle_set_teleop_mode)

        self.create_timer(0.1, self.tick)               # watchdog + e-stop hold
        self.create_timer(1.0, self.publish_status)
        if self.gcs_host:
            self.create_timer(10.0, self.trigger_async_beacon)

        self.publish_estop_state()
        self.get_logger().info(
            f'Teleop gateway ready. Mode: {self.mode}, GCS timeout {self.heartbeat_timeout}s')

    # ── status ──────────────────────────────────────────────────────────────
    def publish_status(self):
        msg = String()
        msg.data = 'ESTOP' if self.estop else self.mode
        self.mode_status_pub.publish(msg)
        self.publish_estop_state()

    def publish_estop_state(self):
        msg = Bool()
        msg.data = self.estop
        self.estop_state_pub.publish(msg)

    def _publish_twist(self, msg: Twist):
        self.cmd_vel_pub.publish(msg)

    # ── e-stop ──────────────────────────────────────────────────────────────
    def set_estop(self, engage: bool, source: str):
        if engage == self.estop:
            return
        self.estop = engage
        if engage:
            self._publish_twist(Twist())
            self.get_logger().warn(f'E-STOP ENGAGED by {source}')
            self.trigger_buzzer(freq=1000, repeat=3)
        else:
            self.mode = 'LOCAL'
            self.get_logger().warn(f'E-stop released by {source}; mode LOCAL')
            self.trigger_buzzer(freq=2500, repeat=1)
        self.publish_status()

    def handle_estop_srv(self, request, response):
        self.set_estop(bool(request.data), 'service')
        response.success = True
        response.message = 'E-stop engaged' if self.estop else 'E-stop released'
        return response

    def handle_estop_topic(self, msg: Bool):
        self.set_estop(bool(msg.data), 'topic')

    # ── mode ────────────────────────────────────────────────────────────────
    def handle_set_teleop_mode(self, request, response):
        """data=True -> GCS_REMOTE, data=False -> LOCAL."""
        if self.estop:
            response.success = False
            response.message = 'E-stop engaged; release it first'
            return response
        self.mode = 'GCS_REMOTE' if request.data else 'LOCAL'
        self.last_gcs_msg_time = time.time()
        self.publish_status()
        response.success = True
        response.message = f'Teleop mode set to {self.mode}'
        self.get_logger().info(response.message)
        self.trigger_buzzer(freq=3000 if request.data else 1500, repeat=1)
        return response

    # ── sources ─────────────────────────────────────────────────────────────
    def local_cmd_callback(self, msg: Twist):
        if self.estop:
            return
        moving = is_moving(msg)
        if moving:
            self.last_local_motion_time = time.time()
            if self.mode != 'LOCAL':
                self.mode = 'LOCAL'
                self.get_logger().info('Local joystick took over control')
                self.publish_status()
        if self.mode == 'LOCAL':
            self._publish_twist(msg)

    def gcs_cmd_callback(self, msg: Twist):
        if self.estop:
            return
        self.last_gcs_msg_time = time.time()
        if self.mode != 'GCS_REMOTE' and is_moving(msg, 0.001):
            if time.time() - self.last_local_motion_time < self.local_idle:
                return  # local operator is driving; do not let the GCS steal control
            self.mode = 'GCS_REMOTE'
            self.publish_status()
            self.trigger_buzzer(freq=2800, repeat=1)
        if self.mode == 'GCS_REMOTE':
            self._publish_twist(msg)

    def auto_cmd_callback(self, msg: Twist):
        if self.estop:
            return
        if self.mode != 'LOCAL':
            return
        if time.time() - self.last_local_motion_time < self.local_idle:
            return
        self._publish_twist(msg)

    # ── watchdog ────────────────────────────────────────────────────────────
    def tick(self):
        if self.estop:
            self._publish_twist(Twist())
            return
        if self.mode == 'GCS_REMOTE':
            elapsed = time.time() - self.last_gcs_msg_time
            if elapsed > self.heartbeat_timeout:
                self.get_logger().warn(
                    f'GCS command stream lost ({elapsed:.1f}s > {self.heartbeat_timeout}s). '
                    'Halting and reverting to LOCAL.')
                self.mode = 'LOCAL'
                self._publish_twist(Twist())
                self.publish_status()
                self.trigger_buzzer(freq=1000, repeat=2)

    # ── GCS auto-registration beacon (optional) ─────────────────────────────
    def trigger_async_beacon(self):
        threading.Thread(target=self._beacon_worker, daemon=True).start()

    def _beacon_worker(self):
        try:
            my_ip = self.get_local_ip()
            hostname = socket.gethostname()
            url = f'http://{self.gcs_host}:8000/api/robots/register'
            payload = json.dumps({
                'robot_id': hostname.lower().replace('-', '_'),
                'robot_name': f'Robot {hostname}',
                'host': my_ip,
                'port': 9090,
            }).encode('utf-8')
            req = urllib.request.Request(url, data=payload, headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(req, timeout=0.5):
                pass
        except Exception as e:  # noqa: BLE001 - best effort beacon
            self.get_logger().debug(f'GCS beacon failed: {e}')

    @staticmethod
    def get_local_ip():
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(('8.8.8.8', 80))
            ip = s.getsockname()[0]
            s.close()
            return ip
        except OSError:
            return '127.0.0.1'

    def trigger_buzzer(self, freq=2000, repeat=1):
        msg = BuzzerState()
        msg.freq = freq
        msg.on_time = 0.08
        msg.off_time = 0.05
        msg.repeat = repeat
        self.buzzer_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopModeSwitcher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
