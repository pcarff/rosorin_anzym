#!/usr/bin/env python3
# encoding: utf-8
import os
import math
import rclpy
import numpy as np
from enum import Enum
from rclpy.node import Node
from sdk.common import val_map
from std_srvs.srv import Trigger
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from ros_robot_controller_msgs.msg import BuzzerState


AXES_MAP = 'lx', 'ly', 'rx', 'ry', 'r2', 'l2', 'hat_x', 'hat_y'
BUTTON_MAP = 'cross', 'circle', '', 'square', 'triangle', '', 'l1', 'r1', 'l2', 'r2', 'select', 'start', '', 'l3', 'r3', '', 'hat_xl', 'hat_xr', 'hat_yu', 'hat_yd', ''


class ButtonState(Enum):
    Normal = 0
    Pressed = 1
    Holding = 2
    Released = 3

class JoystickController(Node):
    def __init__(self, name):
        if not rclpy.ok():
            rclpy.init()
        super().__init__(name)

        self.min_value = 0.08
        self.declare_parameter('max_linear', 0.5)
        self.declare_parameter('max_angular', 2.0)
        self.declare_parameter('max_steering_angle_deg', 45.0)
        self.declare_parameter('wheelbase', 0.17706)
        # Must match the drive node's standstill_ref_speed: with the robot stopped, the
        # steering stick still turns the front wheels (yaw rate sent at zero speed).
        self.declare_parameter('standstill_ref_speed', 0.3)

        self.max_linear = self.get_parameter('max_linear').value
        self.max_angular = self.get_parameter('max_angular').value
        self.max_steering_angle_deg = float(self.get_parameter('max_steering_angle_deg').value)
        self.max_steering_angle = math.radians(self.max_steering_angle_deg)
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.standstill_ref_speed = float(self.get_parameter('standstill_ref_speed').value)
        self.release_zeros = 0
        self.machine = os.environ.get('MACHINE_TYPE', 'Ackermann')
        self.get_logger().info(f'Joystick Controller initialized for machine: {self.machine} (Max Steer: {self.max_steering_angle_deg}°)')
        self.joy_sub = self.create_subscription(Joy, '/ros_robot_controller/joy', self.joy_callback, 1)
        self.standard_joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 1)
        self.buzzer_pub = self.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 1)
        self.mecanum_pub = self.create_publisher(Twist, '/controller/cmd_vel_local', 1)

        self.last_axes = dict(zip(AXES_MAP, [0.0, ] * len(AXES_MAP)))
        self.last_buttons = dict(zip(BUTTON_MAP, [0.0, ] * len(BUTTON_MAP)))
        self.mode = 0
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')
        
    def get_node_state(self, request, response):
        response.success = True
        return response

    def axes_callback(self, axes):
        """Map sticks to a standard Twist (linear.x m/s, angular.z yaw rate rad/s)."""
        twist = Twist()
        lx = axes.get('lx', 0.0)
        ly = axes.get('ly', 0.0)
        rx = axes.get('rx', 0.0)

        if abs(lx) < self.min_value:
            lx = 0.0
        if abs(ly) < self.min_value:
            ly = 0.0
        if abs(rx) < self.min_value:
            rx = 0.0

        if 'Mecanum' in self.machine or 'Differential' in self.machine:
            twist.linear.y = val_map(lx, -1, 1, -self.max_linear, self.max_linear)
            twist.linear.x = val_map(ly, -1, 1, -self.max_linear, self.max_linear)
            twist.angular.z = val_map(rx, -1, 1, -self.max_angular, self.max_angular)
        elif 'Acker' in self.machine:
            # Stick sets a steering angle; convert to the yaw rate that steering angle
            # produces at the commanded speed (bicycle model). When stopped, send the yaw
            # rate for the reference speed so the drive node can pre-position the wheels.
            v = val_map(ly, -1, 1, -self.max_linear, self.max_linear)
            steer_input = rx if abs(rx) > 0.05 else lx
            steer = val_map(steer_input, -1, 1, -self.max_steering_angle, self.max_steering_angle)
            twist.linear.x = v
            ref = v if abs(v) > 1e-6 else self.standstill_ref_speed
            twist.angular.z = ref * math.tan(steer) / self.wheelbase

        moving = abs(twist.linear.x) > 1e-6 or abs(twist.linear.y) > 1e-6 or abs(twist.angular.z) > 1e-6
        if moving:
            # Publish on every joy message while deflected: the drive node stops the
            # motors if commands go quiet for 0.5 s, so a lost controller stops the robot.
            self.release_zeros = 3
            self.mecanum_pub.publish(twist)
        elif self.release_zeros > 0:
            self.release_zeros -= 1
            self.mecanum_pub.publish(twist)

    def select_callback(self, new_state):
        pass

    def l1_callback(self, new_state):
        pass

    def l2_callback(self, new_state):
        pass

    def r1_callback(self, new_state):
        pass

    def r2_callback(self, new_state):
        pass

    def square_callback(self, new_state):
        pass

    def cross_callback(self, new_state):
        pass

    def circle_callback(self, new_state):
        pass

    def triangle_callback(self, new_state):
        pass

    def start_callback(self, new_state):
        if new_state == ButtonState.Pressed:
            msg = BuzzerState()
            msg.freq = 2500
            msg.on_time = 0.05
            msg.off_time = 0.01
            msg.repeat = 1
            self.buzzer_pub.publish(msg)

    def hat_xl_callback(self, new_state):
        pass

    def hat_xr_callback(self, new_state):
        pass

    def hat_yd_callback(self, new_state):
        pass

    def hat_yu_callback(self, new_state):
        pass

    def joy_callback(self, joy_msg):
        # Extract axes safely
        axes = {}
        for idx, name in enumerate(AXES_MAP):
            if idx < len(joy_msg.axes):
                axes[name] = joy_msg.axes[idx]
            else:
                axes[name] = 0.0

        # Fallback for standard Linux 4-axis joystick layout (lx=0, ly=1, rx=3/2, ry=4/3)
        if len(joy_msg.axes) >= 4 and abs(axes.get('rx', 0.0)) < 0.01 and len(joy_msg.axes) > 3:
            if abs(joy_msg.axes[3]) > 0.05:
                axes['rx'] = joy_msg.axes[3]
            elif len(joy_msg.axes) > 2 and abs(joy_msg.axes[2]) > 0.05:
                axes['rx'] = joy_msg.axes[2]

        hat_x = axes.get('hat_x', 0.0)
        hat_y = axes.get('hat_y', 0.0)
        hat_xl, hat_xr = (1 if hat_x > 0.5 else 0), (1 if hat_x < -0.5 else 0)
        hat_yu, hat_yd = (1 if hat_y > 0.5 else 0), (1 if hat_y < -0.5 else 0)

        buttons = list(joy_msg.buttons)
        buttons.extend([hat_xl, hat_xr, hat_yu, hat_yd, 0])
        btn_dict = {}
        for idx, name in enumerate(BUTTON_MAP):
            if name and idx < len(buttons):
                btn_dict[name] = buttons[idx]

        try:
            self.axes_callback(axes)
        except Exception as e:
            self.get_logger().error(str(e))

        for key, value in btn_dict.items():
            last_val = self.last_buttons.get(key, 0)
            if value != last_val:
                new_state = ButtonState.Pressed if value > 0 else ButtonState.Released
            else:
                new_state = ButtonState.Holding if value > 0 else ButtonState.Normal
            callback = f"{key}_callback"
            if new_state != ButtonState.Normal and hasattr(self, callback):
                try:
                    getattr(self, callback)(new_state)
                except Exception as e:
                    self.get_logger().error(str(e))

        self.last_buttons = btn_dict
        self.last_axes = axes

def main():
    node = JoystickController('joystick_control')
    rclpy.spin(node)  

if __name__ == "__main__":
    main()


