#!/usr/bin/python3
# coding=utf8
# Ackermann wheel chassis kinematic (阿克曼底盘运动学)
import math
from ros_robot_controller_msgs.msg import MotorState, MotorsState

class AckermannChassis:
    def __init__(self, wheelbase=0.17706, track_width=0.17165, wheel_diameter=0.085, max_steering_angle_deg=48.0, min_pwm=950, max_pwm=2050):
        self.wheelbase = wheelbase
        self.track_width = track_width
        self.wheel_diameter = wheel_diameter
        self.max_steering_angle_deg = max_steering_angle_deg
        self.max_steering_angle = math.radians(max_steering_angle_deg)
        self.min_pwm = min_pwm
        self.max_pwm = max_pwm

    def speed_covert(self, speed):
        """
        covert speed m/s to rps/s
        :param speed:
        :return:
        """
        return speed / (math.pi * self.wheel_diameter)

    def set_velocity(self, linear_speed, angular_speed, reset_servo=True):
        servo_angle = 1500
        data = []
        if abs(angular_speed) >= 1e-8:
            steering_angle = angular_speed
            if steering_angle > self.max_steering_angle:
                steering_angle = self.max_steering_angle
            elif steering_angle < -self.max_steering_angle:
                steering_angle = -self.max_steering_angle
            raw_servo = 1500 + 2000 * math.degrees(-steering_angle) / 180
            servo_angle = max(self.min_pwm, min(self.max_pwm, int(raw_servo)))

        if abs(linear_speed) >= 1e-8:
            vr = linear_speed + angular_speed * self.track_width / 2
            vl = linear_speed - angular_speed * self.track_width / 2
            v_s = [self.speed_covert(v) for v in [0, vl, 0, -vr]]
            for i in range(len(v_s)):
                msg = MotorState()
                msg.id = i + 1
                msg.rps = float(v_s[i])
                data.append(msg)
            msg = MotorsState()
            msg.data = data
            return servo_angle, msg
        else:
            for i in range(4):
                msg = MotorState()
                msg.id = i + 1
                msg.rps = 0.0
                data.append(msg)
            msg = MotorsState()
            msg.data = data
            return servo_angle, msg


