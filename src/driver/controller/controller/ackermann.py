#!/usr/bin/python3
# coding=utf8
# Ackermann wheel chassis kinematic (阿克曼底盘运动学)
#
# Standard ROS convention: linear_speed in m/s, angular_speed = body yaw rate in rad/s.
# (An earlier fork redefined angular_speed as the steering angle; that broke odometry,
# made the inner rear wheel counter-rotate at low speed, and was incompatible with Nav2.)
import math
from ros_robot_controller_msgs.msg import MotorState, MotorsState


# At standstill an Ackermann chassis cannot turn, but the steering can still be
# pre-positioned. A command with zero speed and a non-zero yaw rate is read as
# "steer as if driving at STANDSTILL_REF_SPEED" (no motion, no yaw). The joystick
# node uses the same reference speed (its `standstill_ref_speed` parameter).
STANDSTILL_REF_SPEED = 0.3


def steering_for(linear_speed, yaw_rate, wheelbase, max_steer,
                 standstill_ref_speed=STANDSTILL_REF_SPEED):
    """Bicycle model: steering angle for a yaw rate at a speed, clamped to max_steer.

    Returns (steering_angle_rad, achieved_yaw_rate). At zero speed the robot cannot
    turn, so the achieved yaw rate is 0; the steering angle is the one the yaw rate
    would need at standstill_ref_speed (0 disables pre-positioning). Pure function.
    """
    if abs(yaw_rate) < 1e-8:
        return 0.0, 0.0
    if abs(linear_speed) < 1e-8:
        if standstill_ref_speed <= 0:
            return 0.0, 0.0
        steer = math.atan(wheelbase * yaw_rate / standstill_ref_speed)
        return max(-max_steer, min(max_steer, steer)), 0.0
    steer = math.atan(wheelbase * yaw_rate / linear_speed)
    steer = max(-max_steer, min(max_steer, steer))
    return steer, linear_speed * math.tan(steer) / wheelbase


class AckermannChassis:
    def __init__(self, wheelbase=0.17706, track_width=0.17165, wheel_diameter=0.085,
                 max_steering_angle_deg=45.0, min_pwm=950, max_pwm=2050,
                 standstill_ref_speed=STANDSTILL_REF_SPEED):
        self.standstill_ref_speed = standstill_ref_speed
        self.wheelbase = wheelbase
        self.track_width = track_width
        self.wheel_diameter = wheel_diameter
        self.max_steering_angle_deg = max_steering_angle_deg
        self.max_steering_angle = math.radians(max_steering_angle_deg)
        self.min_pwm = min_pwm
        self.max_pwm = max_pwm

    def speed_covert(self, speed):
        """Convert m/s to wheel revolutions per second."""
        return speed / (math.pi * self.wheel_diameter)

    def steering_to_pwm(self, steering_angle):
        raw = 1500 + 2000 * math.degrees(-steering_angle) / 180
        return max(self.min_pwm, min(self.max_pwm, int(raw)))

    def set_velocity(self, linear_speed, angular_speed, reset_servo=True):
        """Returns (servo_pwm, MotorsState, achieved_yaw_rate).

        Stopped with a yaw rate: the servo steers (pre-positioning), motors stay at 0.
        Stopped with no yaw rate: the servo centres.
        """
        steer, yaw_rate = steering_for(linear_speed, angular_speed, self.wheelbase,
                                       self.max_steering_angle, self.standstill_ref_speed)
        servo_pwm = self.steering_to_pwm(steer)
        data = []
        if abs(linear_speed) >= 1e-8:
            # Rear-axle electronic differential from the yaw rate actually achieved.
            vr = linear_speed + yaw_rate * self.track_width / 2
            vl = linear_speed - yaw_rate * self.track_width / 2
            v_s = [self.speed_covert(v) for v in [0, vl, 0, -vr]]
        else:
            v_s = [0.0, 0.0, 0.0, 0.0]
        for i, v in enumerate(v_s):
            m = MotorState()
            m.id = i + 1
            m.rps = float(v)
            data.append(m)
        msg = MotorsState()
        msg.data = data
        return servo_pwm, msg, yaw_rate
