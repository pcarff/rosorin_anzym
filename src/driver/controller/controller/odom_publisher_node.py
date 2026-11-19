#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import math
import time
import rclpy
import signal
import threading
from rclpy.node import Node
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
import tf2_ros
from controller import ackermann, mecanum
from ros_robot_controller_msgs.msg import MotorsState, SetPWMServoState, PWMServoState
from geometry_msgs.msg import Pose2D, Pose, Twist, PoseWithCovarianceStamped, TransformStamped

ODOM_POSE_COVARIANCE = list(map(float, 
                        [1e-3, 0, 0, 0, 0, 0, 
                        0, 1e-3, 0, 0, 0, 0,
                        0, 0, 1e6, 0, 0, 0,
                        0, 0, 0, 1e6, 0, 0,
                        0, 0, 0, 0, 1e6, 0,
                        0, 0, 0, 0, 0, 1e3]))

ODOM_POSE_COVARIANCE_STOP = list(map(float, 
                            [1e-9, 0, 0, 0, 0, 0, 
                             0, 1e-3, 0, 0, 0, 0,
                             0, 0, 1e6, 0, 0, 0,
                             0, 0, 0, 1e6, 0, 0,
                             0, 0, 0, 0, 1e6, 0,
                             0, 0, 0, 0, 0, 1e-9]))

ODOM_TWIST_COVARIANCE = list(map(float, 
                        [1e-3, 0, 0, 0, 0, 0, 
                         0, 1e-3, 0, 0, 0, 0,
                         0, 0, 1e6, 0, 0, 0,
                         0, 0, 0, 1e6, 0, 0,
                         0, 0, 0, 0, 1e6, 0,
                         0, 0, 0, 0, 0, 1e3]))

ODOM_TWIST_COVARIANCE_STOP = list(map(float, 
                            [1e-9, 0, 0, 0, 0, 0, 
                              0, 1e-3, 0, 0, 0, 0,
                              0, 0, 1e6, 0, 0, 0,
                              0, 0, 0, 1e6, 0, 0,
                              0, 0, 0, 0, 1e6, 0,
                              0, 0, 0, 0, 0, 1e-9]))

def rpy2qua(roll, pitch, yaw):
    cy = math.cos(yaw*0.5)
    sy = math.sin(yaw*0.5)
    cp = math.cos(pitch*0.5)
    sp = math.sin(pitch*0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    
    q = Pose()
    q.orientation.w = cy * cp * cr + sy * sp * sr
    q.orientation.x = cy * cp * sr - sy * sp * cr
    q.orientation.y = sy * cp * sr + cy * sp * cr
    q.orientation.z = sy * cp * cr - cy * sp * sr
    return q.orientation

def qua2rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(2 * (w * y - x * z))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (z * z + y * y))
  
    return roll, pitch, yaw

class Controller(Node):
    
    def __init__(self, name):
        rclpy.init()
        super().__init__(name)

        self.x = 0.0
        self.y = 0.0
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        # Body yaw rate (rad/s) used for odometry integration. For Ackermann,
        # angular_z holds the steering angle, so this is derived from it.
        self.odom_yaw_rate = 0.0
        self.pose_yaw = 0
        self.last_time = None
        self.current_time = None
        signal.signal(signal.SIGINT, self.shutdown)


        # Declare parameters
        self.declare_parameter('pub_odom_topic', True)
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('linear_correction_factor', 1.00)
        self.declare_parameter('linear_correction_factor_tank', 0.52)
        self.declare_parameter('angular_correction_factor', 1.00)
        self.declare_parameter('machine_type', os.environ.get('MACHINE_TYPE', 'ROSOrin_Ackermann'))
        # When an EKF owns /odom and the odom->base TF, set publish_odom and pub_odom_tf
        # to false; odom_raw (commanded body velocity) is always published for the EKF.
        self.declare_parameter('publish_odom', True)
        # Stop the motors if /controller/cmd_vel goes quiet for this long (safety).
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('max_steering_angle_deg', 45.0)
        # Must match joystick_control's standstill_ref_speed (steering while stopped).
        self.declare_parameter('standstill_ref_speed', ackermann.STANDSTILL_REF_SPEED)

        self.pub_odom_topic = self.get_parameter('pub_odom_topic').value
        self.publish_odom = self.get_parameter('publish_odom').value
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        self.last_cmd_time = time.time()
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        
        #self.machine_type = os.environ.get('MACHINE_TYPE', 'ROSOrin_Mecanum')
        self.machine_type = self.get_parameter('machine_type').value
        self.ackermann = ackermann.AckermannChassis(
            wheelbase=0.17706, track_width=0.17165, wheel_diameter=0.085,
            max_steering_angle_deg=float(self.get_parameter('max_steering_angle_deg').value),
            standstill_ref_speed=float(self.get_parameter('standstill_ref_speed').value))
        self.mecanum = mecanum.MecanumChassis(wheelbase=0.17706, track_width=0.17165, wheel_diameter=0.08)


        if 'Tank' in self.machine_type:
            self.linear_factor = self.get_parameter('linear_correction_factor_tank').value
        else:
            self.linear_factor = self.get_parameter('linear_correction_factor').value
        self.angular_factor = self.get_parameter('angular_correction_factor').value

        self.clock = self.get_clock() 
        if self.pub_odom_topic:
            self.declare_parameter('pub_odom_tf', True)
            self.pub_odom_tf = self.get_parameter('pub_odom_tf').value
            self.odom_broadcaster = tf2_ros.TransformBroadcaster(self)
            
            self.odom = Odometry()
            self.odom.header.frame_id = self.odom_frame_id
            self.odom.child_frame_id = self.base_frame_id
            
            self.odom.pose.covariance = ODOM_POSE_COVARIANCE
            self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
            
            self.odom_pub = self.create_publisher(Odometry, '/odom', 1) if self.publish_odom else None
            self.odom_raw_pub = self.create_publisher(Odometry, 'odom_raw', 1)
            self.dt = 1.0/50.0

            threading.Thread(target=self.cal_odom_fun, daemon=True).start()
        self.get_logger().info('\033[1;32m%f %f\033[0m' % (self.linear_factor, self.angular_factor))
        self.motor_pub = self.create_publisher(MotorsState, '/ros_robot_controller/set_motor', 1)
        self.servo_state_pub = self.create_publisher(SetPWMServoState, '/ros_robot_controller/pwm_servo/set_state', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/set_pose', 1)
        self.create_subscription(Pose2D, '/set_odom', self.set_odom, 1)
        # The teleop gateway (teleop_mode_switcher) is the only command source; it
        # arbitrates joystick, GCS and autonomy (/cmd_vel) and owns the e-stop.
        self.create_subscription(Twist, '/controller/cmd_vel', self.cmd_vel_callback, 1)
        self.create_timer(0.1, self.cmd_watchdog)
        self.create_service(Trigger, 'controller/load_calibrate_param', self.load_calibrate_param)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def shutdown(self, signum, frame):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'shutdown')
        rclpy.shutdown()

    def load_calibrate_param(self, request, response):
        if self.machine_type == 'ROSOrin_Tank' or self.machine_type == 'ROSOrin_Tank_Pro':
            self.linear_factor = self.get_parameter('~linear_correction_factor_tank').value or 0.12
        else:
            self.linear_factor = self.get_parameter('~linear_correction_factor').value or 1.00
        self.angular_factor = self.get_parameter('~angular_correction_factor').value or 1.00
        self.get_logger().info('\033[1;32m%s\033[0m' % 'load_calibrate_param')

        response.success = True
        return response

    def set_odom(self, msg):
        self.odom = Odometry()
        self.odom.header.frame_id = self.odom_frame_id
        self.odom.child_frame_id = self.base_frame_id
        
        self.odom.pose.covariance = ODOM_POSE_COVARIANCE
        self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
        self.odom.pose.pose.position.x = msg.x
        self.odom.pose.pose.position.y = msg.y
        self.pose_yaw = msg.theta
        self.odom.pose.pose.orientation = rpy2qua(0, 0, self.pose_yaw)
        
        self.linear_x = 0
        self.linear_y = 0
        self.angular_z = 0
        self.odom_yaw_rate = 0.0

        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = self.odom_frame_id
        pose.header.stamp = self.clock.now().to_msg()
        pose.pose.pose = self.odom.pose.pose
        pose.pose.covariance = ODOM_POSE_COVARIANCE
        self.pose_pub.publish(pose)

    def cmd_watchdog(self):
        """Stop the motors if the command stream has gone quiet while moving."""
        if time.time() - self.last_cmd_time <= self.cmd_timeout:
            return
        if self.linear_x == 0 and self.linear_y == 0 and self.angular_z == 0:
            return
        self.get_logger().warn(
            f'No /controller/cmd_vel for {self.cmd_timeout}s while moving; stopping motors')
        self.apply_command(Twist())

    def cmd_vel_callback(self, msg):
        self.last_cmd_time = time.time()
        self.apply_command(msg)

    def apply_command(self, msg):
        """msg uses the standard convention: linear.x m/s, angular.z yaw rate rad/s."""
        if 'Acker' not in self.machine_type:
            if  'Mecanum' in self.machine_type:
                self.linear_x = msg.linear.x
                self.linear_y = msg.linear.y
                self.angular_z = msg.angular.z
            elif 'Differential' in self.machine_type:
                self.linear_x = msg.linear.x
                self.linear_y = 0.0
                self.angular_z = msg.angular.z
            self.odom_yaw_rate = self.angular_z
            speeds = self.mecanum.set_velocity(self.linear_x, self.linear_y, self.angular_z)
            self.motor_pub.publish(speeds)
        else:
            self.linear_x = msg.linear.x
            self.linear_y = 0.0
            self.angular_z = msg.angular.z
            # Odometry integrates the yaw rate the chassis can actually achieve
            # (steering is clamped; an Ackermann chassis cannot turn when stopped).
            servo_pwm, motors, achieved_yaw_rate = self.ackermann.set_velocity(
                self.linear_x, self.angular_z)
            self.odom_yaw_rate = achieved_yaw_rate
            self.motor_pub.publish(motors)
            servo_state = PWMServoState()
            servo_state.id = [1]
            servo_state.position = [int(servo_pwm)]
            data = SetPWMServoState()
            data.state = [servo_state]
            data.duration = 0.02
            self.servo_state_pub.publish(data)

    def cal_odom_fun(self):
        while True:
            self.current_time = time.time()
            if self.last_time is None:
                self.dt = 0.0
            else:
                self.dt = self.current_time - self.last_time

            self.odom.header.stamp = self.clock.now().to_msg()
            
            delta_x = self.linear_x * self.dt * math.cos(self.pose_yaw)
            delta_y = self.linear_x * self.dt * math.sin(self.pose_yaw)
            delta_yaw = self.odom_yaw_rate * self.dt

            self.x += delta_x
            self.y += delta_y
            self.pose_yaw += delta_yaw

            self.odom.pose.pose.position.x = self.linear_factor * self.x
            self.odom.pose.pose.position.y = self.linear_factor * self.y
            self.odom.pose.pose.orientation = rpy2qua(0.0, 0.0, self.pose_yaw)
            self.odom.twist.twist.linear.x = self.linear_factor * self.linear_x
            self.odom.twist.twist.linear.y = self.linear_factor * self.linear_y
            self.odom.twist.twist.angular.z = self.odom_yaw_rate

            if self.linear_x == 0 and self.linear_y == 0 and self.odom_yaw_rate == 0:
                self.odom.pose.covariance = ODOM_POSE_COVARIANCE_STOP
                self.odom.twist.covariance = ODOM_TWIST_COVARIANCE_STOP
            else:
                self.odom.pose.covariance = ODOM_POSE_COVARIANCE
                self.odom.twist.covariance = ODOM_TWIST_COVARIANCE

            if self.odom_pub is not None:
                self.odom_pub.publish(self.odom)
            self.odom_raw_pub.publish(self.odom)

            if self.pub_odom_tf:
                t = TransformStamped()
                t.header.stamp = self.odom.header.stamp
                t.header.frame_id = self.odom_frame_id
                t.child_frame_id = self.base_frame_id
                t.transform.translation.x = self.odom.pose.pose.position.x
                t.transform.translation.y = self.odom.pose.pose.position.y
                t.transform.translation.z = 0.0
                t.transform.rotation = self.odom.pose.pose.orientation
                self.odom_broadcaster.sendTransform(t)

            self.last_time = self.current_time
            time.sleep(0.02)


def main():
    node = Controller('odom_publisher')
    rclpy.spin(node)  
if __name__ == "__main__":
    main()

