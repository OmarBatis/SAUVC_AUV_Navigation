#!/usr/bin/env python3
"""
AUV 6-DOF Velocity Ramping Controller
=====================================
Filters the incoming cmd_vel (Twist) using a linear ramp filter
to mimic hydrodynamic inertia and drag. The ramped Twist is then
published to /cmd_vel_ramped for consumption by the Gazebo 
VelocityControl plugin.

Also provides:
  - Ground truth TF (world -> base_link)
  - Depth sensor simulation
  - Surface depth limiting (z=0.0)
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
import tf2_ros
import numpy as np
import math

class AUV6DOFController(Node):
    def __init__(self):
        super().__init__('auv_6dof_controller')

        # ── Parameters ──
        self.declare_parameter('control_rate', 50.0)
        
        # Slower ramping (0.25 m/s² = 4s buildup to 1.0 m/s)
        self.declare_parameter('max_accel', 0.25)
        self.declare_parameter('max_ang_accel', 0.5)

        # ── Read parameters ──
        rate = self.get_parameter('control_rate').value
        self.dt = 1.0 / rate
        self.max_accel = self.get_parameter('max_accel').value
        self.max_ang_accel = self.get_parameter('max_ang_accel').value

        # ── State ──
        self.desired_twist = Twist()
        self.ramped_twist = Twist()
        self.last_loop_time = self.get_clock().now()
        self.odom_ok = False
        self.current_z = -1.0  # Initial depth assumption
        self.target_depth = 0.0
        self.use_depth_pid = False
        self.bob_time = 0.0    # Accumulator for water bobbing oscillation

        # ── ROS interfaces ──
        self.create_subscription(Twist, 'cmd_vel', self._cmd_cb, 10)
        self.create_subscription(Odometry, 'ground_truth', self._odom_cb, 10)
        self.create_subscription(Float64, 'cmd_depth', self._depth_cmd_cb, 10)
        
        self.ramped_vel_pub = self.create_publisher(Twist, '/cmd_vel_ramped', 10)
        self.depth_pub = self.create_publisher(Float64, '/depth_sensor', 10)

        # TF Broadcaster for ground truth
        self.tf_br = tf2_ros.TransformBroadcaster(self)

        # Control loop
        self.timer = self.create_timer(self.dt, self._loop)

        self.get_logger().info('AUV Velocity Ramping Node Started')

    # ────────────── callbacks ──────────────

    def _cmd_cb(self, msg):
        self.desired_twist = msg
        # If manual vertical command is given, override PID and eventually update target
        if abs(msg.linear.z) > 0.01:
            self.use_depth_pid = False

    def _depth_cmd_cb(self, msg):
        if abs(self.target_depth - msg.data) > 0.01 or not self.use_depth_pid:
            self.get_logger().info(f'New target depth set: {msg.data:.2f}m', throttle_duration_sec=2.0)
        self.target_depth = msg.data
        self.use_depth_pid = True

    def _odom_cb(self, msg):
        self.current_z = msg.pose.pose.position.z
        
        # Simulate positive depth (-Z for negative underwater coordinates)
        depth_msg = Float64()
        depth_msg.data = abs(self.current_z) + np.random.normal(0.0, 0.02)
        self.depth_pub.publish(depth_msg)

        # Broadcast Ground Truth TF (world -> base_link)
        gt_tf = TransformStamped()
        gt_tf.header.stamp = self.get_clock().now().to_msg()
        gt_tf.header.frame_id = 'world'
        gt_tf.child_frame_id = 'base_link'
        gt_tf.transform.translation.x = msg.pose.pose.position.x
        gt_tf.transform.translation.y = msg.pose.pose.position.y
        gt_tf.transform.translation.z = msg.pose.pose.position.z
        gt_tf.transform.rotation = msg.pose.pose.orientation
        self.tf_br.sendTransform(gt_tf)
        
        self.odom_ok = True

    # ────────────── control loop ──────────────

    def _loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_loop_time).nanoseconds / 1e9
        self.last_loop_time = now

        # Wait for valid odometry before any logic
        if not self.odom_ok:
            return

        if dt > 0.5:
            return

        # ───── 1) Movement Logic ─────
        target_vx = self.desired_twist.linear.x
        target_vy = self.desired_twist.linear.y
        target_vz = self.desired_twist.linear.z

        # ───── 2) Depth Control (Constant Velocity) ─────
        if self.use_depth_pid:
            target_z = -self.target_depth
            error = target_z - self.current_z
            
            # Constant speed from teleop: 0.2 m/s
            speed = 0.2
            
            if abs(error) < 0.05:  # Tolerance: 5cm
                pid_vz = 0.0
            else:
                pid_vz = speed if error > 0 else -speed
            
            # Use constant velocity command if no manual command is active
            if abs(target_vz) < 0.01:
                target_vz = pid_vz
        else:
            # If no manual command and no target set, maintain current depth
            if abs(target_vz) < 0.01:
                self.target_depth = abs(self.current_z)
                self.use_depth_pid = True
        
        # Diagnostics
        if abs(target_vz) > 0.05:
            self.get_logger().info(
                f"Z={self.current_z:.3f} (Rel to spawn) TargetVZ={target_vz:.3f}",
                throttle_duration_sec=1.0)
        
        # Surface limit: prevent rising above water (z=0.0)
        if self.current_z > -0.05 and target_vz > 0.0:
            target_vz = 0.0
            if self.current_z > 0.0:
                target_vz = -0.05  # slow submerge
        
        # ─── 2) 6-DOF Ramping ───
        # Linear Ramping
        self.ramped_twist.linear.x = self._ramp(target_vx, self.ramped_twist.linear.x, self.max_accel, dt)
        self.ramped_twist.linear.y = self._ramp(target_vy, self.ramped_twist.linear.y, self.max_accel, dt)
        self.ramped_twist.linear.z = self._ramp(target_vz, self.ramped_twist.linear.z, self.max_accel, dt)

        # Angular Ramping
        self.ramped_twist.angular.x = self._ramp(self.desired_twist.angular.x, self.ramped_twist.angular.x, self.max_ang_accel, dt)
        self.ramped_twist.angular.y = self._ramp(self.desired_twist.angular.y, self.ramped_twist.angular.y, self.max_ang_accel, dt)
        self.ramped_twist.angular.z = self._ramp(self.desired_twist.angular.z, self.ramped_twist.angular.z, self.max_ang_accel, dt)

        # ─── 3) Water Bobbing Noise ───
        # Two overlapping sine waves for a natural-looking oscillation
        self.bob_time += dt
        bob = 0.003 * math.sin(1.2 * self.bob_time) + 0.002 * math.sin(2.7 * self.bob_time)
        self.ramped_twist.linear.z += bob

        # Publish the ramped command
        self.ramped_vel_pub.publish(self.ramped_twist)

    def _ramp(self, target, current, max_delta, dt):
        diff = target - current
        step = max_delta * dt
        if abs(diff) > step:
            return current + np.sign(diff) * step
        return target

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(AUV6DOFController())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
