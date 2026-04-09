#!/usr/bin/env python3

import math

import numpy as np
import rclpy

# Using Twist for standard compatibility; swap to TwistStamped if your Gazebo environment specifically requires it.
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class PotentialFieldPlanner(Node):
    def __init__(self):
        super().__init__("potential_field_planner")

        # Declare parameters
        self.declare_parameter("goal_x", 9.0)
        self.declare_parameter("goal_y", 9.0)
        self.declare_parameter("k_att", 5.0)  # Attractive gain
        self.declare_parameter("k_rep", 2.0)  # Repulsive gain (Adjusted for stability)
        self.declare_parameter("d_obs", 1.5)  # Distance of influence (meters)
        self.declare_parameter("max_linear_vel", 0.22)
        self.declare_parameter("max_angular_vel", 1.0)

        # Get parameters
        self.goal_x = self.get_parameter("goal_x").value
        self.goal_y = self.get_parameter("goal_y").value
        self.k_att = self.get_parameter("k_att").value
        self.k_rep = self.get_parameter("k_rep").value
        self.d_obs = self.get_parameter("d_obs").value
        self.max_linear_vel = self.get_parameter("max_linear_vel").value
        self.max_angular_vel = self.get_parameter("max_angular_vel").value

        # State variables
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.scan_data = None
        self.scan_angles = None
        self.timer_tick = 0  # Initialize the counter

        # TODO: Initialize Publishers and Subscribers
        # EXPLANATION: Initialized the cmd_vel publisher to move the robot,
        # and subscribed to /odom for position and /scan for obstacle detection.
        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.odom_sub = self.create_subscription(
            Odometry, "odom", self.odom_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, "scan", self.scan_callback, 10
        )

        # Control loop timer (10 Hz)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            f"Planner initialized. Navigating to Goal: ({self.goal_x}, {self.goal_y})"
        )

    def euler_from_quaternion(self, q):
        """Convert quaternion to euler yaw angle"""
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)

    def scan_callback(self, msg):
        # Convert tuple to numpy array for easier math
        temp_scan = np.array(msg.ranges)
        # Ignore anything too close (robot's own body) or too far
        temp_scan[temp_scan < 0.2] = 10.0
        # TODO: Handle invalid LiDAR readings (inf, nan, 0.0)
        # EXPLANATION: Used np.isinf and np.isnan to find bad values and replaced them
        # with a distance beyond the 'd_obs' range (e.g., 10m) so they don't trigger forces.
        temp_scan[np.isinf(temp_scan)] = 10.0
        temp_scan[np.isnan(temp_scan)] = 10.0
        temp_scan[temp_scan <= 0.0] = 10.0
        self.scan_data = temp_scan

        if self.scan_angles is None:
            # Generate the angle for each beam relative to the robot's heading
            self.scan_angles = np.linspace(
                msg.angle_min, msg.angle_max, len(msg.ranges)
            )

    def control_loop(self):
        """
        Main control loop executed at 10Hz.
        TODO: Implement the Potential Field Algorithm here.
        EXPLANATION: Calculated the Euclidean distance and components for the goal (Attractive).
        Calculated the vector sum of all obstacles within d_obs (Repulsive).
        Combined them to find a target heading and clamped velocities for safety.
        """
        if self.scan_data is None:
            return

        # 1. Calculate Attractive Force (Pull towards goal)
        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        dist_to_goal = math.sqrt(dx**2 + dy**2)

        # Simple stop condition
        if dist_to_goal < 0.2:
            self.get_logger().info("Goal Reached!")
            self.cmd_vel_pub.publish(Twist())  # Stop
            return

        f_att_x = self.k_att * dx
        f_att_y = self.k_att * dy

        # 2. Calculate Repulsive Force (Push away from obstacles)
        f_rep_x = 0.0
        f_rep_y = 0.0

        for i in range(len(self.scan_data)):
            d_i = self.scan_data[i]
            if d_i < self.d_obs:
                # Calculate magnitude of repulsion
                # Gain * (1/dist - 1/threshold) * (1/dist^2)
                rep_mag = self.k_rep * (1.0 / d_i - 1.0 / self.d_obs) * (1.0 / d_i**2)

                # Angle of the specific laser beam in the Global frame
                angle = self.current_yaw + self.scan_angles[i]

                # Repulsion points AWAY from the obstacle
                f_rep_x -= rep_mag * math.cos(angle)
                f_rep_y -= rep_mag * math.sin(angle)

        # 3. Calculate Total Force and Desired Heading
        f_total_x = f_att_x + f_rep_x
        f_total_y = f_att_y + f_rep_y

        if self.timer_tick % 10 == 0:  # Log once per second
            self.get_logger().info(
                f"Pos: ({self.current_x:.2f}, {self.current_y:.2f}) | Att: ({f_att_x:.2f}, {f_att_y:.2f}) | Rep: ({f_rep_x:.2f}, {f_rep_y:.2f})"
            )
        target_yaw = math.atan2(f_total_y, f_total_x)
        yaw_error = target_yaw - self.current_yaw

        # Normalize angle error to [-pi, pi]
        yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))

        # 4. Convert to Velocity Commands and Publish
        # In control_loop, change the velocity logic to this:
        msg = Twist()
        # Slow down as we turn, but don't stop completely
        speed_scaler = max(0.0, 1.0 - abs(yaw_error) / math.pi) 
        msg.linear.x = min(self.max_linear_vel, 0.5 * dist_to_goal) * speed_scaler
        msg.angular.z = max(min(2.5 * yaw_error, self.max_angular_vel), -self.max_angular_vel)

        # Only move forward if we are somewhat facing the target to avoid erratic circling
        if abs(yaw_error) < 0.5:
            msg.linear.x = min(self.max_linear_vel, 0.5 * dist_to_goal)
        else:
            msg.linear.x = 0.0

        msg.angular.z = max(
            min(2.0 * yaw_error, self.max_angular_vel), -self.max_angular_vel
        )

        self.cmd_vel_pub.publish(msg)
        self.timer_tick += 1  # Increment the counter every loop


def main(args=None):
    rclpy.init(args=args)
    planner = PotentialFieldPlanner()
    try:
        rclpy.spin(planner)
    except KeyboardInterrupt:
        pass
    finally:
        planner.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
