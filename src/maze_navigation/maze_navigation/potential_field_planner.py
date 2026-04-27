#!/usr/bin/env python3

import math
import numpy as np
import rclpy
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
        self.declare_parameter("k_att", 15.0)
        self.declare_parameter("k_rep", 2.0)     # Increased to push away from walls more firmly
        self.declare_parameter("d_obs", 1.0)     # STRICT 1.0m Influence Radius
        self.declare_parameter("max_linear_vel", 0.5) 
        self.declare_parameter("max_angular_vel", 2.5) 
        self.declare_parameter("gap_bias_weight", 1.5) # Weight for choosing the farthest path

        # Get parameters
        self.goal_x = self.get_parameter("goal_x").value
        self.goal_y = self.get_parameter("goal_y").value
        self.k_att = self.get_parameter("k_att").value
        self.k_rep = self.get_parameter("k_rep").value
        self.d_obs = self.get_parameter("d_obs").value
        self.max_linear_vel = self.get_parameter("max_linear_vel").value
        self.max_angular_vel = self.get_parameter("max_angular_vel").value
        self.gap_weight = self.get_parameter("gap_bias_weight").value

        # State variables
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.scan_data = None
        self.scan_angles = None
        self.timer_tick = 0

        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.scan_sub = self.create_subscription(LaserScan, "scan", self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/ground_truth_pose', self.odom_callback, 10)

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f"Farthest-Path Planner Active. Target: ({self.goal_x}, {self.goal_y})")

    def euler_from_quaternion(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_yaw = self.euler_from_quaternion(msg.pose.pose.orientation)

    def scan_callback(self, msg):
        temp_scan = np.array(msg.ranges)
        # Filtering noise and invalid data
        temp_scan[temp_scan < 0.15] = 10.0
        temp_scan[np.isinf(temp_scan)] = 10.0
        temp_scan[np.isnan(temp_scan)] = 10.0
        self.scan_data = temp_scan
        if self.scan_angles is None:
            self.scan_angles = np.linspace(msg.angle_min, msg.angle_max, len(msg.ranges))

    def control_loop(self):
        if self.scan_data is None:
            return

        # 1. Attractive Force (Goal)
        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        dist_to_goal = math.sqrt(dx**2 + dy**2)

        if dist_to_goal < 0.3:
            self.get_logger().info("GOAL REACHED")
            self.cmd_vel_pub.publish(Twist())
            return

        f_att_x = self.k_att * (dx / max(dist_to_goal, 1.0))
        f_att_y = self.k_att * (dy / max(dist_to_goal, 1.0))

        # 2. Farthest Distance Gap Bias
        # Find the index of the maximum distance in the current scan
        max_dist_idx = np.argmax(self.scan_data)
        gap_angle = self.current_yaw + self.scan_angles[max_dist_idx]
        
        f_gap_x = self.gap_weight * math.cos(gap_angle)
        f_gap_y = self.gap_weight * math.sin(gap_angle)

        # 3. Repulsive Force (Only if < 1.0m)
        f_rep_x = 0.0
        f_rep_y = 0.0
        for i in range(len(self.scan_data)):
            d_i = self.scan_data[i]
            if d_i < self.d_obs: # This is the 1.0m cutoff
                rep_mag = self.k_rep * (1.0/d_i - 1.0/self.d_obs) * (1.0/d_i**2)
                angle = self.current_yaw + self.scan_angles[i]
                f_rep_x -= rep_mag * math.cos(angle)
                f_rep_y -= rep_mag * math.sin(angle)

        # 4. Total Force + Quantization
        # Combined goal attraction, wall repulsion, and gap preference
        f_total_x = f_att_x + f_rep_x + f_gap_x
        f_total_y = f_att_y + f_rep_y + f_gap_y
        
        smooth_target = math.atan2(f_total_y, f_total_x)
        target_yaw = round(smooth_target / (math.pi / 2)) * (math.pi / 2)
        
        yaw_error = target_yaw - self.current_yaw
        yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))

        # 5. Velocity Control with Hysteresis
        msg = Twist()
        
        # Deadband increased to 0.25 rad (~14°) to prevent zig-zag jitter
        if abs(yaw_error) > 0.25:
            msg.linear.x = 0.0
            msg.angular.z = max(min(4.0 * yaw_error, self.max_angular_vel), -self.max_angular_vel)
        else:
            # Move forward but keep a small angular correction to stay on the line
            msg.linear.x = self.max_linear_vel
            msg.angular.z = 1.5 * yaw_error 

        self.cmd_vel_pub.publish(msg)

        if self.timer_tick % 10 == 0:
            self.get_logger().info(f"POS:({self.current_x:.2f},{self.current_y:.2f}) | GAP_DEG:{math.degrees(self.scan_angles[max_dist_idx]):.1f}")
        self.timer_tick += 1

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
