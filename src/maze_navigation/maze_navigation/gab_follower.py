#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

class MazeEscapePlanner(Node):
    def __init__(self):
        super().__init__("maze_escape_planner")

        # --- TUNED PARAMETERS ---
        self.declare_parameter("goal_x", 9.0)
        self.declare_parameter("goal_y", 9.0)
        self.k_att = 3.0
        self.k_rep = 18.0   # Very high to push away from those corners
        self.d_obs = 0.7
        
        self.goal_x = self.get_parameter("goal_x").value
        self.goal_y = self.get_parameter("goal_y").value
        
        # State & Stuck Detection
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.last_x, self.last_y = 0.0, 0.0
        self.stuck_timer = 0
        self.is_escaping = False
        self.scan_data = None
        self.scan_angles = None

        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.odom_sub = self.create_subscription(Odometry, '/ground_truth_pose', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, "scan", self.scan_callback, 10)

        self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f"Maze Planner Active. Stuck-Detection Enabled.")

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.current_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def scan_callback(self, msg):
        self.scan_data = np.array(msg.ranges)
        self.scan_data[np.isinf(self.scan_data)] = 10.0
        if self.scan_angles is None:
            self.scan_angles = np.linspace(msg.angle_min, msg.angle_max, len(msg.ranges))

    def control_loop(self):
        if self.scan_data is None: return

        dist_to_goal = math.sqrt((self.goal_x - self.current_x)**2 + (self.goal_y - self.current_y)**2)
        if dist_to_goal < 0.3:
            self.get_logger().info("GOAL REACHED")
            self.cmd_vel_pub.publish(Twist())
            return

        # --- STUCK DETECTION ---
        movement = math.sqrt((self.current_x - self.last_x)**2 + (self.current_y - self.last_y)**2)
        if movement < 0.01:
            self.stuck_timer += 1
        else:
            self.stuck_timer = 0
            self.is_escaping = False

        self.last_x, self.last_y = self.current_x, self.current_y

        # --- FORCE CALCULATION ---
        if self.stuck_timer > 20: # If stuck for 2 seconds
            if not self.is_escaping:
                self.get_logger().warn("STUCK IN CORNER! Initiating Wall-Slide...")
                self.is_escaping = True
            
            # ESCAPE FORCE: Perpendicular to the goal to "slide" along the wall
            dx = self.goal_x - self.current_x
            dy = self.goal_y - self.current_y
            f_tx, f_ty = -dy, dx # Rotate force by 90 degrees
        else:
            # NORMAL APF
            dx = self.goal_x - self.current_x
            dy = self.goal_y - self.current_y
            f_att_x = self.k_att * (dx / dist_to_goal)
            f_att_y = self.k_att * (dy / dist_to_goal)

            f_rep_x, f_rep_y = 0.0, 0.0
            mask = self.scan_data < self.d_obs
            for d, angle in zip(self.scan_data[mask], self.scan_angles[mask]):
                mag = self.k_rep * (1.0/d - 1.0/self.d_obs) * (1.0/d**2)
                f_rep_x -= mag * math.cos(self.current_yaw + angle)
                f_rep_y -= mag * math.sin(self.current_yaw + angle)
            
            f_tx, f_ty = f_att_x + f_rep_x, f_att_y + f_rep_y

        # --- EXECUTION ---
        target_yaw = math.atan2(f_ty, f_tx)
        yaw_err = math.atan2(math.sin(target_yaw - self.current_yaw), math.cos(target_yaw - self.current_yaw))

        msg = Twist()
        if abs(yaw_err) > 0.4:
            msg.angular.z = np.clip(3.0 * yaw_err, -2.5, 2.5)
        else:
            msg.linear.x = 0.3
            msg.angular.z = 1.0 * yaw_err
        self.cmd_vel_pub.publish(msg)

def main():
    rclpy.init()
    node = MazeEscapePlanner()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
