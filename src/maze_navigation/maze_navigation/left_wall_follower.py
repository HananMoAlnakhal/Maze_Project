#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import math
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

class WallFollowerGoalStopper(Node):
    def __init__(self):
        super().__init__('left_wall_follower')
        
        # --- TARGET CONFIGURATION ---
        self.goal_x = 9.0
        self.goal_y = 9.0
        self.goal_tolerance = 0.4  # Stop within 40cm of (9,9)

        # Publishers and Subscribers
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.callback_laser, 10)
        
        # Using Ground Truth for actual coordinates as per your setup
        self.odom_sub = self.create_subscription(Odometry, '/ground_truth_pose', self.callback_odom, 10)
        
        # Internal State
        self.state_ = 0
        self.section = {'front': 10.0, 'left': 10.0, 'right': 10.0}
        self.current_pose = None  # Will hold (x, y)
        self.goal_reached = False

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info(f"Planner Active. Monitoring distance to ({self.goal_x}, {self.goal_y})")

    def callback_odom(self, msg):
        # Extract actual world coordinates from ground truth
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.current_pose = (x, y)

    def callback_laser(self, msg):
        ranges = np.array(msg.ranges)
        ranges[np.isinf(ranges)] = 10.0
        ranges[np.isnan(ranges)] = 10.0

        n = len(ranges)
        # Slicing for a Left Wall Follower
        self.section = {
            'front': min(min(ranges[:n//10]), min(ranges[-n//10:])),
            'left':  min(ranges[n//8:n//3]),
            'right': min(ranges[2*n//3:7*n//8]),
        }

    def control_loop(self):
        # 1. Check if we have Ground Truth data yet
        if self.current_pose is None or self.section is None:
            return

        # 2. Distance Calculation to Goal
        dist_to_goal = math.hypot(self.goal_x - self.current_pose[0], 
                                  self.goal_y - self.current_pose[1])

        # 3. Goal Check (Highest Priority)
        if dist_to_goal <= self.goal_tolerance:
            if not self.goal_reached:
                self.get_logger().info(f"SUCCESS: Goal Reached at ({self.current_pose[0]:.2f}, {self.current_pose[1]:.2f})")
                self.goal_reached = True
            
            # Send zero velocity to stop the robot
            self.pub.publish(Twist())
            return

        # 4. Standard Wall Follower Logic (Only runs if goal not reached)
        self.bug_action()
        self.execute_movement()

    def bug_action(self):
        b = 0.8  # Max threshold to find wall
        a = 0.5  # Min threshold to trigger turn
        
        if self.section['front'] < a:
            self.state_ = 1 # Turn Right
        elif self.section['left'] > b:
            self.state_ = 0 # Find Wall
        else:
            self.state_ = 2 # Follow Wall

    def execute_movement(self):
        vel = Twist()
        if self.state_ == 0:   # Find Wall
            vel.linear.x = 0.25
            vel.angular.z = 0.1 
        elif self.state_ == 1: # Turn Right (Pivot away from front wall)
            vel.linear.x = 0.0
            vel.angular.z = -0.8
        elif self.state_ == 2: # Follow Wall (P-Controller)
            vel.linear.x = 0.3
            error = 0.45 - self.section['left']
            vel.angular.z = -1.8 * error 
            
        self.pub.publish(vel)

def main(args=None):
    rclpy.init(args=args)
    node = WallFollowerGoalStopper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Emergency stop on shutdown
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
