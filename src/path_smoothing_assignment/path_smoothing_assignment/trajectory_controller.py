#!/usr/bin/env python3
"""
Trajectory Controller - Pure Pursuit with basic obstacle awareness
"""

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA
import math


class TrajectoryController(Node):
    def __init__(self):
        super().__init__('trajectory_controller')
        
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.target_pub = self.create_publisher(Marker, '/target_marker', 10)
        
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.path_sub = self.create_subscription(
            Path, '/trajectory', self.path_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        
        self.control_timer = self.create_timer(0.05, self.control_loop)
        
        self.current_pose = None
        self.trajectory = None
        self.scan_data = None
        
        self.declare_parameter('look_ahead_distance', 0.6)
        self.declare_parameter('max_linear_speed', 0.18)
        self.declare_parameter('max_angular_speed', 1.5)
        self.declare_parameter('goal_tolerance', 0.2)
        
        self.get_logger().info('Trajectory Controller initialized')

    def path_callback(self, msg: Path):
        self.trajectory = msg.poses
        self.get_logger().info(f'Received NEW path with {len(msg.poses)} points')

    def odom_callback(self, msg: Odometry):
        self.current_pose = msg.pose.pose

    def scan_callback(self, msg: LaserScan):
        self.scan_data = msg

    def control_loop(self):
        if self.current_pose is None or self.trajectory is None or len(self.trajectory) == 0:
            return
        
        x = self.current_pose.position.x
        y = self.current_pose.position.y
        q = self.current_pose.orientation
        yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
        
        # Find closest point on trajectory
        min_dist = float('inf')
        closest_idx = 0
        for i, pose in enumerate(self.trajectory):
            px = pose.pose.position.x
            py = pose.pose.position.y
            dist = math.sqrt((px - x)**2 + (py - y)**2)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        # Look ahead
        look_ahead = self.get_parameter('look_ahead_distance').value
        target_idx = min(closest_idx + max(int(look_ahead * 20), 5), len(self.trajectory) - 1)
        
        # Check goal
        goal_pose = self.trajectory[-1].pose.position
        goal_dist = math.sqrt((goal_pose.x - x)**2 + (goal_pose.y - y)**2)
        
        if goal_dist < self.get_parameter('goal_tolerance').value:
            self.cmd_vel_pub.publish(Twist())
            self.get_logger().info('Goal reached!')
            return
        
        target = self.trajectory[target_idx].pose.position
        
        # Publish target marker
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'target'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = target.x
        marker.pose.position.y = target.y
        marker.pose.position.z = 0.2
        marker.scale.x = 0.15
        marker.scale.y = 0.15
        marker.scale.z = 0.15
        marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.8)
        self.target_pub.publish(marker)
        
        # Compute control
        dx = target.x - x
        dy = target.y - y
        dist_error = math.sqrt(dx**2 + dy**2)
        target_angle = math.atan2(dy, dx)
        angle_error = self.normalize_angle(target_angle - yaw)
        
        # Base speeds
        v = min(0.4 * dist_error, self.get_parameter('max_linear_speed').value)
        omega = np.clip(2.0 * angle_error, 
                       -self.get_parameter('max_angular_speed').value,
                       self.get_parameter('max_angular_speed').value)
        
        # Obstacle safety: if something close in front, stop and turn
        if self.scan_data is not None:
            ranges = np.array(self.scan_data.ranges)
            valid_mask = (ranges > self.scan_data.range_min) & (ranges < self.scan_data.range_max) & ~np.isinf(ranges)
            if np.any(valid_mask):
                valid_ranges = ranges[valid_mask]
                # Front sector (middle third of scan)
                n = len(valid_ranges)
                front = valid_ranges[n//3:2*n//3]
                if len(front) > 0:
                    min_front = np.min(front)
                    if min_front < 0.4:
                        v = 0.0
                        omega = 1.0 if angle_error > 0 else -1.0
                        self.get_logger().warn(f'OBSTACLE! {min_front:.2f}m - Turning!')
                    elif min_front < 0.7:
                        v *= 0.3
        
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(omega)
        self.cmd_vel_pub.publish(cmd)

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
