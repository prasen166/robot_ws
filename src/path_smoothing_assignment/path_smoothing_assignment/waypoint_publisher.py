#!/usr/bin/env python3
"""
Waypoint Publisher - Path through gaps between obstacles
"""

import numpy as np
from scipy.interpolate import splprep, splev
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import math


class BSplineSmoother:
    def __init__(self, degree=3):
        self.degree = degree
    
    def smooth(self, waypoints, num_points=300):
        if len(waypoints) < self.degree + 1:
            return waypoints
        
        x = [p[0] for p in waypoints]
        y = [p[1] for p in waypoints]
        
        tck, u = splprep([x, y], s=0.2, k=min(self.degree, len(waypoints)-1))
        
        u_fine = np.linspace(0, 1, num_points)
        x_smooth, y_smooth = splev(u_fine, tck)
        
        dx, dy = splev(u_fine, tck, der=1)
        heading = np.arctan2(dy, dx)
        
        return list(zip(x_smooth, y_smooth, heading))


class WaypointPublisher(Node):
    def __init__(self):
        super().__init__('waypoint_publisher')
        
        self.waypoint_pub = self.create_publisher(MarkerArray, '/waypoint_markers', 10)
        self.smooth_path_pub = self.create_publisher(Path, '/smooth_path', 10)
        self.trajectory_pub = self.create_publisher(Path, '/trajectory', 10)
        
        self.timer = self.create_timer(2.0, self.publish_all)
        
        # PATH THROUGH GAPS between obstacles
        # Red(2,1), Blue(4,-1), Green(6,2)
        # Go low through gap1 (between Red and Blue), then gap2 (between Blue and Green)
        self.raw_waypoints = [
            (0.0, 0.0),      # Start
            (1.0, 0.0),      # Straight toward gap
            (1.5, -0.1),     # Approaching gap 1
            (2.0, -0.2),     # Below Red (at y=1), safe!
            (2.5, -0.1),     # Through gap 1
            (3.0, 0.0),      # Middle of gap
            (3.5, 0.1),      # Still in gap
            (4.0, 0.2),      # Above Blue (at y=-1), safe!
            (4.5, 0.3),      # Approaching gap 2
            (5.0, 0.5),      # Between Blue and Green
            (5.5, 0.6),      # Through gap 2
            (6.0, 0.5),      # Below Green (at y=2), safe!
            (6.5, 0.3),      # Exiting
            (7.0, 0.1),
            (8.0, 0.0),      # Goal
        ]
        
        self.smoother = BSplineSmoother(degree=3)
        self.get_logger().info('Waypoint Publisher - GAP PATH initialized')
        self.publish_all()

    def publish_all(self):
        self.publish_waypoints()
        self.publish_smooth_path()
        self.publish_trajectory()

    def publish_waypoints(self):
        markers = MarkerArray()
        
        for i, (x, y) in enumerate(self.raw_waypoints):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'waypoints'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.1
            marker.scale.x = 0.12
            marker.scale.y = 0.12
            marker.scale.z = 0.12
            marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.8)
            markers.markers.append(marker)
        
        goal = Marker()
        goal.header.frame_id = 'odom'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.ns = 'goal'
        goal.id = 0
        goal.type = Marker.SPHERE
        goal.action = Marker.ADD
        goal.pose.position.x = self.raw_waypoints[-1][0]
        goal.pose.position.y = self.raw_waypoints[-1][1]
        goal.pose.position.z = 0.2
        goal.scale.x = 0.25
        goal.scale.y = 0.25
        goal.scale.z = 0.25
        goal.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.9)
        markers.markers.append(goal)
        
        self.waypoint_pub.publish(markers)

    def publish_smooth_path(self):
        smoothed = self.smoother.smooth(self.raw_waypoints, num_points=300)
        
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        
        for x, y, yaw in smoothed:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            
            qz = math.sin(yaw / 2.0)
            qw = math.cos(yaw / 2.0)
            pose.pose.orientation.z = float(qz)
            pose.pose.orientation.w = float(qw)
            
            path.poses.append(pose)
        
        self.smooth_path_pub.publish(path)
        self.get_logger().info(f'Smoothed path: {len(self.raw_waypoints)} -> {len(path.poses)} points')

    def publish_trajectory(self):
        smoothed = self.smoother.smooth(self.raw_waypoints, num_points=300)
        
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        
        for x, y, yaw in smoothed:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            
            qz = math.sin(yaw / 2.0)
            qw = math.cos(yaw / 2.0)
            pose.pose.orientation.z = float(qz)
            pose.pose.orientation.w = float(qw)
            
            path.poses.append(pose)
        
        self.trajectory_pub.publish(path)
        self.get_logger().info(f'Trajectory: {len(path.poses)} points')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
