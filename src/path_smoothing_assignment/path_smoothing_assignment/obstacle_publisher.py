#!/usr/bin/env python3
"""
Obstacle Publisher
Publishes 3 cylindrical obstacles as RViz markers
"""

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA


class ObstaclePublisher(Node):
    def __init__(self):
        super().__init__('obstacle_publisher')
        
        self.pub = self.create_publisher(MarkerArray, '/obstacle_markers', 10)
        self.timer = self.create_timer(1.0, self.publish_obstacles)
        
        # 3 obstacles with good separation
        self.obstacles = [
            {'x': 2.0, 'y': 1.0, 'r': 0.4, 'h': 1.0, 'color': (1.0, 0.2, 0.2)},  # Red
            {'x': 4.0, 'y': -1.0, 'r': 0.5, 'h': 1.0, 'color': (0.2, 0.2, 1.0)}, # Blue
            {'x': 6.0, 'y': 2.0, 'r': 0.4, 'h': 1.0, 'color': (0.2, 1.0, 0.2)},  # Green
        ]
        
        self.get_logger().info('Obstacle Publisher started')
        self.publish_obstacles()

    def publish_obstacles(self):
        markers = MarkerArray()
        
        for i, obs in enumerate(self.obstacles):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'obstacles'
            marker.id = i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = obs['x']
            marker.pose.position.y = obs['y']
            marker.pose.position.z = obs['h'] / 2.0
            marker.scale.x = obs['r'] * 2.0  # diameter
            marker.scale.y = obs['r'] * 2.0
            marker.scale.z = obs['h']
            marker.color = ColorRGBA(
                r=obs['color'][0],
                g=obs['color'][1],
                b=obs['color'][2],
                a=0.8
            )
            markers.markers.append(marker)
        
        self.pub.publish(markers)
        self.get_logger().info(f'Published {len(self.obstacles)} obstacles')


def main(args=None):
    rclpy.init(args=args)
    node = ObstaclePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
