#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point


class ObstaclesPublisher(Node):
    def __init__(self):
        super().__init__('aicore_obstacles_pub')
        self.pub = self.create_publisher(MarkerArray, '/aicore/obstacles', 10)
        self.timer = self.create_timer(0.5, self.publish)

        # Simple obstacle list: (x, y, radius, height)
        self.obstacles = [
            (1.5, 0.5, 0.25, 1.0),
            (2.5, 1.2, 0.30, 1.2),
            (3.5, 0.4, 0.20, 0.8),
            (0.8, 1.6, 0.35, 1.0),
        ]

    def publish(self):
        arr = MarkerArray()

        for i, (x, y, r, h) in enumerate(self.obstacles):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "aicore_obstacles"
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD

            m.pose.position.x = float(x)
            m.pose.position.y = float(y)
            m.pose.position.z = float(h / 2.0)
            m.pose.orientation.w = 1.0

            m.scale.x = float(2.0 * r)
            m.scale.y = float(2.0 * r)
            m.scale.z = float(h)

            # No custom colors requested: use default-ish visible alpha
            m.color.a = 0.8
            m.color.r = 1.0
            m.color.g = 0.3
            m.color.b = 0.3

            arr.markers.append(m)

        self.pub.publish(arr)


def main():
    rclpy.init()
    node = ObstaclesPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
