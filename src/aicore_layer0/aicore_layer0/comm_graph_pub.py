#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray, Marker


class CommGraphPublisher(Node):
    def __init__(self):
        super().__init__('aicore_comm_graph_pub')

        # Params (easy to tune for demos)
        self.declare_parameter('range', 2.0)          # meters
        self.declare_parameter('line_width', 0.03)    # meters
        self.declare_parameter('topic_in', '/aicore/uavs')
        self.declare_parameter('topic_out', '/aicore/comm_graph')

        self.range_m = float(self.get_parameter('range').value)
        self.line_w = float(self.get_parameter('line_width').value)
        self.topic_in = str(self.get_parameter('topic_in').value)
        self.topic_out = str(self.get_parameter('topic_out').value)

        self.sub = self.create_subscription(
            MarkerArray, self.topic_in, self.on_uavs, 10
        )
        self.pub = self.create_publisher(
            MarkerArray, self.topic_out, 10
        )

        self.get_logger().info(
            f'CommGraphPublisher: in={self.topic_in} out={self.topic_out} range={self.range_m}m'
        )

    def on_uavs(self, msg: MarkerArray):
        # Extract UAV positions from MarkerArray
        pts = []
        stamp = self.get_clock().now().to_msg()
        frame_id = 'map'

        for m in msg.markers:
            # Keep it simple: only accept markers with a valid pose
            pts.append((m.pose.position.x, m.pose.position.y, m.pose.position.z))
            if m.header.frame_id:
                frame_id = m.header.frame_id

        n = len(pts)
        out = MarkerArray()

        # One LINE_LIST marker that contains all edges
        edges = Marker()
        edges.header.frame_id = frame_id
        edges.header.stamp = stamp
        edges.ns = 'aicore_comm_graph'
        edges.id = 0
        edges.type = Marker.LINE_LIST
        edges.action = Marker.ADD

        edges.scale.x = self.line_w  # line width

        # Green-ish, semi transparent
        edges.color.a = 0.85
        edges.color.r = 0.2
        edges.color.g = 1.0
        edges.color.b = 0.2

        r2 = self.range_m * self.range_m

        # Build undirected edges i<j
        for i in range(n):
            xi, yi, zi = pts[i]
            for j in range(i + 1, n):
                xj, yj, zj = pts[j]
                dx = xi - xj
                dy = yi - yj
                dz = zi - zj
                if (dx*dx + dy*dy + dz*dz) <= r2:
                    # Add two points per edge (LINE_LIST)
                    p1 = edges.points.add()
                    p1.x, p1.y, p1.z = xi, yi, zi
                    p2 = edges.points.add()
                    p2.x, p2.y, p2.z = xj, yj, zj

        out.markers.append(edges)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = CommGraphPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
