#!/usr/bin/env python3
import time
import math
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class UAVMarkersPublisher(Node):
    def __init__(self):
        super().__init__('aicore_uav_markers_pub')
        self.pub = self.create_publisher(MarkerArray, '/aicore/uavs', 10)
        self.timer = self.create_timer(0.02, self.publish)  # 50 Hz for smooth motion
        self.t0 = time.monotonic()


        # UAV initial layout (must match Gazebo spawn layout roughly)
        self.uavs = [
            ("uav_1",  0.0, 0.0),
            ("uav_2",  1.0, 0.0),
            ("uav_3",  2.0, 0.0),
            ("uav_4",  3.0, 0.0),
            ("uav_5",  4.0, 0.0),
            ("uav_6",  0.0, 1.5),
            ("uav_7",  1.0, 1.5),
            ("uav_8",  2.0, 1.5),
            ("uav_9",  3.0, 1.5),
            ("uav_10", 4.0, 1.5),
        ]

        self.start_time = self.get_clock().now()

    def publish(self):
        now = self.get_clock().now()
        t = time.monotonic() - self.t0


        arr = MarkerArray()

        for i, (name, x0, y0) in enumerate(self.uavs):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now.to_msg()
            m.ns = "aicore_uavs"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD

            # Simple circular + vertical motion (visual only)
            r = 0.4
            m.pose.position.x = x0 + r * math.cos(t + i * 0.6)
            m.pose.position.y = y0 + r * math.sin(t + i * 0.6)
            m.pose.position.z = 0.6 + 0.2 * math.sin(1.5 * t + i)

            m.pose.orientation.w = 1.0

            m.scale.x = 0.25
            m.scale.y = 0.25
            m.scale.z = 0.25

            # Blue UAVs
            m.color.a = 0.9
            m.color.r = 0.2
            m.color.g = 0.4
            m.color.b = 1.0

            arr.markers.append(m)

        self.pub.publish(arr)


def main():
    rclpy.init()
    node = UAVMarkersPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
