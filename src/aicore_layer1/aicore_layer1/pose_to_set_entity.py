#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState


class PoseToSetEntity(Node):
    def __init__(self):
        super().__init__('aicore_pose_to_set_entity')

        self.declare_parameter('model_name', 'uav_0')
        self.model_name = self.get_parameter('model_name').value

        self.client = self.create_client(SetEntityState, '/set_entity_state')
        self.sub = self.create_subscription(
            Pose,
            '/aicore/cmd_pose',
            self.cb_pose,
            10
        )

        self.get_logger().info("Waiting for /set_entity_state service...")
        if not self.client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("Service /set_entity_state not available. Is Gazebo running?")

        self.get_logger().info(
            f"Bridge ready: /aicore/cmd_pose -> /set_entity_state (model={self.model_name})"
        )

    def cb_pose(self, pose: Pose):
        req = SetEntityState.Request()
        state = EntityState()
        state.name = self.model_name
        state.pose = pose
        state.reference_frame = 'world'
        req.state = state

        # async call (non-blocking)
        self.client.call_async(req)


def main():
    rclpy.init()
    node = PoseToSetEntity()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
