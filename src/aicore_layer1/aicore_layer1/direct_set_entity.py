import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState

class DirectSetEntity(Node):
    def __init__(self):
        super().__init__('direct_set_entity')
        self.cli = self.create_client(SetEntityState, '/set_entity_state')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /set_entity_state...')
        self.timer = self.create_timer(2.0, self.move)

    def move(self):
        req = SetEntityState.Request()
        state = EntityState()
        state.name = 'uav_0'
        state.pose.position.x += 0.2
        state.pose.position.z = 1.2
        state.pose.orientation.w = 1.0
        req.state = state
        self.cli.call_async(req)

def main():
    rclpy.init()
    node = DirectSetEntity()
    rclpy.spin(node)
    rclpy.shutdown()
