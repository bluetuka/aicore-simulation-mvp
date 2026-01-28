#!/usr/bin/env python3
"""
Direct Actuation Node for Gazebo UAV Control
ROS2 Foxy - Uses /set_entity_state service to move UAV
"""

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState
from geometry_msgs.msg import Pose, Twist, Point, Quaternion
import math


class DirectActuationNode(Node):
    """
    Sends position commands to Gazebo using /set_entity_state service
    Moves UAV in a circular or linear path
    """
    
    def __init__(self):
        super().__init__('direct_actuation_node')
        
        # Declare parameters
        self.declare_parameter('model_name', 'uav_0')
        self.declare_parameter('rate_hz', 1.0)
        self.declare_parameter('step_x', 0.1)
        self.declare_parameter('fixed_z', 1.2)
        
        # Get parameters
        self.model_name = self.get_parameter('model_name').value
        self.rate_hz = self.get_parameter('rate_hz').value
        self.step_x = self.get_parameter('step_x').value
        self.fixed_z = self.get_parameter('fixed_z').value
        
        # Create service client
        self.client = self.create_client(SetEntityState, '/set_entity_state')
        
        # Wait for service
        self.get_logger().info(f'Waiting for /set_entity_state service...')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service not available, waiting...')
        
        self.get_logger().info(f'Service available! Starting actuation for {self.model_name}')
        
        # Initialize position
        self.current_x = 0.0
        self.current_y = 0.0
        self.time_step = 0.0
        
        # Create timer for periodic actuation
        timer_period = 1.0 / self.rate_hz  # seconds
        self.timer = self.create_timer(timer_period, self.actuation_callback)
        
        self.get_logger().info(f'Parameters:')
        self.get_logger().info(f'  model_name: {self.model_name}')
        self.get_logger().info(f'  rate_hz: {self.rate_hz}')
        self.get_logger().info(f'  step_x: {self.step_x}')
        self.get_logger().info(f'  fixed_z: {self.fixed_z}')
    
    def actuation_callback(self):
        """Called periodically to send position command"""
        
        # Option 1: Linear motion (uncomment to use)
        # self.current_x += self.step_x
        # self.current_y = 0.0
        
        # Option 2: Circular motion (smooth)
        radius = 2.0  # radius of circle
        angular_velocity = 0.5  # radians per second
        self.time_step += (1.0 / self.rate_hz)
        
        angle = angular_velocity * self.time_step
        self.current_x = radius * math.cos(angle)
        self.current_y = radius * math.sin(angle)
        
        # Create service request
        request = SetEntityState.Request()
        
        # Set entity state
        state = EntityState()
        state.name = self.model_name
        state.reference_frame = 'world'
        
        # Set pose
        state.pose = Pose()
        state.pose.position = Point()
        state.pose.position.x = self.current_x
        state.pose.position.y = self.current_y
        state.pose.position.z = self.fixed_z
        
        # Set orientation (identity quaternion)
        state.pose.orientation = Quaternion()
        state.pose.orientation.x = 0.0
        state.pose.orientation.y = 0.0
        state.pose.orientation.z = 0.0
        state.pose.orientation.w = 1.0
        
        # Set twist (velocities) to zero
        state.twist = Twist()
        
        request.state = state
        
        # Log the command
        self.get_logger().info(
            f'Sent target: x={self.current_x:.3f}, y={self.current_y:.3f}, z={self.fixed_z:.3f}'
        )
        
        # Send async request
        future = self.client.call_async(request)
        future.add_done_callback(self.service_response_callback)
    
    def service_response_callback(self, future):
        """Handle service response"""
        try:
            response = future.result()
            if response.success:
                self.get_logger().debug(f'Command successful: {response.status_message}')
            else:
                self.get_logger().warn(f'Command failed: {response.status_message}')
        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')


def main(args=None):
    """Entry point"""
    rclpy.init(args=args)
    
    try:
        node = DirectActuationNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\nShutting down direct actuation node...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
