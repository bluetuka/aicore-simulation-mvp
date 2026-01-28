#!/usr/bin/env python3
"""
Thompson Sampling Cell Selector for Multi-UAV Coordination
Layer 1: Learning-based spatial exploration using TS with neighbor rewards
"""

import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
import numpy as np
from collections import defaultdict
import math


class TSCellSelector(Node):
    """
    Thompson Sampling node for UAV cell selection
    Learns which cells provide better neighbor connectivity
    """
    
    def __init__(self):
        super().__init__('ts_cell_selector')
        
        # Declare parameters
        self.declare_parameter('cell_size', 2.0)
        self.declare_parameter('world_min', -10.0)
        self.declare_parameter('world_max', 10.0)
        self.declare_parameter('neighbor_range', 2.0)
        self.declare_parameter('update_rate', 2.0)  # Hz (0.5s = 2Hz)
        self.declare_parameter('num_uavs', 3)
        
        # Get parameters
        self.cell_size = self.get_parameter('cell_size').value
        self.world_min = self.get_parameter('world_min').value
        self.world_max = self.get_parameter('world_max').value
        self.neighbor_range = self.get_parameter('neighbor_range').value
        update_rate = self.get_parameter('update_rate').value
        self.num_uavs = self.get_parameter('num_uavs').value
        
        # Calculate grid dimensions
        world_size = self.world_max - self.world_min
        self.grid_nx = int(world_size / self.cell_size)
        self.grid_ny = int(world_size / self.cell_size)
        
        self.get_logger().info(f'Grid: {self.grid_nx}x{self.grid_ny} cells, size={self.cell_size}m')
        
        # Thompson Sampling parameters: beta_params[(uav_name, cell_id)] = (alpha, beta)
        # Initialize with uniform prior (1, 1)
        self.beta_params = defaultdict(lambda: (1.0, 1.0))
        
        # Current UAV states
        self.uav_positions = {}  # {uav_name: (x, y, z)}
        self.selected_cells = {}  # {uav_name: (cell_x, cell_y)}
        
        # Subscribe to Gazebo model states
        self.state_sub = self.create_subscription(
            ModelStates,
            '/model_states',
            self.state_callback,
            10
        )
        
        # Publisher for visualization markers
        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/ts_cell_markers',
            10
        )
        
        # Timer for TS updates
        timer_period = 1.0 / update_rate
        self.timer = self.create_timer(timer_period, self.ts_update_callback)
        
        self.get_logger().info('Thompson Sampling Cell Selector initialized')
        self.get_logger().info(f'Parameters: cell_size={self.cell_size}, range={self.neighbor_range}m')
    
    def position_to_cell(self, x, y):
        """Convert world coordinates to cell indices"""
        cell_x = int((x - self.world_min) / self.cell_size)
        cell_y = int((y - self.world_min) / self.cell_size)
        
        # Clamp to grid boundaries
        cell_x = max(0, min(cell_x, self.grid_nx - 1))
        cell_y = max(0, min(cell_y, self.grid_ny - 1))
        
        return (cell_x, cell_y)
    
    def cell_to_position(self, cell_x, cell_y):
        """Convert cell indices to world center coordinates"""
        x = self.world_min + (cell_x + 0.5) * self.cell_size
        y = self.world_min + (cell_y + 0.5) * self.cell_size
        return (x, y)
    
    def state_callback(self, msg):
        """Update UAV positions from Gazebo"""
        for i, name in enumerate(msg.name):
            if name.startswith('uav_'):
                pos = msg.pose[i].position
                self.uav_positions[name] = (pos.x, pos.y, pos.z)
    
    def count_neighbors(self, uav_name):
        """Count neighbors within range for a given UAV"""
        if uav_name not in self.uav_positions:
            return 0
        
        my_pos = self.uav_positions[uav_name]
        count = 0
        
        for other_name, other_pos in self.uav_positions.items():
            if other_name == uav_name:
                continue
            
            # Calculate distance
            dx = my_pos[0] - other_pos[0]
            dy = my_pos[1] - other_pos[1]
            dz = my_pos[2] - other_pos[2]
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)
            
            if dist <= self.neighbor_range:
                count += 1
        
        return count
    
    def sample_thompson(self, uav_name):
        """
        Sample from Beta distribution for all cells and select best one
        Returns: (cell_x, cell_y, sampled_value)
        """
        best_cell = None
        best_value = -1.0
        
        for cell_x in range(self.grid_nx):
            for cell_y in range(self.grid_ny):
                cell_id = (cell_x, cell_y)
                key = (uav_name, cell_id)
                
                # Get beta parameters for this (uav, cell) pair
                alpha, beta = self.beta_params[key]
                
                # Sample from Beta(alpha, beta)
                theta = np.random.beta(alpha, beta)
                
                if theta > best_value:
                    best_value = theta
                    best_cell = cell_id
        
        return best_cell[0], best_cell[1], best_value
    
    def update_beta_params(self, uav_name, cell_x, cell_y, reward):
        """
        Update beta parameters based on reward
        reward=1 → alpha += 1 (success)
        reward=0 → beta += 1 (failure)
        """
        cell_id = (cell_x, cell_y)
        key = (uav_name, cell_id)
        
        alpha, beta = self.beta_params[key]
        
        if reward > 0:
            alpha += 1.0
        else:
            beta += 1.0
        
        self.beta_params[key] = (alpha, beta)
    
    def ts_update_callback(self):
        """Main Thompson Sampling update loop"""
        if len(self.uav_positions) == 0:
            return
        
        marker_array = MarkerArray()
        marker_id = 0
        
        for uav_name in self.uav_positions.keys():
            if not uav_name.startswith('uav_'):
                continue
            
            # Get current cell
            x, y, z = self.uav_positions[uav_name]
            current_cell = self.position_to_cell(x, y)
            
            # Thompson Sampling: select best cell
            selected_x, selected_y, sampled_value = self.sample_thompson(uav_name)
            self.selected_cells[uav_name] = (selected_x, selected_y)
            
            # Compute reward based on neighbors
            neighbor_count = self.count_neighbors(uav_name)
            reward = 1.0 if neighbor_count >= 1 else 0.0
            
            # Update beta parameters for CURRENT cell (where UAV actually is)
            self.update_beta_params(uav_name, current_cell[0], current_cell[1], reward)
            
            # Get beta params for selected cell (for display)
            cell_id = (selected_x, selected_y)
            key = (uav_name, cell_id)
            alpha, beta = self.beta_params[key]
            
            # Log
            self.get_logger().info(
                f'{uav_name}: current_cell={current_cell}, selected={cell_id}, '
                f'neighbors={neighbor_count}, reward={reward:.0f}, '
                f'α={alpha:.1f}, β={beta:.1f}'
            )
            
            # Create visualization markers
            # 1. Cell square marker
            cell_marker = self.create_cell_marker(
                marker_id, uav_name, selected_x, selected_y
            )
            marker_array.markers.append(cell_marker)
            marker_id += 1
            
            # 2. Text marker
            text_marker = self.create_text_marker(
                marker_id, uav_name, selected_x, selected_y, 
                alpha, beta, neighbor_count
            )
            marker_array.markers.append(text_marker)
            marker_id += 1
        
        # Publish markers
        self.marker_pub.publish(marker_array)
    
    def create_cell_marker(self, marker_id, uav_name, cell_x, cell_y):
        """Create semi-transparent square marker for selected cell"""
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'ts_cells'
        marker.id = marker_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        
        # Position at cell center
        cx, cy = self.cell_to_position(cell_x, cell_y)
        marker.pose.position.x = cx
        marker.pose.position.y = cy
        marker.pose.position.z = 0.1  # Slightly above ground
        
        marker.pose.orientation.w = 1.0
        
        # Size = cell size (flat square)
        marker.scale.x = self.cell_size
        marker.scale.y = self.cell_size
        marker.scale.z = 0.1  # Thin square
        
        # Color based on UAV (semi-transparent)
        # Extract UAV number for color variation
        uav_num = int(uav_name.split('_')[-1]) if '_' in uav_name else 0
        colors = [
            (1.0, 0.0, 0.0),  # Red
            (0.0, 1.0, 0.0),  # Green
            (0.0, 0.0, 1.0),  # Blue
            (1.0, 1.0, 0.0),  # Yellow
            (1.0, 0.0, 1.0),  # Magenta
        ]
        color = colors[uav_num % len(colors)]
        
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 0.4  # Semi-transparent
        
        marker.lifetime.sec = 1  # Auto-delete after 1 second
        
        return marker
    
    def create_text_marker(self, marker_id, uav_name, cell_x, cell_y, alpha, beta, neighbors):
        """Create text marker showing UAV info"""
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'ts_text'
        marker.id = marker_id
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        
        # Position above cell
        cx, cy = self.cell_to_position(cell_x, cell_y)
        marker.pose.position.x = cx
        marker.pose.position.y = cy
        marker.pose.position.z = 2.0  # Above UAV
        
        marker.pose.orientation.w = 1.0
        
        # Text content
        marker.text = f'{uav_name}\ncell({cell_x},{cell_y})\nα={alpha:.1f} β={beta:.1f}\nn={neighbors}'
        
        marker.scale.z = 0.3  # Text height
        
        # White text
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        
        marker.lifetime.sec = 1
        
        return marker


def main(args=None):
    """Entry point"""
    rclpy.init(args=args)
    
    try:
        node = TSCellSelector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\nShutting down TS Cell Selector...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
