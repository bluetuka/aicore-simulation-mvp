from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('aicore_layer0')
    rviz_config = os.path.join(pkg_share, 'rviz', 'Demo1.rviz')

    return LaunchDescription([
        Node(
            package='aicore_layer0',
            executable='aicore_uav_markers_pub',
            name='aicore_uav_markers_pub',
            output='screen'
        ),
        Node(
            package='aicore_layer0',
            executable='aicore_obstacles_pub',
            name='aicore_obstacles_pub',
            output='screen'
        ),
        Node(
            package='aicore_layer0',
            executable='aicore_comm_graph_pub',
            name='aicore_comm_graph_pub',
            output='screen',
            parameters=[{'range': 2.0}]
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen'
        ),
    ])
