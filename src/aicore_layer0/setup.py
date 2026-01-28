from setuptools import setup
import os
from glob import glob

package_name = 'aicore_layer0'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # launch files (in: aicore_layer0/launch/*.launch.py)
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join(package_name, 'launch', '*.launch.py'))),

        # Gazebo worlds (in: worlds/*.world)
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.world')),

        # RViz configs (in: rviz/*.rviz)
        (os.path.join('share', package_name, 'rviz'),
         glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mohammad',
    maintainer_email='mohammad@todo.todo',
    description='AICore Layer-0 minimal Gazebo + ROS2 spine',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aicore_obstacles_pub = aicore_layer0.obstacles_pub:main',
            'aicore_uav_markers_pub = aicore_layer0.uav_markers_pub:main',
            'aicore_comm_graph_pub = aicore_layer0.comm_graph_pub:main',
            'aicore_static_tf_pub = aicore_layer0.tf_static_pub:main',
            'ts_selector = aicore_layer0.ts_selector:main',
        ],
    },
)
