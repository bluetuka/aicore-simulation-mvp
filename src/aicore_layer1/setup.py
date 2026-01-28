from setuptools import setup

package_name = 'aicore_layer1'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mohammad',
    maintainer_email='mohammad@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
    'console_scripts': [
        'cmd_pose_pub = aicore_layer1.cmd_pose_pub:main',
        'pose_to_set_entity = aicore_layer1.pose_to_set_entity:main',
        'direct_actuation_node = aicore_layer1.direct_actuation_node:main',

    ],
},

)
