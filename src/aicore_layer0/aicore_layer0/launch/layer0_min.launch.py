from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
import tempfile


def make_simple_uav_urdf(name: str, phase: float = 0.0):
    return f"""
<robot name="{name}">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.04"/>
    </inertial>

    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.35 0.35 0.10"/>
      </geometry>
    </visual>

    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.35 0.35 0.10"/>
      </geometry>
    </collision>

    <visual name="rotor_fl">
      <origin xyz="0.18 0.18 0.06"/>
      <geometry><cylinder radius="0.05" length="0.02"/></geometry>
    </visual>
    <visual name="rotor_fr">
      <origin xyz="0.18 -0.18 0.06"/>
      <geometry><cylinder radius="0.05" length="0.02"/></geometry>
    </visual>
    <visual name="rotor_rl">
      <origin xyz="-0.18 0.18 0.06"/>
      <geometry><cylinder radius="0.05" length="0.02"/></geometry>
    </visual>
    <visual name="rotor_rr">
      <origin xyz="-0.18 -0.18 0.06"/>
      <geometry><cylinder radius="0.05" length="0.02"/></geometry>
    </visual>
  </link>
</robot>
"""


def spawn_uav(entity_name: str, x: float, y: float, z: float, phase: float = 0.0):
    urdf = make_simple_uav_urdf(entity_name, phase=phase)
    tmp = tempfile.NamedTemporaryFile(delete=False, suffix=".urdf")
    tmp.write(urdf.encode("utf-8"))
    tmp.close()

    return Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        output="screen",
        arguments=[
            "-entity", entity_name,
            "-file", tmp.name,
            "-x", str(x), "-y", str(y), "-z", str(z),
        ],
    )


def generate_launch_description():
    gazebo_share = get_package_share_directory("gazebo_ros")
    gzserver_launch = os.path.join(gazebo_share, "launch", "gzserver.launch.py")
    gzclient_launch = os.path.join(gazebo_share, "launch", "gzclient.launch.py")

    pkg_share = get_package_share_directory("aicore_layer0")
    world_path = os.path.join(pkg_share, "worlds", "minimal.world")

    plugin_dir = os.path.join(
        get_package_share_directory("aicore_gazebo_plugins"),
        "..", "lib"
    )
    set_plugin_path = SetEnvironmentVariable(
        name="GAZEBO_PLUGIN_PATH",
        value=plugin_dir + ":" + os.environ.get("GAZEBO_PLUGIN_PATH", "")
    )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gzserver_launch),
        launch_arguments={"world": world_path, "verbose": "true"}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gzclient_launch)
    )

    # ✅ TF پایدار برای RViz
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "map", "world"],
        output="screen",
    )

    spawns = TimerAction(
        period=2.0,
        actions=[
            spawn_uav("uav_1",  0.0, 0.0, 0.6),
            spawn_uav("uav_2",  1.0, 0.0, 0.6),
            spawn_uav("uav_3",  2.0, 0.0, 0.6),
            spawn_uav("uav_4",  3.0, 0.0, 0.6),
            spawn_uav("uav_5",  4.0, 0.0, 0.6),
            spawn_uav("uav_6",  0.0, 1.5, 0.6),
            spawn_uav("uav_7",  1.0, 1.5, 0.6),
            spawn_uav("uav_8",  2.0, 1.5, 0.6),
            spawn_uav("uav_9",  3.0, 1.5, 0.6),
            spawn_uav("uav_10", 4.0, 1.5, 0.6),
        ],
    )

    return LaunchDescription([
        set_plugin_path,
        gzserver,
        gzclient,
        static_tf,
        spawns,
    ])
