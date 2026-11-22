import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    directory = get_package_share_directory('robot_description')
    XMLPATH = os.path.join(directory, 'model', 'sphere.xml')

    mujoco_node = Node(
        package = "mujoco",
        executable="mujoco_node",
        output="screen",
        parameters=[
            {"XMLPATH": XMLPATH},
            {"SIMULATION_TIMESTEP": 0.001},
            {"UPDATE_SIM_INTERVAL": 0.001},
            {"REFERENCE_GEOM_NAME": "robot"},
            {"UPDATE_VIEWER_INTERVAL": 0.01},
            {"USE_JOINT_TORQUE": False},
        ]
    )

    mouse_pub = Node(
        package='peripherals',
        executable='mouse_pub',
        parameters=[
            {'LIMITED': (True, True)},
            {'X_LIMITS': (-3.0, 3.0)},
            {'Y_LIMITS': (-3.0, 3.0)},
            {'sensitivity': (0.1, 0.1)},
        ]
    )

    return LaunchDescription([mujoco_node, mouse_pub])