import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    directory = get_package_share_directory('robot_description')
    XMLPATH = os.path.join(directory, 'model', 'sphere.xml')

    mujoco = Node(
        package = "mujoco",
        executable="mujoco_node",
        output="screen",
        parameters=[
            {"XMLPATH": XMLPATH},
            {"SIMULATION_TIMESTEP": 0.001},
            {"UPDATE_SIM_INTERVAL": 0.00095},
            {"REFERENCE_GEOM_NAME": "robot"},
            {"UPDATE_VIEWER_INTERVAL": 0.01},
            {"USE_JOINT_TORQUE": False},
            {"ACTUATOR_TYPE": "POSITION"}
        ]
    )

    return LaunchDescription([mujoco])