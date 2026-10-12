import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    directory = get_package_share_directory('robot_description')
    xmlPath = os.path.join(directory, 'model', 'sphere.xml')

    mujoco = Node(
        package = "mujoco",
        executable="mujoco_node",
        output="screen",
        parameters=[
            {"xmlPath": xmlPath},
            {"simulation_dt": 0.001},
            {"reference_body_name": "robot"},
            {"viewer_frequency": 0.01},
        ]
    )

    return LaunchDescription([mujoco])