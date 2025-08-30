from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    package_name = "dwa_local_planner"
    package_dir = get_package_share_directory(package_name)

    # Paths to config files
    params_file = os.path.join(package_dir, "config", "dwa_params.yaml")
    rviz_config = os.path.join(package_dir, "rviz", "dwa_config.rviz")  # Optional

    # Nodes to launch
    nodes = [
        Node(
            package=package_name,
            executable="dwa_node",
            name="dwa_local_planner",
            output="screen",
            parameters=[params_file],
        )
    ]

    # Optional: Launch RViz if config exists
    if os.path.exists(rviz_config):
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
            )
        )

    return LaunchDescription(nodes)
