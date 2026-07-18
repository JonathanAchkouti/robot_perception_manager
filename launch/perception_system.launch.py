import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Build the path to the installed YAML configuration file
    package_share_directory = get_package_share_directory(
        "robot_perception_manager"
    )

    parameter_file = os.path.join(
        package_share_directory,
        "config",
        "perception_params.yaml",
    )

    # Start the perception manager and load its parameters from YAML
    perception_manager_node = Node(
        package="robot_perception_manager",
        executable="perception_manager",
        name="perception_manager",
        output="screen",
        parameters=[parameter_file],
    )

    # Start the broadcaster that publishes the camera's fixed transform,
    # also loading its extrinsic parameters from the same YAML file
    camera_tf_broadcaster_node = Node(
        package="robot_perception_manager",
        executable="camera_tf_broadcaster",
        name="camera_tf_broadcaster",
        output="screen",
        parameters=[parameter_file],
    )

    return LaunchDescription([
        perception_manager_node,
        camera_tf_broadcaster_node,
    ])
