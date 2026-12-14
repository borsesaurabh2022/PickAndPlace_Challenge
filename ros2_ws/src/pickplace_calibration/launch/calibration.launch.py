# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes_withconfig(context, *args, **kwargs):

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    config = LaunchConfiguration("config")

    calibration_node = Node(
        package="pickplace_calibration",
        executable="calibration_node.py",
        name="calibration_node",
        namespace=namespace,
        output="screen",
        emulate_tty=True,  # coloured log: warnings yellow, errors red
        parameters=[config],
    )

    return [calibration_node]


def generate_launch_description():

    package_dir = get_package_share_directory("pickplace_calibration")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace, the same as for perception"
    )

    declare_config_cmd = DeclareLaunchArgument(
        "config",
        default_value=os.path.join(package_dir, "config", "calibration.yaml"),
        description="Parameter file with the calibration points of the cell",
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_config_cmd)

    # Add the actions to launch the calibration node
    ld.add_action(OpaqueFunction(function=launch_nodes_withconfig))

    return ld
