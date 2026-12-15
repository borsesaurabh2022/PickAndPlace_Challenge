# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_nodes_withconfig(context, *args, **kwargs):

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    config = LaunchConfiguration("config")
    grip_results = LaunchConfiguration("grip_results").perform(context)

    scripted = {}
    if grip_results:
        results = yaml.safe_load(grip_results)
        if not isinstance(results, list) or not all(isinstance(result, bool) for result in results):
            raise ValueError(f"grip_results must be a list of true/false, e.g. [false, true] (got '{grip_results}')")
        if results:
            scripted["grip_results"] = results

    robot_node = Node(
        package="pickplace_robot",
        executable="robot_node.py",
        name="robot_node",
        namespace=namespace,
        output="screen",
        emulate_tty=True,  # coloured log: warnings yellow, errors red
        parameters=[config, scripted],
    )

    return [robot_node]


def generate_launch_description():

    package_dir = get_package_share_directory("pickplace_robot")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace, the same as for the rest of the cell"
    )

    declare_config_cmd = DeclareLaunchArgument(
        "config",
        default_value=os.path.join(package_dir, "config", "robot.yaml"),
        description="Parameter file of the fake robot",
    )

    declare_grip_results_cmd = DeclareLaunchArgument(
        "grip_results",
        default_value="",
        description="Scripted gripper feedback, e.g. '[false, false, false]': the first three grips fail; "
        "empty: every grip succeeds",
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_config_cmd)
    ld.add_action(declare_grip_results_cmd)

    # Add the actions to launch the robot node
    ld.add_action(OpaqueFunction(function=launch_nodes_withconfig))

    return ld
