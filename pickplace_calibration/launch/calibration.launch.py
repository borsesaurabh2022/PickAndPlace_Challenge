# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_nodes_withconfig(context, *args, **kwargs):

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    config = LaunchConfiguration("config")
    launch_rviz = LaunchConfiguration("launch_rviz")

    calibration_node = Node(
        package="pickplace_calibration",
        executable="calibration_node.py",
        name="calibration_node",
        namespace=namespace,
        output="screen",
        emulate_tty=True,  # coloured log: warnings yellow, errors red
        parameters=[config],
    )

    # the views need the camera, so with RViz the perception starts too; the cell starts it on its own
    perception_share = FindPackageShare("pickplace_perception")
    perception = GroupAction(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([perception_share, "launch", "perception.launch.py"])
                ),
                launch_arguments={
                    "namespace": namespace,
                    "source": LaunchConfiguration("source"),
                    "device": LaunchConfiguration("device"),
                    "image": LaunchConfiguration("image"),
                    "method": LaunchConfiguration("method"),
                    # given explicitly: this launch's own config and launch_rviz would reach it otherwise
                    "config": PathJoinSubstitution([perception_share, "config", "perception.yaml"]),
                    "launch_rviz": "false",
                }.items(),
            )
        ],
        condition=IfCondition(launch_rviz),
        scoped=True,
    )

    # RViz in the same namespace: the panel and the displays use relative names
    rviz_node = Node(
        condition=IfCondition(launch_rviz),
        package="rviz2",
        executable="rviz2",
        name="rviz",
        namespace=namespace,
        arguments=["-d", PathJoinSubstitution([FindPackageShare("pickplace_viz"), "rviz", "calibration.rviz"])],
        output="screen",
    )

    return [calibration_node, perception, rviz_node]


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

    declare_launch_rviz_cmd = DeclareLaunchArgument(
        "launch_rviz",
        default_value="false",
        description="Open RViz with the cell panel to try out the calibration; starts the perception too",
    )

    declare_source_cmd = DeclareLaunchArgument(
        "source",
        default_value="webcam",
        choices=["webcam", "image"],
        description="With launch_rviz: camera source of the perception, webcam or image (a saved image)",
    )

    declare_device_cmd = DeclareLaunchArgument(
        "device", default_value="/dev/video0", description="With launch_rviz: webcam for source webcam"
    )

    declare_image_cmd = DeclareLaunchArgument(
        "image",
        default_value="six_objects",
        description="With launch_rviz: image for source image, a sample (six_objects, four_objects) or a path",
    )

    declare_method_cmd = DeclareLaunchArgument(
        "method",
        default_value="threshold",
        choices=["threshold", "edges"],
        description="With launch_rviz: detection method of the annotated stream",
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_config_cmd)
    ld.add_action(declare_launch_rviz_cmd)
    ld.add_action(declare_source_cmd)
    ld.add_action(declare_device_cmd)
    ld.add_action(declare_image_cmd)
    ld.add_action(declare_method_cmd)

    # Add the actions to launch the calibration node, and with RViz the perception
    ld.add_action(OpaqueFunction(function=launch_nodes_withconfig))

    return ld
