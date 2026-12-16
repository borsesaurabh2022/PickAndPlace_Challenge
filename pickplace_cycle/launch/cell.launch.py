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


def include(package, launch_file, arguments):
    """Return the launch file of another package, started with the given arguments in its own scope."""
    # scoped: the arguments it declares itself, such as "config", do not leak into the other launch files
    return GroupAction(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])),
                launch_arguments=arguments.items(),
            )
        ],
        scoped=True,
    )


def launch_nodes_withconfig(context, *args, **kwargs):

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    # not called "config": the included launch files would still see it and use it instead of their own
    cell_config = LaunchConfiguration("cell_config")

    perception = include(
        "pickplace_perception",
        "perception.launch.py",
        {
            "namespace": namespace,
            "source": LaunchConfiguration("source"),
            "device": LaunchConfiguration("device"),
            "image": LaunchConfiguration("image"),
            "method": LaunchConfiguration("method"),
            "launch_rviz": "false",
            "save_results": "false",  # results come from the perception on its own
        },
    )
    calibration = include(
        "pickplace_calibration", "calibration.launch.py", {"namespace": namespace, "launch_rviz": "false"}
    )
    robot = include(
        "pickplace_robot",
        "robot.launch.py",
        {"namespace": namespace, "grip_results": LaunchConfiguration("grip_results")},
    )

    cycle_node = Node(
        package="pickplace_cycle",
        executable="cycle_node",
        name="cycle_node",
        namespace=namespace,
        output="screen",
        emulate_tty=True,  # coloured log: warnings yellow, errors red
        parameters=[cell_config],
    )

    # RViz in the same namespace: the panel and the displays use relative names
    rviz_node = Node(
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
        package="rviz2",
        executable="rviz2",
        name="rviz",
        namespace=namespace,
        arguments=["-d", PathJoinSubstitution([FindPackageShare("pickplace_viz"), "rviz", "cycle.rviz"])],
        output="screen",
    )

    return [perception, calibration, robot, cycle_node, rviz_node]


def generate_launch_description():

    package_dir = get_package_share_directory("pickplace_cycle")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument("namespace", default_value="", description="Top-level namespace")

    declare_source_cmd = DeclareLaunchArgument(
        "source",
        default_value="webcam",
        choices=["webcam", "image"],
        description="Camera source: webcam (a continuous stream) or image (a saved image, published once)",
    )

    declare_device_cmd = DeclareLaunchArgument(
        "device", default_value="/dev/video0", description="Webcam for source webcam, best a link from /dev/v4l/by-id/"
    )

    declare_image_cmd = DeclareLaunchArgument(
        "image",
        default_value="six_objects",
        description="Image for source image: a sample (six_objects, four_objects) or the path to an own image",
    )

    declare_method_cmd = DeclareLaunchArgument(
        "method",
        default_value="threshold",
        choices=["threshold", "edges"],
        description="Detection method of the annotated stream, until run_cycle asks for the other one",
    )

    declare_grip_results_cmd = DeclareLaunchArgument(
        "grip_results",
        default_value="",
        description="Scripted gripper feedback of the fake robot, e.g. '[false, true]'; empty: every grip succeeds",
    )

    declare_config_cmd = DeclareLaunchArgument(
        "cell_config",
        default_value=os.path.join(package_dir, "config", "cell.yaml"),
        description="Parameter file of the cycle: home and place poses, part timeout",
    )

    declare_launch_rviz_cmd = DeclareLaunchArgument(
        "launch_rviz",
        default_value="false",
        description="Open RViz with the cell panel to run the cycle, stop it and inject faults",
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_source_cmd)
    ld.add_action(declare_device_cmd)
    ld.add_action(declare_image_cmd)
    ld.add_action(declare_method_cmd)
    ld.add_action(declare_grip_results_cmd)
    ld.add_action(declare_config_cmd)
    ld.add_action(declare_launch_rviz_cmd)

    # Add the actions to launch the whole cell
    ld.add_action(OpaqueFunction(function=launch_nodes_withconfig))

    return ld
