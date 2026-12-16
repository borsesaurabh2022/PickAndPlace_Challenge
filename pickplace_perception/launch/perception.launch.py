# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def find_image(image, data_dir):
    """Return the path of a sample image given by name (six_objects, four_objects), or of an own image."""
    path = os.path.expanduser(image)
    if os.path.isfile(path):
        return os.path.abspath(path)
    sample = os.path.join(data_dir, image if image.endswith(".jpg") else image + ".jpg")
    return sample if os.path.isfile(sample) else path  # camera_node reports a missing image


def device_label(device):
    """Return a short camera name for the info bar: video0, or Logitech_C270_1A2B3C for a /dev/v4l/by-id link."""
    name = re.sub(r"-video-index\d+$", "", os.path.basename(device))
    return name.removeprefix("usb-")


def launch_nodes_withconfig(context, *args, **kwargs):

    package_dir = get_package_share_directory("pickplace_perception")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    config = LaunchConfiguration("config")
    launch_rviz = LaunchConfiguration("launch_rviz")
    source = LaunchConfiguration("source").perform(context)
    device = LaunchConfiguration("device").perform(context)
    if not device.startswith("/dev/"):
        raise ValueError(f"device must be a device path, e.g. /dev/video0 or /dev/v4l/by-id/... (got '{device}')")
    image_path = find_image(LaunchConfiguration("image").perform(context), os.path.join(package_dir, "data"))

    # one source for both nodes: the camera reads it, perception names it in the info bar
    camera_node = Node(
        package="pickplace_perception",
        executable="camera_node.py",
        name="camera_node",
        namespace=namespace,
        output="screen",
        emulate_tty=True,  # coloured log: warnings yellow, errors red
        parameters=[config, {"source": source, "device": device, "image_path": image_path}],
    )

    results_dir = ""
    if LaunchConfiguration("save_results", default="true").perform(context) == "true":
        with open(os.path.join(package_dir, "source_dir")) as file:
            results_dir = os.path.join(file.read().strip(), "results")

    source_name = device_label(device) if source == "webcam" else os.path.basename(image_path)
    perception_node = Node(
        package="pickplace_perception",
        executable="perception_node.py",
        name="perception_node",
        namespace=namespace,
        output="screen",
        emulate_tty=True,
        parameters=[
            config,
            {
                "source": source,
                "source_name": source_name,
                "method": LaunchConfiguration("method"),
                "results_dir": results_dir,
            },
        ],
    )

    # RViz in the same namespace: the panel and the image display use relative names
    rviz_node = Node(
        condition=IfCondition(launch_rviz),
        package="rviz2",
        executable="rviz2",
        name="rviz",
        namespace=namespace,
        arguments=["-d", PathJoinSubstitution([FindPackageShare("pickplace_viz"), "rviz", "perception.rviz"])],
        output="screen",
    )

    return [camera_node, perception_node, rviz_node]


def generate_launch_description():

    package_dir = get_package_share_directory("pickplace_perception")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument("namespace", default_value="", description="Top-level namespace")

    declare_source_cmd = DeclareLaunchArgument(
        "source",
        default_value="webcam",
        choices=["webcam", "image"],
        description="Camera source: webcam (a continuous stream) or image (a saved image, published once)",
    )

    declare_device_cmd = DeclareLaunchArgument(
        "device",
        default_value="/dev/video0",
        description="Webcam for source webcam: a device path, best a stable link from ls /dev/v4l/by-id/",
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
        description="Detection method, until a detect_parts request asks for the other one",
    )

    declare_config_cmd = DeclareLaunchArgument(
        "config",
        default_value=os.path.join(package_dir, "config", "perception.yaml"),
        description="Parameter file of both nodes",
    )

    declare_launch_rviz_cmd = DeclareLaunchArgument(
        "launch_rviz",
        default_value="false",
        description="Open RViz with the cell panel to detect parts and see the annotated image",
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_source_cmd)
    ld.add_action(declare_device_cmd)
    ld.add_action(declare_image_cmd)
    ld.add_action(declare_method_cmd)
    ld.add_action(declare_config_cmd)
    ld.add_action(declare_launch_rviz_cmd)

    # Add the actions to launch the camera and perception nodes, and RViz
    ld.add_action(OpaqueFunction(function=launch_nodes_withconfig))

    return ld
