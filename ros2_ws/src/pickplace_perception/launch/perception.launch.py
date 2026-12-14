# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def find_image(image, data_dir):
    """Return the path of a sample image given by name (six_objects, four_objects), or of an own image."""
    path = os.path.expanduser(image)
    if os.path.isfile(path):
        return os.path.abspath(path)
    sample = os.path.join(data_dir, image if image.endswith(".jpg") else image + ".jpg")
    return sample if os.path.isfile(sample) else path  # camera_node reports a missing image


def launch_nodes_withconfig(context, *args, **kwargs):

    package_dir = get_package_share_directory("pickplace_perception")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    config = LaunchConfiguration("config")
    launch_viewer = LaunchConfiguration("launch_viewer")
    image_path = find_image(LaunchConfiguration("image").perform(context), os.path.join(package_dir, "data"))
    prefix = namespace.perform(context).strip("/")
    annotated_topic = f"/{prefix}/annotated_image" if prefix else "/annotated_image"

    camera_node = Node(
        package="pickplace_perception",
        executable="camera_node.py",
        name="camera_node",
        namespace=namespace,
        output="screen",
        parameters=[config, {"source": LaunchConfiguration("source"), "image_path": image_path}],
    )

    perception_node = Node(
        package="pickplace_perception",
        executable="perception_node.py",
        name="perception_node",
        namespace=namespace,
        output="screen",
        parameters=[config, {"method": LaunchConfiguration("method")}],
    )

    viewer_node = Node(
        condition=IfCondition(launch_viewer),
        package="rqt_image_view",
        executable="rqt_image_view",
        name="annotated_image_viewer",
        arguments=[annotated_topic],
        output="screen",
    )

    return [camera_node, perception_node, viewer_node]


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

    declare_launch_viewer_cmd = DeclareLaunchArgument(
        "launch_viewer",
        default_value="false",
        description="Show annotated_image in rqt_image_view",
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_source_cmd)
    ld.add_action(declare_image_cmd)
    ld.add_action(declare_method_cmd)
    ld.add_action(declare_config_cmd)
    ld.add_action(declare_launch_viewer_cmd)

    # Add the actions to launch the camera and perception nodes
    ld.add_action(OpaqueFunction(function=launch_nodes_withconfig))

    return ld
