from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from swathline_bringup.camera_source import (
    load_camera_config,
    select_camera_source,
    select_depth_topics,
)

DEFAULT_PARAMS = "/workspace/config/ros/swathline.yaml"


def launch_camera(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    camera = load_camera_config(params_file)
    source, image_topic, info_topic = select_camera_source(camera)
    log_level = LaunchConfiguration("log_level").perform(context)

    if source == "disabled":
        return []
    if source == "sim":
        depth = select_depth_topics(camera)
        depth_arguments = []
        depth_remappings = []
        depth_nodes = []
        if depth:
            depth_image, depth_info = depth
            depth_arguments = [
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                f"{depth_image}@sensor_msgs/msg/Image[gz.msgs.Image",
                f"{depth_info}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ]
            depth_remappings = [
                (depth_image, "/camera/depth/image_raw"),
                (depth_info, "/camera/depth/camera_info"),
            ]
            depth_nodes = [
                Node(
                    package="swathline_bringup",
                    executable="depth_obstacles",
                    name="depth_obstacles",
                    output="screen",
                    parameters=[
                        params_file,
                        {
                            "reliable_camera_input": True,
                            "voxel_size": ParameterValue(
                                LaunchConfiguration("obstacle_voxel_size"),
                                value_type=float,
                            ),
                        },
                    ],
                    arguments=["--ros-args", "--log-level", log_level],
                )
            ]
        return [
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="camera_bridge",
                output="screen",
                arguments=[
                    f"{image_topic}@sensor_msgs/msg/Image[gz.msgs.Image",
                    f"{info_topic}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                    *depth_arguments,
                    "--ros-args",
                    "--log-level",
                    log_level,
                ],
                remappings=[
                    (image_topic, "/camera/image_raw"),
                    (info_topic, "/camera/camera_info"),
                    *depth_remappings,
                ],
            ),
            *depth_nodes,
        ]
    if source == "hardware":
        return [
            Node(
                package="v4l2_camera",
                executable="v4l2_camera_node",
                name="camera_node",
                output="screen",
                parameters=[params_file],
                arguments=["--ros-args", "--log-level", log_level],
                remappings=[
                    ("image_raw", "/camera/image_raw"),
                    ("camera_info", "/camera/camera_info"),
                ],
            )
        ]
    raise AssertionError(f"validated camera source is not handled: {source}")


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=DEFAULT_PARAMS),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument("obstacle_voxel_size", default_value="0.0"),
            OpaqueFunction(function=launch_camera),
        ]
    )
