"""Launch the optional simulated range finder."""

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from swathline_bringup.camera_source import select_range_source

DEFAULT_PARAMS = "/workspace/config/ros/swathline.yaml"


def launch_range_finder(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    with open(params_file, encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}
    settings = config.get("range_finder", {}).get("ros__parameters", {})
    gz_topic = select_range_source(settings)
    if gz_topic is None:
        return []
    return [
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="range_finder_bridge",
            output="screen",
            arguments=[f"{gz_topic}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
            remappings=[(gz_topic, "/range/down/scan")],
        ),
        Node(
            package="swathline_bringup",
            executable="simulated_range_finder",
            name="simulated_range_finder",
            output="screen",
            parameters=[
                {
                    "input_topic": "/range/down/scan",
                    "output_topic": settings.get("output_topic", "/range/down"),
                    "frame_id": settings["frame_id"],
                }
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=DEFAULT_PARAMS),
            OpaqueFunction(function=launch_range_finder),
        ]
    )
