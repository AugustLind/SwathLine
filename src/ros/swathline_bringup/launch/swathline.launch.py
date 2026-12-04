"""Launch SwathLine so it is ready to accept a mission via /swathline_mission_node/start_search."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from swathline_bringup.camera_source import (
    load_camera_config,
    select_camera_source,
    select_depth_topics,
)

# Repo-root config/, as bind-mounted in swathline_sim (see config/docker/compose.yaml).
DEFAULT_PARAMS = "/workspace/config/ros/swathline.yaml"
OBSTACLE_VOXEL_SIZE = 0.12


def launch_fsm(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    camera = load_camera_config(params_file)
    source, _, _ = select_camera_source(camera)
    avoidance_enabled = source == "sim" and select_depth_topics(camera) is not None
    return [
        Node(
            package="swathline_mission",
            executable="swathline_mission_node",
            name="swathline_mission_node",
            output="screen",
            parameters=[
                params_file,
                {
                    "avoidance_enabled": avoidance_enabled,
                    "obstacle_voxel_size": OBSTACLE_VOXEL_SIZE,
                },
            ],
            arguments=["--ros-args", "--log-level", LaunchConfiguration("log_level")],
        )
    ]


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    log_level = LaunchConfiguration("log_level")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=DEFAULT_PARAMS,
                description="Full path to the parameter file for the drone nodes",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="Logging level for the drone nodes",
            ),
            OpaqueFunction(function=launch_fsm),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("swathline_bringup"),
                            "launch",
                            "camera.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "params_file": params_file,
                    "log_level": log_level,
                    "obstacle_voxel_size": str(OBSTACLE_VOXEL_SIZE),
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("swathline_bringup"),
                            "launch",
                            "range_finder.launch.py",
                        ]
                    )
                ),
                launch_arguments={"params_file": params_file}.items(),
            ),
        ]
    )
