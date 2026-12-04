"""Camera source configuration validation for swathline_bringup."""

import yaml


def load_camera_config(params_file):
    """Read the shared camera configuration used by both launch files."""
    with open(params_file, encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}
    return config.get("camera_bringup", {}).get("ros__parameters", {})


def select_camera_source(camera):
    """Return the configured source and its required Gazebo topics."""
    source = camera.get("camera_source", "disabled")
    if source == "disabled" or source == "hardware":
        return source, None, None
    if source == "sim":
        image_topic = camera.get("gz_image_topic")
        info_topic = camera.get("gz_camera_info_topic")
        if not image_topic or not info_topic:
            raise ValueError(
                "Sim camera requires gz_image_topic and gz_camera_info_topic"
            )
        return source, image_topic, info_topic
    raise ValueError(
        f"Unknown camera_source {source!r}; expected disabled, sim, or hardware"
    )


def select_depth_topics(camera):
    """Allow existing RGB-only configs; require both depth topics when supplied."""
    image = camera.get("gz_depth_image_topic")
    info = camera.get("gz_depth_camera_info_topic")
    if image is None and info is None:
        return None
    if not image or not info:
        raise ValueError(
            "Sim depth camera requires gz_depth_image_topic and "
            "gz_depth_camera_info_topic"
        )
    return image, info


def select_range_source(range_finder):
    """Return the configured Gazebo range topic, or None when disabled."""
    if not range_finder.get("enabled", True):
        return None
    topic = range_finder.get("gz_topic")
    if not topic:
        raise ValueError("Enabled range finder requires gz_topic")
    if not range_finder.get("frame_id"):
        raise ValueError("Enabled range finder requires frame_id")
    return topic
