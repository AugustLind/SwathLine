import pytest
from swathline_bringup.camera_source import (
    select_camera_source,
    select_depth_topics,
    select_range_source,
)


def test_rgb_only_config_remains_supported():
    assert select_depth_topics({}) is None


def test_depth_requires_image_and_its_own_calibration():
    config = {
        "gz_depth_image_topic": "/depth_camera",
        "gz_depth_camera_info_topic": "/camera_info",
    }
    assert select_depth_topics(config) == ("/depth_camera", "/camera_info")
    for key, value in config.items():
        with pytest.raises(ValueError, match="Sim depth camera requires"):
            select_depth_topics({key: value})
        with pytest.raises(ValueError, match="Sim depth camera requires"):
            select_depth_topics({**config, key: ""})


def test_disabled_camera_selects_no_topics():
    assert select_camera_source({}) == ("disabled", None, None)


def test_hardware_camera_selects_no_gazebo_topics():
    assert select_camera_source({"camera_source": "hardware"}) == (
        "hardware",
        None,
        None,
    )


def test_sim_camera_requires_both_topics_and_returns_them():
    config = {
        "camera_source": "sim",
        "gz_image_topic": "/camera/image",
        "gz_camera_info_topic": "/camera/info",
    }
    assert select_camera_source(config) == ("sim", "/camera/image", "/camera/info")


@pytest.mark.parametrize(
    "config",
    [
        {"camera_source": "sim"},
        {"camera_source": "sim", "gz_image_topic": "/camera/image"},
        {"camera_source": "sim", "gz_camera_info_topic": "/camera/info"},
        {
            "camera_source": "sim",
            "gz_image_topic": "",
            "gz_camera_info_topic": "/camera/info",
        },
    ],
)
def test_sim_camera_requires_nonempty_topics(config):
    with pytest.raises(ValueError, match="gz_image_topic and gz_camera_info_topic"):
        select_camera_source(config)


def test_unknown_camera_source_has_clear_error():
    with pytest.raises(ValueError, match="Unknown camera_source 'usb'; expected"):
        select_camera_source({"camera_source": "usb"})


def test_range_finder_defaults_enabled_and_requires_gazebo_topic_and_frame():
    with pytest.raises(ValueError, match="requires gz_topic"):
        select_range_source({})
    assert select_range_source({"enabled": False}) is None
    with pytest.raises(ValueError, match="requires frame_id"):
        select_range_source({"gz_topic": "/range"})
    assert (
        select_range_source({"gz_topic": "/range", "frame_id": "lidar_sensor_link"})
        == "/range"
    )
