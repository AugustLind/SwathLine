"""Exercise projection with real ROS messages, including padded/endian images."""

import struct
from array import array

import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Header
from swathline_bringup.depth_obstacles import depth_cloud


def messages(values, *, bigendian=False, padding=0):
    height, width = np.shape(values)
    header = Header(frame_id="camera_link")
    header.stamp.sec = 42
    header.stamp.nanosec = 123
    info = CameraInfo(header=header, width=width, height=height)
    info.k = [2.0, 0.0, 1.0, 0.0, 2.0, 1.0, 0.0, 0.0, 1.0]
    data = b"".join(
        struct.pack((">" if bigendian else "<") + "f" * width, *row) + b"\x00" * padding
        for row in values
    )
    image = Image(
        header=header,
        width=width,
        height=height,
        encoding="32FC1",
        is_bigendian=int(bigendian),
        step=4 * width + padding,
        data=array("B", data),
    )
    return image, info


@pytest.mark.parametrize("bigendian,padding", [(False, 0), (True, 8)])
def test_fixed_plane_projects_to_physical_camera_axes(bigendian, padding):
    image, info = messages(
        [[2.0, 2.0], [2.0, 2.0]], bigendian=bigendian, padding=padding
    )
    cloud = depth_cloud(image, info)
    np.testing.assert_array_equal(
        read_points_numpy(cloud),
        [[2, 1, 1], [2, 0, 1], [2, 1, 0], [2, 0, 0]],
    )
    assert cloud.header == image.header
    assert cloud.width == 4
    assert cloud.is_dense


def test_invalid_and_out_of_range_depth_is_excluded():
    image, info = messages(
        [[float("nan"), float("inf"), -float("inf"), -1, 0, 0.1, 20, 3]]
    )
    cloud = depth_cloud(image, info)
    np.testing.assert_array_equal(read_points_numpy(cloud), [[3, -9, 1.5]])


def test_empty_view_publishes_timestamped_empty_cloud():
    image, info = messages([[float("inf"), float("nan")]])
    cloud = depth_cloud(image, info)
    assert cloud.width == 0
    assert len(cloud.data) == 0
    assert cloud.header == image.header
    assert cloud.point_step == 12


def test_noisy_measurements_are_preserved_without_smoothing():
    image, info = messages([[1.93, 2.08, 2.01]])
    points = read_points_numpy(depth_cloud(image, info))
    np.testing.assert_array_equal(
        points[:, 0], np.array([1.93, 2.08, 2.01], dtype="f4")
    )


@pytest.mark.parametrize(
    "fault", ["stamp", "frame", "dimensions", "focal", "encoding", "stride", "data"]
)
def test_incompatible_input_is_rejected(fault):
    image, info = messages([[2.0]])
    # ROS constructors retain the supplied Header object; separate before mutation.
    info.header = Header(frame_id="camera_link", stamp=image.header.stamp)
    if fault == "stamp":
        info.header = Header(frame_id="camera_link")
    elif fault == "frame":
        info.header.frame_id = "rgb"
    elif fault == "dimensions":
        info.width = 2
    elif fault == "focal":
        info.k[0] = 0.0
    elif fault == "encoding":
        image.encoding = "16UC1"
    elif fault == "stride":
        image.step = 0
    else:
        image.data = array("B")
    with pytest.raises(ValueError):
        depth_cloud(image, info)


def test_configured_depth_limits_include_endpoints():
    image, info = messages([[1, 2, 3, 4]])
    points = read_points_numpy(depth_cloud(image, info, 2.0, 3.0))
    np.testing.assert_array_equal(points[:, 0], [2, 3])


def test_voxel_cloud_collapses_points_within_the_clearance_inflation():
    image, info = messages([[2.0, 2.01, 2.02]])
    info.k = [100.0, 0.0, 3.0, 0.0, 100.0, 1.0, 0.0, 0.0, 1.0]
    dense = read_points_numpy(depth_cloud(image, info))
    compact = depth_cloud(image, info, voxel_size=0.12)
    assert compact.header == image.header
    assert compact.width == 1
    centers = read_points_numpy(compact)
    assert np.all(np.linalg.norm(dense - centers, axis=1) <= np.sqrt(3) * 0.06)
