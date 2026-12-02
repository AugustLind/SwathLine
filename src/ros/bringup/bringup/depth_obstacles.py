"""Project the forward Gazebo depth sensor into its physical camera_link frame."""

import math

import numpy as np
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32


def depth_cloud(image, info, min_depth=0.2, max_depth=19.1):
    """Return measured XYZ points; reject incompatible images/calibration.

    The #21 bridge labels optical depth as camera_link, whose physical axes
    are forward, left, up. Preserve the image header and axial depth exactly.
    """
    if image.header != info.header or image.header.frame_id != "camera_link":
        raise ValueError("depth and calibration need matching camera_link headers")
    if image.encoding != "32FC1":
        raise ValueError("depth image must use 32FC1 meters")
    if (image.width, image.height) != (info.width, info.height):
        raise ValueError("depth and calibration dimensions differ")
    fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
    if not all(math.isfinite(x) for x in (fx, fy, cx, cy)) or min(fx, fy) <= 0:
        raise ValueError("depth calibration needs finite, positive focal lengths")
    if not (0 < min_depth <= max_depth and math.isfinite(max_depth)):
        raise ValueError("depth limits must be finite, positive, and ordered")
    if image.step < image.width * 4 or len(image.data) != image.step * image.height:
        raise ValueError("depth image has invalid stride or data length")

    depth = np.ndarray(
        (image.height, image.width),
        dtype=">f4" if image.is_bigendian else "<f4",
        buffer=image.data,
        strides=(image.step, 4),
    )
    rows, columns = np.nonzero(
        np.isfinite(depth) & (depth >= min_depth) & (depth <= max_depth)
    )
    z = depth[rows, columns]
    points = np.column_stack((z, -(columns - cx) * z / fx, -(rows - cy) * z / fy))
    cloud = create_cloud_xyz32(image.header, points.astype(np.float32))
    cloud.is_dense = True
    return cloud


def main(args=None):
    import message_filters
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2

    class DepthObstacles(Node):
        def __init__(self):
            super().__init__("depth_obstacles")
            self.declare_parameter("min_depth", 0.2)
            self.declare_parameter("max_depth", 19.1)
            self.min_depth = self.get_parameter("min_depth").value
            self.max_depth = self.get_parameter("max_depth").value
            if not (
                0 < self.min_depth <= self.max_depth and math.isfinite(self.max_depth)
            ):
                raise ValueError("depth limits must be finite, positive, and ordered")
            self.publisher = self.create_publisher(
                PointCloud2, "/camera/depth/obstacles", qos_profile_sensor_data
            )
            self.image = message_filters.Subscriber(
                self,
                Image,
                "/camera/depth/image_raw",
                qos_profile=qos_profile_sensor_data,
            )
            self.info = message_filters.Subscriber(
                self,
                CameraInfo,
                "/camera/depth/camera_info",
                qos_profile=qos_profile_sensor_data,
            )
            self.synchronizer = message_filters.TimeSynchronizer(
                [self.image, self.info], 10
            )
            self.synchronizer.registerCallback(self.on_depth)

        def on_depth(self, image, info):
            try:
                cloud = depth_cloud(image, info, self.min_depth, self.max_depth)
            except ValueError as error:
                self.get_logger().warning(str(error), throttle_duration_sec=5.0)
                return
            self.publisher.publish(cloud)

    rclpy.init(args=args)
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
