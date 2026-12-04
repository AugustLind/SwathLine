"""Convert a single-beam Gazebo lidar scan to sensor_msgs/Range."""

import math


def scan_range(scan):
    """Return the first valid lidar measurement in meters, or None."""
    if not scan.ranges:
        return None
    distance = scan.ranges[0]
    if (
        not math.isfinite(distance)
        or distance < scan.range_min
        or distance > scan.range_max
    ):
        return None
    return distance


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan, Range

    class SimulatedRangeFinder(Node):
        def __init__(self):
            super().__init__("simulated_range_finder")
            self.declare_parameter("input_topic", "/range/down/scan")
            self.declare_parameter("output_topic", "/range/down")
            self.declare_parameter("frame_id", "lidar_sensor_link")
            self.frame_id = self.get_parameter("frame_id").value
            self.publisher = self.create_publisher(
                Range, self.get_parameter("output_topic").value, 10
            )
            self.subscription = self.create_subscription(
                LaserScan,
                self.get_parameter("input_topic").value,
                self.on_scan,
                10,
            )

        def on_scan(self, scan):
            distance = scan_range(scan)
            if distance is None:
                return
            message = Range()
            message.header = scan.header
            message.header.frame_id = self.frame_id
            message.radiation_type = Range.INFRARED
            message.field_of_view = 0.0
            message.min_range = scan.range_min
            message.max_range = scan.range_max
            message.range = distance
            self.publisher.publish(message)

    rclpy.init(args=args)
    node = SimulatedRangeFinder()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
