#!/usr/bin/env python3
"""Drop all-non-finite PointCloud2 frames emitted under headless VMware SVGA3D."""

import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class PointCloudValidFilter(Node):
    """Republish PointCloud2 messages that contain at least one finite point."""

    def __init__(self) -> None:
        super().__init__("pointcloud_valid_filter")
        self._pub = self.create_publisher(
            PointCloud2, "/livox/lidar/points", qos_profile_sensor_data
        )
        self._sub = self.create_subscription(
            PointCloud2, "/livox/lidar/points_raw", self._on_cloud, qos_profile_sensor_data
        )

    def _on_cloud(self, msg: PointCloud2) -> None:
        step = msg.point_step
        data = msg.data
        limit = len(data) - 11
        if step < 12 or limit <= 0:
            return

        stride = step * 16
        for offset in range(0, limit, stride):
            x, y, z = struct.unpack_from("fff", data, offset)
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                self._pub.publish(msg)
                return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointCloudValidFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
