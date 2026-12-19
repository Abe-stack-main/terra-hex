#!/usr/bin/env python3
"""Publish RViz 2 bounding-box markers verifying the 0.50 m operating/stowed envelope."""

from pathlib import Path
import yaml

from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


class EnvelopeMarkerNode(Node):
    """Publishes wireframe and translucent bounding-box markers from the YAML config."""

    def __init__(self) -> None:
        super().__init__("terra_envelope_marker_node")
        self.declare_parameter("config_file", "")
        config_path = self.get_parameter("config_file").get_parameter_value().string_value
        if not config_path:
            raise ValueError("Parameter 'config_file' must point to dimensions YAML.")

        with Path(config_path).open("r", encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh)

        env = cfg["envelope"]
        self.max_x = float(env["max_x"])
        self.max_y = float(env["max_y"])
        self.max_z = float(env["max_z"])
        self.max_stowed_z = float(env["max_stowed_z"])

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "/terra/envelope_markers", qos)
        self.timer = self.create_timer(1.0, self._publish)
        self._publish()

    def _publish(self) -> None:
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()

        # 1. Translucent 0.50 x 0.50 x 0.50 m volume
        cube = Marker()
        cube.header.frame_id = "base_footprint"
        cube.header.stamp = now
        cube.ns = "envelope_volume"
        cube.id = 0
        cube.type = Marker.CUBE
        cube.action = Marker.ADD
        cube.pose.position.x = 0.0
        cube.pose.position.y = 0.0
        cube.pose.position.z = self.max_z / 2.0
        cube.pose.orientation.w = 1.0
        cube.scale.x = self.max_x
        cube.scale.y = self.max_y
        cube.scale.z = self.max_z
        cube.color.r = 0.1
        cube.color.g = 0.75
        cube.color.b = 0.95
        cube.color.a = 0.08
        arr.markers.append(cube)

        # 2. Wireframe edges of the 0.50 m cube
        hx = self.max_x / 2.0
        hy = self.max_y / 2.0
        hz = self.max_z
        wire = Marker()
        wire.header.frame_id = "base_footprint"
        wire.header.stamp = now
        wire.ns = "envelope_wireframe"
        wire.id = 1
        wire.type = Marker.LINE_LIST
        wire.action = Marker.ADD
        wire.pose.orientation.w = 1.0
        wire.scale.x = 0.004
        wire.color.r = 0.1
        wire.color.g = 0.85
        wire.color.b = 1.0
        wire.color.a = 0.85

        corners = [
            (-hx, -hy, 0.0), (hx, -hy, 0.0), (hx, hy, 0.0), (-hx, hy, 0.0),
            (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
        ]
        edges = [
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ]
        for a, b in edges:
            pa = Point(x=corners[a][0], y=corners[a][1], z=corners[a][2])
            pb = Point(x=corners[b][0], y=corners[b][1], z=corners[b][2])
            wire.points.extend([pa, pb])
        arr.markers.append(wire)

        # 3. Stowed height limit ring (0.42 m)
        stowed = Marker()
        stowed.header.frame_id = "base_footprint"
        stowed.header.stamp = now
        stowed.ns = "stowed_height_limit"
        stowed.id = 2
        stowed.type = Marker.LINE_STRIP
        stowed.action = Marker.ADD
        stowed.pose.orientation.w = 1.0
        stowed.scale.x = 0.003
        stowed.color.r = 1.0
        stowed.color.g = 0.65
        stowed.color.b = 0.1
        stowed.color.a = 0.9
        for px, py in [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy), (-hx, -hy)]:
            stowed.points.append(Point(x=px, y=py, z=self.max_stowed_z))
        arr.markers.append(stowed)

        self.pub.publish(arr)


def main() -> None:
    rclpy.init()
    node = EnvelopeMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
