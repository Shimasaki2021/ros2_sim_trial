import os

import rclpy
from rclpy.node import Node

from visualization_msgs.msg import Marker

from ament_index_python.packages import (
    get_package_share_directory
)

from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    ReliabilityPolicy
)


class ScenePublisher(Node):

    def __init__(self):

        super().__init__("scene_publisher")

        # Package directory
        pkg_share = get_package_share_directory("vehicle_simulator")

        # DAE file
        mesh_file = f"{pkg_share}/models/road/meshes/road_sample3.dae"
        mesh_uri = "file://" + mesh_file

        # QoS
        qos = QoSProfile(depth=1)

        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.publisher_ = self.create_publisher(
            Marker,
            "/road_marker",
            qos
        )

        # Marker
        self.marker_ = Marker()

        self.marker_.header.frame_id = "map"
        self.marker_.ns = "road"
        self.marker_.id = 0
        self.marker_.type = Marker.MESH_RESOURCE
        self.marker_.action = Marker.ADD
        self.marker_.mesh_resource = mesh_uri
        self.marker_.mesh_use_embedded_materials = True

        # Position
        self.marker_.pose.position.x = 0.0
        self.marker_.pose.position.y = 0.0
        self.marker_.pose.position.z = 0.0

        # Orientation
        self.marker_.pose.orientation.x = 0.0
        self.marker_.pose.orientation.y = 0.0
        self.marker_.pose.orientation.z = 0.0
        self.marker_.pose.orientation.w = 1.0

        # Scale
        self.marker_.scale.x = 1.0
        self.marker_.scale.y = 1.0
        self.marker_.scale.z = 1.0

        # Color
        self.marker_.color.r = 1.0
        self.marker_.color.g = 1.0
        self.marker_.color.b = 1.0
        self.marker_.color.a = 1.0

        # Infinite lifetime
        self.marker_.lifetime.sec = 0
        self.marker_.lifetime.nanosec = 0

        # Publish once
        self.timer_ = self.create_timer(
            1.0,
            self.publish_marker
        )
        return

    def publish_marker(self):

        self.marker_.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(self.marker_)
        return


def main(args=None):

    rclpy.init(args=args)

    node = ScenePublisher()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
