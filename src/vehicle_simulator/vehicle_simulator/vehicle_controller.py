import math

import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped

from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Path

class VehicleController(Node):

    def __init__(self):

        super().__init__("vehicle_controller")

        # Parameters
        self.declare_parameter("speed", 0.0)
        self.declare_parameter("steering_angle", 0.0)
        self.declare_parameter("wheelbase", 2.5)
        self.declare_parameter("max_path_points", 2000)
        self.declare_parameter("min_distance", 0.05)

        self.max_path_points_ = max(
            1,
            int(self.get_parameter("max_path_points").value) # type: ignore
        )

        self.min_distance_ = max(
            0.0,
            float(self.get_parameter("min_distance").value) # type: ignore
        )

        # Publisher
        self.cmd_pub_ = self.create_publisher(
            Twist,
            "/cmd_vel",
            10
        )
        self.path_pub_ = self.create_publisher(
            Path,
            "/vehicle_path",
            10
        )
        self.tf_broadcaster_ = TransformBroadcaster(self)

        # Gazebo actual pose subscriber
        self.pose_sub_ = self.create_subscription(
            Pose,
            "/model/vehicle/pose",
            self.pose_callback,
            10
        )
        self.path_ = Path()
        self.path_.header.frame_id = "map"

        # Parameter callback
        self.add_on_set_parameters_callback(
            self.parameter_callback
        )

        # 20 Hz control
        self.timer_ = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info("Vehicle Controller Started")

        return

    def parameter_callback(self, params):

        result = SetParametersResult()
        result.successful = True

        for param in params:

            if param.name == 'speed':
                if not math.isfinite(param.value):
                    result.successful = False
                    result.reason = 'Invalid speed'
                    return result

            elif param.name == 'steering_angle':
                if not math.isfinite(param.value) or \
                        abs(param.value) > 0.5:
                    result.successful = False
                    result.reason = 'Invalid steering angle'
                    return result

            elif param.name == 'wheelbase':
                if not math.isfinite(param.value) or \
                        param.value <= 0.0:
                    result.successful = False
                    result.reason = 'Invalid wheelbase'
                    return result

        return result

    def pose_callback(self, msg):
        # -------------------
        #   pose TF 
        # -------------------
        transform = TransformStamped()

        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = msg.position.x
        transform.transform.translation.y = msg.position.y
        transform.transform.translation.z = msg.position.z
        transform.transform.rotation = msg.orientation

        self.tf_broadcaster_.sendTransform(transform)

        # -------------------
        #   vehicle path 
        # -------------------
        # Ignore small movements
        if self.path_.poses:
            last = self.path_.poses[-1].pose.position # type: ignore

            dx = msg.position.x - last.x
            dy = msg.position.y - last.y
            dz = msg.position.z - last.z
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)

            if distance < self.min_distance_:
                return

        # Create PoseStamped
        pose = PoseStamped()

        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "map"
        pose.pose = msg

        # Append actual pose
        self.path_.poses.append(pose) # type: ignore

        # Limit path length
        self.path_.poses = self.path_.poses[ # type: ignore
            -self.max_path_points_:
        ]

        # Update header
        self.path_.header.stamp = pose.header.stamp

        # Publish
        self.path_pub_.publish(self.path_)
        return

    def control_loop(self):

        speed = self.get_parameter("speed").value
        steering = self.get_parameter("steering_angle").value
        wheelbase = self.get_parameter("wheelbase").value

        if (speed is not None) and (steering is not None) and (wheelbase is not None):

            # Bicycle model
            angular_velocity = (speed / wheelbase) * math.tan(steering) 

            msg = Twist()
            msg.linear.x = float(speed) 
            msg.angular.z = float(angular_velocity)

            self.cmd_pub_.publish(msg)

        return


def main(args=None):

    rclpy.init(args=args)

    node = VehicleController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
