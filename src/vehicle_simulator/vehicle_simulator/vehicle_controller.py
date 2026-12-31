import math
import threading
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped

from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Path

class VehicleControlGUI:

    def __init__(self, root):

        self.root_ = root
        self.root_.title("Vehicle Controller")
        self.root_.geometry("350x320")
        self.root_.resizable(False, False)

        # Parameters
        self.speed_ = 0.0
        self.steering_angle_ = 0.0

        # Step values
        self.speed_step_ = 0.5
        self.steering_step_ = 0.05

        # Limits
        self.min_speed_ = 0.0
        self.max_speed_ = 10.0

        self.min_steering_ = -0.5
        self.max_steering_ = 0.5

        # GUI variables
        self.speed_var_ = tk.StringVar()
        self.steering_var_ = tk.StringVar()
        self.status_var_ = tk.StringVar(value="Ready")

        self.create_widgets()
        self.update_display()

        self.root_.protocol(
            "WM_DELETE_WINDOW",
            self.on_close
        )

        return


    def create_widgets(self):

        # Current values
        status_frame = ttk.LabelFrame(
            self.root_,
            text="Vehicle Status",
            padding=10
        )
        status_frame.pack(
            fill="x",
            padx=15,
            pady=10
        )

        ttk.Label(
            status_frame,
            textvariable=self.speed_var_,
            font=("Arial", 14)
        ).pack(pady=5)

        ttk.Label(
            status_frame,
            textvariable=self.steering_var_,
            font=("Arial", 14)
        ).pack(pady=5)

        # Speed control
        speed_frame = ttk.LabelFrame(
            self.root_,
            text="Speed Control",
            padding=10
        )
        speed_frame.pack(
            fill="x",
            padx=15,
            pady=5
        )

        self.accel_button_ = ttk.Button(
            speed_frame,
            text="Accel (+)",
            command=self.accel
        )
        self.accel_button_.pack(
            side="left",
            expand=True,
            fill="x",
            padx=5
        )

        self.brake_button_ = ttk.Button(
            speed_frame,
            text="Brake (-)",
            command=self.brake
        )
        self.brake_button_.pack(
            side="left",
            expand=True,
            fill="x",
            padx=5
        )

        # Steering control
        steering_frame = ttk.LabelFrame(
            self.root_,
            text="Steering Control",
            padding=10
        )
        steering_frame.pack(
            fill="x",
            padx=15,
            pady=5
        )

        self.left_button_ = ttk.Button(
            steering_frame,
            text="Left",
            command=self.turn_left
        )
        self.left_button_.pack(
            side="left",
            expand=True,
            fill="x",
            padx=5
        )

        self.right_button_ = ttk.Button(
            steering_frame,
            text="Right",
            command=self.turn_right
        )
        self.right_button_.pack(
            side="left",
            expand=True,
            fill="x",
            padx=5
        )

        # Connection status
        ttk.Label(
            self.root_,
            textvariable=self.status_var_,
            wraplength=320
        ).pack(pady=10)

        self.set_buttons_enabled(True)

        return

    def set_buttons_enabled(self, enabled):

        state = "normal" if enabled else "disabled"

        for button in (
            self.accel_button_,
            self.brake_button_,
            self.left_button_,
            self.right_button_
        ):
            button.configure(state=state)

        return

    def update_display(self):

        self.speed_var_.set(
            f"Speed: {self.speed_:.2f} m/s"
        )

        self.steering_var_.set(
            f"Steering: {self.steering_angle_:.2f} rad"
        )

        return

    def accel(self):
        new_speed = min(
            self.speed_ + self.speed_step_, # type: ignore
            self.max_speed_
        )
        self.speed_ = new_speed
        self.update_display()

        return

    def brake(self):

        new_speed = max(
            self.speed_ - self.speed_step_, # type: ignore
            self.min_speed_
        )
        self.speed_ = new_speed
        self.update_display()

        return

    def turn_left(self):

        new_angle = min(
            self.steering_angle_ + self.steering_step_, # type: ignore
            self.max_steering_
        )
        self.steering_angle_ = new_angle
        self.update_display()

        return

    def turn_right(self):

        new_angle = max(
            self.steering_angle_ - self.steering_step_, # type: ignore
            self.min_steering_
        )
        self.steering_angle_ = new_angle
        self.update_display()

        return

    def on_close(self):
        self.root_.destroy()
        return

class VehicleController(Node):

    def __init__(self, gui_win:VehicleControlGUI):

        super().__init__("vehicle_controller")

        self.gui_win_ = gui_win

        # Parameters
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
            if param.name == 'wheelbase':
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

        speed = self.gui_win_.speed_
        steering = self.gui_win_.steering_angle_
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

    # GUI作成
    root = tk.Tk()
    app = VehicleControlGUI(root)

    # ROSノード作成
    rclpy.init(args=args)
    node = VehicleController(app)
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    root.mainloop()

    return


if __name__ == '__main__':
    main()
