import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient


class VehicleControlGUI:

    def __init__(self, root):

        self.root_ = root
        self.root_.title("Vehicle Controller")
        self.root_.geometry("350x320")
        self.root_.resizable(False, False)

        # ROS 2
        rclpy.init()

        self.node_ = Node("vehicle_control_gui")

        self.param_client_ = AsyncParameterClient(
            self.node_,
            "/vehicle_controller"
        )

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
        self.status_var_ = tk.StringVar(
            value="Connecting to vehicle_controller..."
        )

        self.create_widgets()
        self.update_display()

        # Pending ROS request
        self.pending_future_ = None
        self.pending_values_ = None
        self.initialized_ = False

        self.root_.protocol(
            "WM_DELETE_WINDOW",
            self.on_close
        )

        # Process ROS events without blocking Tkinter
        self.root_.after(50, self.process_ros)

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

        self.set_buttons_enabled(False)

    def set_buttons_enabled(self, enabled):

        state = "normal" if enabled else "disabled"

        for button in (
            self.accel_button_,
            self.brake_button_,
            self.left_button_,
            self.right_button_
        ):
            button.configure(state=state)

    def update_display(self):

        self.speed_var_.set(
            f"Speed: {self.speed_:.2f} m/s"
        )

        self.steering_var_.set(
            f"Steering: {self.steering_angle_:.2f} rad"
        )

    def accel(self):
        new_speed = min(
            self.speed_ + self.speed_step_, # type: ignore
            self.max_speed_
        )

        self.set_parameter("speed", new_speed)

    def brake(self):

        new_speed = max(
            self.speed_ - self.speed_step_, # type: ignore
            self.min_speed_
        )

        self.set_parameter("speed", new_speed)

    def turn_left(self):

        new_angle = min(
            self.steering_angle_ + self.steering_step_, # type: ignore
            self.max_steering_
        )

        self.set_parameter(
            "steering_angle",
            new_angle
        )

    def turn_right(self):

        new_angle = max(
            self.steering_angle_ - self.steering_step_, # type: ignore
            self.min_steering_
        )

        self.set_parameter(
            "steering_angle",
            new_angle
        )

    def set_parameter(self, name, value):

        if self.pending_future_ is not None:
            return

        param = Parameter(
            name,
            Parameter.Type.DOUBLE,
            float(value)
        )

        self.pending_future_ = (
            self.param_client_.set_parameters([param])
        )

        self.pending_values_ = (name, value)

        self.set_buttons_enabled(False)
        self.status_var_.set("Updating parameter...")

    def process_ros(self):

        if not rclpy.ok():
            return

        rclpy.spin_once(
            self.node_,
            timeout_sec=0.0
        )

        # Wait for parameter service
        if not self.initialized_:

            if self.param_client_.services_are_ready():

                if self.pending_future_ is None:
                    self.pending_future_ = (
                        self.param_client_.get_parameters(
                            ["speed", "steering_angle"]
                        )
                    )
                    self.pending_values_ = "initial"

            else:
                self.status_var_.set(
                    "Waiting for vehicle_controller..."
                )

        # Handle completed request
        if (
            self.pending_future_ is not None
            and self.pending_future_.done()
        ):

            try:
                result = self.pending_future_.result()

                if self.pending_values_ == "initial":

                    values = result.values # type: ignore

                    self.speed_ = values[0].double_value
                    self.steering_angle_ = (
                        values[1].double_value
                    )

                    self.initialized_ = True
                    self.status_var_.set("Connected")

                else:

                    name, value = self.pending_values_ # type: ignore

                    if (
                        result.results # type: ignore
                        and result.results[0].successful # type: ignore
                    ):

                        if name == "speed":
                            self.speed_ = value

                        elif name == "steering_angle":
                            self.steering_angle_ = value

                        self.status_var_.set("Updated")

                    else:
                        self.status_var_.set(
                            "Parameter update rejected"
                        )

                self.update_display()

            except Exception as e:

                self.status_var_.set(
                    f"ROS error: {e}"
                )

            finally:

                self.pending_future_ = None
                self.pending_values_ = None

                self.set_buttons_enabled(
                    self.initialized_
                )

        self.root_.after(50, self.process_ros)

    def on_close(self):

        self.node_.destroy_node()
        rclpy.shutdown()
        self.root_.destroy()


def main():

    root = tk.Tk()

    app = VehicleControlGUI(root)

    root.mainloop()


if __name__ == "__main__":
    main()
