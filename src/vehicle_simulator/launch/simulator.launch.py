import os

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from launch_ros.actions import Node

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    pkg_share = get_package_share_directory("vehicle_simulator")
    gazebo_share = get_package_share_directory("ros_gz_sim")

    world_file = f"{pkg_share}/worlds/road_world.sdf"
    urdf_file = f"{pkg_share}/urdf/vehicle.urdf"
    rviz_file = f"{pkg_share}/rviz/vehicle.rviz"
    models_path = f"{pkg_share}/models"

    resource_path = os.pathsep.join(
        filter(
            None,
            [
                models_path,
                os.environ.get("GZ_SIM_RESOURCE_PATH", "")
            ]
        )
    )

    with open(urdf_file, "r") as f:
        robot_description = f.read()

    return LaunchDescription([

        # Gazebo model search path
        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=resource_path
        ),

        # Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    gazebo_share,
                    "launch",
                    "gz_sim.launch.py"
                )
            ),
            launch_arguments={
                "gz_args": f"-r {world_file}"
            }.items()
        ),

        # ROS-Gazebo Bridge
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="ros_gz_bridge",
            arguments=[
                "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "/model/vehicle/pose@geometry_msgs/msg/Pose[gz.msgs.Pose",
                "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            ],
            output="screen"
        ),

        # Vehicle controller
        Node(
            package="vehicle_simulator",
            executable="vehicle_controller",
            name="vehicle_controller",
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "max_path_points": 2000,
                    "min_distance": 0.05
                }
            ]
        ),
        Node(
            package="vehicle_simulator",
            executable="vehicle_control_gui",
            name="vehicle_control_gui",
            output="screen"
        ),

        # Robot state publisher
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[
                {
                    "robot_description": robot_description,
                    "use_sim_time": True
                }
            ]
        ),
        
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_odom",
            arguments=[
                "--x", "0.0",
                "--y", "0.0",
                "--z", "0.0",
                "--roll", "0.0",
                "--pitch", "0.0",
                "--yaw", "0.0",
                "--frame-id", "map",
                "--child-frame-id", "odom"
            ],
            parameters=[
                {"use_sim_time": True}
            ],
            output="screen"
        ),

        # scene publisher
        Node(
            package="vehicle_simulator",
            executable="scene_publisher",
            name="scene_publisher",
            output="screen",
            parameters=[
                {"use_sim_time": True}
            ]
        ),

        # RViz2
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=[
                "-d",
                rviz_file
            ],
            parameters=[
                {"use_sim_time": True}
            ],
            output="screen"
        )

    ])
