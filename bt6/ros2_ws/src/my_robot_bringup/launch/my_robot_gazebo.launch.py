"""Launch mô phỏng robot trong Gazebo Harmonic (ROS 2 Jazzy).

Kiến trúc:
    robot_state_publisher -> /robot_description
    ros_gz_sim create     -> spawn my_robot + practice_box
    ros_gz_bridge         -> clock, cmd_vel, odom, tf, joint_states, scan, camera_info
    ros_gz_image          -> image_bridge cho /camera/image_raw
    spawner               -> arm_controller, gripper_controller (gz_ros2_control)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory("my_robot_description")
    pkg_bringup = get_package_share_directory("my_robot_bringup")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world_arg = DeclareLaunchArgument(
        "world",
        default_value=os.path.join(pkg_bringup, "worlds", "final_project.world"),
        description="Full path to Gazebo Harmonic world file",
    )

    # Robot State Publisher
    xacro_file = os.path.join(pkg_description, "urdf", "my_robot.urdf.xacro")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    # Gazebo Harmonic (gz sim)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={
            "gz_args": ["-r -v 3 ", LaunchConfiguration("world")],
            "on_exit_shutdown": "true",
        }.items(),
    )

    # Cầu nối topic ROS 2 <-> Gazebo Transport
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
    )
    image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/camera/image_raw"],
        output="screen",
    )

    # Spawn robot (đọc URDF từ topic /robot_description)
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "my_robot",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            "0.1",
        ],
    )

    # Spawn practice box (vật màu đỏ để minh họa gắp)
    spawn_box = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name",
            "practice_box",
            "-file",
            os.path.join(pkg_description, "urdf", "practice_box.sdf"),
            "-x",
            "0.7",
            "-y",
            "0.0",
            "-z",
            "0.1",
        ],
    )

    # Controller spawner (gz_ros2_control). /joint_states đã do bridge đảm nhiệm nên
    # không cần joint_state_broadcaster.
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller"],
        output="screen",
    )
    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller"],
        output="screen",
    )

    return LaunchDescription(
        [
            world_arg,
            node_robot_state_publisher,
            gazebo,
            bridge,
            image_bridge,
            spawn_robot,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_robot,
                    on_exit=[spawn_box, arm_controller_spawner, gripper_controller_spawner],
                )
            ),
        ]
    )
