from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]

    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", [str(root / "worlds/indoor_layout_"), LaunchConfiguration("layout"), ".sdf"]],
        output="screen",
    )

    robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "group6_indoor",
            "-name", "junhui_robot",
            "-file", str(root / "models/robot_rotation_test.sdf"),
            "-x", "-3.5", "-y", "-2.5", "-z", "0.03",
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ],
        output="screen",
    )

    detector = ExecuteProcess(
        cmd=[
            "python3", str(root / "scripts/marker_detector.py"),
            "--ros-args", "-p", "use_sim_time:=true",
        ],
        output="screen",
    )


    lidar_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lidar_static_tf",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0.29",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "base_link",
            "--child-frame-id", "junhui_robot/base_link/lidar",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )


    camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_static_tf",
        arguments=[
            "--x", "0.18", "--y", "0", "--z", "0.24",
            "--roll", "-1.57079632679",
            "--pitch", "0",
            "--yaw", "-1.57079632679",
            "--frame-id", "base_link",
            "--child-frame-id", "junhui_robot/base_link/rgbd_camera",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )


    ground_truth = ExecuteProcess(
        cmd=[
            "python3", str(root / "scripts/ground_truth.py"),
            "--ros-args", "-p", "use_sim_time:=true",
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="1", choices=["1", "2", "3"]),
        gazebo, robot, bridge, detector, lidar_tf, camera_tf, ground_truth,
    ])
