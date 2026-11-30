from pathlib import Path

from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription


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
            "-file", str(root / "models/robot.sdf"),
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
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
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

    slam = ExecuteProcess(
        cmd=[
            "ros2", "launch", "slam_toolbox", "online_async_launch.py",
            "use_sim_time:=true",
            f"slam_params_file:={root / 'config/slam_mapping_only.yaml'}",
        ],
        output="screen",
    )

    nav2 = ExecuteProcess(
        cmd=[
            "ros2", "launch", "nav2_bringup", "navigation_launch.py",
            "use_sim_time:=true",
            f"params_file:={root / 'config/nav2.yaml'}",
        ],
        output="screen",
    )

    noisy_odom = ExecuteProcess(
        cmd=[
            "python3", "-m", "localisation.noisy_odometry",
            "--ros-args", "-p", "use_sim_time:=true",
            "-p", "noise_scale:=0.06",
        ],
        output="screen",
    )

    localisation = ExecuteProcess(
        cmd=[
            "python3", "-m", "localisation.localisation_node",
            "--ros-args", "--params-file", str(root / "config/mcl_params.yaml"),
        ],
        output="screen",
    )

    frontier = ExecuteProcess(
        cmd=[
            "python3", "-m", "scripts.frontier_layout1_loop_test",
            "--strategy", LaunchConfiguration("strategy"),
            "--rounds", LaunchConfiguration("rounds"),
        ],
        cwd=str(root),
        output="screen",
        condition=IfCondition(LaunchConfiguration("explore")),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(root / "config/default.rviz")],
        parameters=[{"use_sim_time": True}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="1", choices=["1", "2", "3"]),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("explore", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("strategy", default_value="most-visible", choices=["nearest", "most-visible"]),
        DeclareLaunchArgument("rounds", default_value="5"),
        gazebo, robot, bridge, detector, lidar_tf, camera_tf, ground_truth, noisy_odom, localisation,rviz,
        TimerAction(period=1.0, actions=[slam]),
        TimerAction(period=3.0, actions=[nav2]),
        TimerAction(period=15.0, actions=[frontier])
        
    ])
