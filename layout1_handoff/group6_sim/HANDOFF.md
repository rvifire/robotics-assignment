# Group 6 simulation and marker detection
Owner: Junhui Qian

## Environment
Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8.15.0 (Harmonic).
Python dependencies: rclpy, cv_bridge, message_filters, OpenCV,
NumPy, gz.transport13 and gz.msgs10.

ROS packages used:
ros_gz_sim, ros_gz_bridge, tf2_ros, launch_ros,
teleop_twist_keyboard, sensor_msgs, geometry_msgs,
std_msgs, std_srvs and tf2_msgs.

## Start
Source /opt/ros/jazzy/setup.bash in each terminal.

From the group6_sim directory:
ros2 launch "$PWD/launch/indoor.launch.py" layout:=1

Supported layouts: 1, 2, 3.
Start exactly one launch instance.
Ctrl+C in the launch terminal stops the simulation processes.

In a second terminal, from the group6_sim directory:
python3 scripts/wasd_control.py --ros-args -p speed:=0.15 -p turn:=0.5

W/S: forward/backward. A/D: turn.
Space or K: stop. Q/Z: change speed.
Motion continues after a direction key is released.

## Scene and robot
Indoor floor: 10 x 8 m.
Six internal obstacles, plus perimeter walls.
Three marker layouts share identical obstacle geometry.
Robot start in world: x=-3.5 m, y=-2.5 m, yaw=0.
Differential drive: wheel radius 0.08 m, separation 0.32 m.
LiDAR: 360 samples, 360 degrees, range 0.12 to 8 m, 10 Hz.
RGB-D camera: 320 x 240, horizontal FOV about 60 degrees,
range 0.05 to 5 m, 10 Hz.

## ROS interfaces
/cmd_vel: geometry_msgs/msg/Twist, robot velocity command.
/odom: nav_msgs/msg/Odometry, wheel-based odometry.
/scan: sensor_msgs/msg/LaserScan.
/camera/image: sensor_msgs/msg/Image.
/camera/depth_image: sensor_msgs/msg/Image.
/camera/camera_info: sensor_msgs/msg/CameraInfo.
/clock: rosgraph_msgs/msg/Clock.
/tf and /tf_static: robot and sensor transforms.

/markers/found_ids: std_msgs/msg/String, JSON list of colour names.
/markers/found_count: std_msgs/msg/Int32.
/markers/all_found: std_msgs/msg/Bool.
/markers/reset: std_srvs/srv/Trigger.

Reset command:
ros2 service call /markers/reset std_srvs/srv/Trigger '{}'

Status is published periodically and when a marker is found.
A visible nearby marker can be detected again immediately after reset.

## Detection
The detector subscribes to RGB, depth and camera calibration.
It does not read marker positions or simulator ground truth.
HSV colour masks identify red, green and blue.
Minimum contour area: 100 pixels.
At least 20 valid depth pixels are required.
Camera intrinsics convert depth pixels to 3D ranges.
The median range of the visible marker surface must be <= 1 m.
Three consecutive synchronized image pairs must qualify.
Synchronization tolerance: 0.03 s.
A timestamp gap above 0.25 s clears the consecutive-frame count.
Each colour is counted once until reset or process restart.

## Frames and evaluation
ROS base_link denotes the planar drive reference used by odometry.
LiDAR transform from that reference: (0, 0, 0.29) m.
Camera optical transform: (0.18, 0, 0.24) m,
roll=-pi/2, pitch=0, yaw=-pi/2.

The SDF body link also uses the name base_link but its body centre
is 0.16 m above the model origin. Preserve this distinction when
integrating a URDF or robot_state_publisher.

Ground truth:
/evaluation/ground_truth_pose: geometry_msgs/msg/PoseStamped.
Frame: world. Reference point: junhui_robot model origin.
Timestamps come from Gazebo.
Use ground truth for evaluation only.

Odometry starts from a local zero pose.
Align estimated poses and ground truth into a common frame before RMSE.
SLAM map coordinates must also be aligned explicitly.
Only one component should own each dynamic TF edge.
Stage B integration must coordinate map->odom ownership.

## Validation performed
- WASD forward and turning control.
- RGB and depth streams, approximately 9 Hz wall-clock on this VM.
- LiDAR stream, approximately 8.9 Hz wall-clock.
- Red marker depth: 0.695 m accepted; 1.395 m rejected.
- Red, green and blue individually detected, count reached 3.
- Reset returned success, count 0 and all_found false.
- Layouts 2 and 3: manual driving found all three colours.
- Occlusion: panel blocked red; after reset count stayed 0.
  Moving the panel away allowed red detection again.
- TF chains and marker detection checked after unified restart.
- Ground-truth world position checked at the initial pose.
- Duplicate launch instances resolved; ground-truth publisher count 1.
- Python syntax compilation passed.

## Pending integration and limitations
SLAM Toolbox, Nav2 and custom MCL joint operation is unverified.
Manual runs do not establish collision-free success; collision history
was not recorded. Automatic collision reporting is not implemented.
Layout 1 has component tests; a complete manual search was not recorded.
Odometry noise injection and controlled random seeds are not implemented.
The camera optical TF was checked numerically; point-cloud projection
alignment has not been independently validated.
The three-frame rule and colour thresholds need boundary/dropout tests
before final experiments.
This folder currently runs directly from source; ROS package metadata
and colcon installation have not been added.
The temporary occlusion panel was not saved in the world files.
