# Group 6 | Layout 1 SLAM integration

This is a short-run test map for integration. Both map files belong together: `layout1_test.yaml` and `layout1_test.pgm`.

## Start live mapping

Use Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic with SLAM Toolbox and Nav2 Map Server. Source `/opt/ros/jazzy/setup.bash` in each terminal and use the same ROS domain. Run these commands from the repository root in separate terminals:

```bash
ros2 launch "$PWD/layout1_handoff/group6_sim/launch/indoor.launch.py" layout:=1
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$PWD/layout1_handoff/config/slam_layout1_test.yaml" use_sim_time:=true
python3 layout1_handoff/group6_sim/scripts/wasd_control.py --ros-args -p speed:=0.15 -p turn:=0.5
```

In RViz, set Fixed Frame to `map` and add a Map display on `/map`. The existing SLAM configuration publishes `map -> odom`.

## Save and reload

Save a new map while live SLAM is running:

```bash
ros2 run nav2_map_server map_saver_cli -f "$PWD/layout1_new_run" --fmt pgm --ros-args -p use_sim_time:=true -p save_map_timeout:=8.0
```

To load this handoff map, stop live SLAM and start the standalone map server from the repository root:

```bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$PWD/slam_handoff/layout1_test.yaml"
```

In another sourced terminal:

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --qos-profile default --qos-reliability reliable --qos-durability transient_local --field info
```

The delivered map was loaded and republished on `/map` in Nav2. It has 181 x 161 cells at 0.05 m per cell. The origin in the YAML is [-1.551, -1.526, 0].
