# Robotics assignment — current v3 handoff

This folder contains the current Ubuntu project code (start_tf_fix_v3), prepared
from robotics_current_v3_20261202_202541.zip on 2 December 2026.
Source code, launch files, worlds and runtime configurations are copied unchanged.
Old *.before* backups, obsolete root-level frontier_search.py/nav2.yaml copies,
the outdated handoff instructions and historical Layout 1 results are omitted.
The complete original ZIP remains the archive of those files.

## Current status

**This is a development handoff, not a confirmed successful release.**

The latest Layout 2 nearest pilot timed out:
- budget: 1200 simulation seconds; recorded elapsed: 1204.379 seconds
- odometry distance: 80.80307582083184 m (not ground-truth distance)
- found: green and blue; missing: red
- failures: planning 0, navigation 2, spin 3, backup 0, recovery_navigation 0
- 38 rounds entered; fallback search began at round 15
- no start-clearance recovery was triggered in this pilot

See evidence/v3_nearest_run01_terminal.txt for the supplied JSON and log excerpt.
Earlier code versions and results must be kept separate. The successful mission
rate of v3 has not been established, and a v3 most-visible result is not included.

## Main files

- scripts/frontier_search.py: CURRENT mission entry point, both strategies
- scripts/search_geometry.py: frontier proposals, fallback coverage, clearance
- scripts/mission_metrics.py: mission JSON and odometry metrics
- scripts/marker_detector.py: RGB/depth marker detection
- scripts/ground_truth.py: evaluation pose publisher
- launch/indoor.rotation_test.launch.py: CURRENT simulation launch entry point
- config/slam_rotation_test.yaml: CURRENT SLAM configuration (restamp_tf: true)
- config/nav2.yaml: CURRENT navigation configuration
- models/robot_rotation_test.sdf: robot used by the current launch
- worlds/indoor_layout_1.sdf, indoor_layout_2.sdf, indoor_layout_3.sdf: layouts
- localisation/ and evaluation/: supplied team modules, preserved unchanged

Other source/configuration files are retained for the team. Use the entry points
above to reproduce the current pilot. The main test commands below do not launch
the separate MCL localisation node.

## Environment and execution

Ubuntu 24.04 ARM64, ROS 2 Jazzy, Gazebo Harmonic. The existing setup uses
slam_toolbox, nav2_bringup, ros_gz_sim/ros_gz_bridge, OpenCV, NumPy, cv_bridge and
ROS message_filters. ground_truth.py also imports Gazebo Python bindings
gz.transport13 and gz.msgs10. This folder does not bundle system dependencies.

Open four terminals in this repository root. Stop all four processes between
trials and restart the simulation, SLAM and Nav2 so map and marker state reset.
Do not manually move the robot during a measured trial.

Terminal 1 — simulation (Layout 2):
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch "$(pwd)/launch/indoor.rotation_test.launch.py" layout:=2
```

Terminal 2 — SLAM:
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:="$(pwd)/config/slam_rotation_test.yaml"
```

Terminal 3 — navigation:
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true params_file:="$(pwd)/config/nav2.yaml"
```

Wait for the robot and Nav2's "Managed nodes are active" message before a mission.
In a fresh Terminal 4, choose one of these complete commands:

Nearest:
```bash
source /opt/ros/jazzy/setup.bash
results="$HOME/Downloads/layout2_v3_handoff/nearest/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$results"
python3 -u -m scripts.frontier_search --strategy nearest --rounds 100 --timeout 1200 --wall-timeout 3600 --results-dir "$results" 2>&1 | tee "$results/console.log"
```

Most-visible (start after a complete reset, not alongside nearest):
```bash
source /opt/ros/jazzy/setup.bash
results="$HOME/Downloads/layout2_v3_handoff/most-visible/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$results"
python3 -u -m scripts.frontier_search --strategy most-visible --rounds 100 --timeout 1200 --wall-timeout 3600 --results-dir "$results" 2>&1 | tee "$results/console.log"
```

The console should show BUILD: start_tf_fix_v3. Mission limits are checked between
steps; the measured duration can exceed the configured budget. Preserve raw
timings, failed trials and timeout outcomes.

## Changes and open review items

v3 checks the actual circular start against occupied cell rectangles only when
the original conservative start test rejects it. Candidate goal clearance and
normal strategy ranking remain unchanged. SLAM restamp_tf is true. The v2
checked-backup/local-navigation recovery remains in the mission runner.
nav2.yaml was not changed by v3.

Open items: incomplete marker search within budget; spin collision rejections;
budget-check latency. A single run without start recovery does not establish
that all recovery or TF problems are resolved.

The code was syntax-checked and SDF/XML parsed during packaging. Copied source
and configuration bytes were checked against the uploaded ZIP extraction.
No ROS simulation was run on this Mac during packaging.
