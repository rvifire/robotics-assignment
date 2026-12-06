# Group 6 – Autonomous Indoor Marker Search with Frontier Exploration and Monte Carlo Localisation

Intelligent Robotics final project (University of Birmingham, 2026). A differential-drive robot in Gazebo explores an unknown indoor world with SLAM Toolbox and Nav2 and searches for three coloured markers with an RGB-D camera. We compare two frontier-selection strategies (`nearest`, `most-visible`) and evaluate our own augmented Monte Carlo localisation (MCL).

Tested on Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (also needs `slam_toolbox`, `nav2_bringup`, OpenCV, NumPy, SciPy).

## Repository layout

| Path | Contents |
|---|---|
| `worlds/`, `models/` | Indoor world with three marker layouts; robot models |
| `launch/launch.py` | Full system with noisy odometry + our MCL (Experiment 2) |
| `launch/indoor.rotation_test.launch.py` | Simulation used in Experiment 1 (SLAM localisation) |
| `scripts/frontier_search.py` | Frontier detection, the two strategies, fallback search, LiDAR escape |
| `scripts/marker_detector.py`, `scripts/ground_truth.py` | HSV/RGB-D marker detection; ground-truth publisher (evaluation only) |
| `localisation/` | Our MCL (`mcl_core.py`, `measurement_model.py`, `localisation_node.py`) and `noisy_odometry.py` |
| `config/` | Nav2, SLAM Toolbox and MCL parameters |
| `evaluation/` | Trial logger, unattended trial runners and analysis scripts |
| `results/` | Raw results of both experiments and the summary tables/figures used in the report |

## Running

```bash
source /opt/ros/jazzy/setup.bash
# Whole system with MCL and the frontier explorer:
ros2 launch launch/launch.py layout:=1 strategy:=most-visible
```

## Reproducing the experiments

```bash
# Experiment 1 (SLAM localisation, no odometry noise): 10 valid trials per strategy
python3 evaluation/run_trials.py --layout 1 --machine my-pc --target 10
# Experiment 2 (noisy odometry + MCL, most-visible): 5 valid trials, records rosbags
python3 evaluation/run_exp2.py --layout 1 --machine my-pc --target 5
# Analysis
python3 evaluation/analyse_exp1.py results/exp1/formal_layout1 results/exp1/formal_layout2 results/exp1/formal_layout3 --out exp1_summary
python3 evaluation/export_exp2.py results/exp2_layout1          # rosbag -> CSV (needs ROS)
python3 evaluation/analyse_exp2.py results/exp2_layout1 ... --out exp2_summary
```

Code versions: Experiment 1 used tag `experiment-v2` (c7f7671); Experiment 2 used commit `18b8db2`. Each results folder contains `run_notes.csv` (one line per attempt, valid yes/no) and `code_version.txt`. Rosbags from Experiment 2 are not included because of their size (about 2 GB).
