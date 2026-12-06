"""Turn every Exp 2 rosbag into a small CSV of poses (ground truth, MCL, noisy odometry).

Run on a machine with ROS 2 Jazzy, from the repository root:
    source /opt/ros/jazzy/setup.bash
    python3 evaluation/export_exp2.py results/exp2_layout1 results/exp2_layout2 results/exp2_layout3
Writes <bag folder>_poses.csv next to each bag: source,t,x,y,yaw (t = header stamp, sim seconds).
"""
import csv
import math
import sys
from pathlib import Path

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

SOURCES = {"/evaluation/ground_truth_pose": "truth", "/localisation/pose": "mcl", "/odom": "odom"}


def pose_of(msg):
    """Header stamp and planar pose (x, y, yaw) of PoseStamped / PoseWithCovarianceStamped / Odometry."""
    p = msg.pose.pose if hasattr(msg.pose, "pose") else msg.pose
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    return t, p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w)


def export(bag):
    meta = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=meta["storage_identifier"]),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in SOURCES}
    out = bag.parent / f"{bag.name}_poses.csv"
    counts = {s: 0 for s in SOURCES.values()}
    with out.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["source", "t", "x", "y", "yaw"])
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic in types:
                w.writerow([SOURCES[topic], *(f"{v:.4f}" for v in pose_of(deserialize_message(data, types[topic])))])
                counts[SOURCES[topic]] += 1
    print(f"{out}: {counts}")


for folder in sys.argv[1:]:
    for bag in sorted(Path(folder).glob("*_bag")):
        if (bag / "metadata.yaml").exists():
            export(bag)
        else:
            print(f"SKIP {bag}: no metadata.yaml (bag not closed properly)")
