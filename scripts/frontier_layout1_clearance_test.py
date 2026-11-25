from argparse import ArgumentParser
from math import floor, hypot, ceil
from time import monotonic

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from scripts.frontier_demo import (
    cells_with_clearance,
    connected_groups,
    distances_from,
    neighbours,
    visible_unknown,
)


def read_inputs(node, fresh_map=False):
    """接收一张实时地图，并查询小车在地图坐标系里的位置。"""
    latest_map = None

    def receive_map(message):
        nonlocal latest_map
        latest_map = message

    qos = QoSProfile(
        depth=1,
        durability=(
            DurabilityPolicy.VOLATILE if fresh_map
            else DurabilityPolicy.TRANSIENT_LOCAL
        ),
        reliability=ReliabilityPolicy.RELIABLE,
    )
    subscription = node.create_subscription(OccupancyGrid, "/map", receive_map, qos)
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, node)

    deadline = monotonic() + 15

    last_error = None
    try:
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if latest_map is None:
                continue
            try:
                transform = tf_buffer.lookup_transform(
                    latest_map.header.frame_id, "base_link", Time()
                )
            except TransformException as error:
                last_error = error
                continue
            return latest_map, transform.transform.translation
        if not rclpy.ok():
            raise SystemExit("ROS shut down while waiting")
        if latest_map is None:
            raise SystemExit("等待超时，没有收到 /map")
        raise SystemExit(f"Timed out waiting for the map to base_link TF: {last_error}")
    finally:
        listener.unregister()
        node.destroy_subscription(subscription)


def preview(
    grid, position, visited=None, min_distance=0.0, history=(), strategy="nearest"
):
    visited_points = list(history)
    if visited is not None:
        visited_points.append(visited)
    info = grid.info
    origin = info.origin.position
    rotation = info.origin.orientation
    if hypot(rotation.x, rotation.y, rotation.z) > 1e-6:
        raise SystemExit("地图原点有旋转，本版预览需要先扩展坐标换算")

    size = info.resolution
    col = floor((position.x - origin.x) / size)
    map_row = floor((position.y - origin.y) / size)

    # ROS 地图从下往上数行。转成离线程序使用的图片行号。
    start = (info.height - 1 - map_row, col)

    free, unknown, occupied = set(), set(), set()
    for index, value in enumerate(grid.data):
        row, col = divmod(index, info.width)
        cell = (info.height - 1 - row, col)
        if value == 0:
            free.add(cell)
        elif value == -1:
            unknown.add(cell)
        else:
            occupied.add(cell)

    print(f"实时地图：{info.width} × {info.height} 格，每格 {size:.3f} 米")
    print(f"当前车位：({position.x:.3f}, {position.y:.3f}) 米")
    print(f"起点格：第 {start[0]} 行、第 {start[1]} 列（从 0 数）")
    if start not in free:
        raise SystemExit("当前车位未落在已知空地，先核对实时地图和位姿")

    large_unknown = set()
    for region in connected_groups(unknown):
        if len(region) >= 100:
            large_unknown.update(region)

    reachable = distances_from([start], free)
    frontiers = {
        cell for cell in reachable
        if any(neighbour in large_unknown for neighbour in neighbours(cell))
    }
    groups = connected_groups(frontiers)
    print(f"可达前沿：{len(frontiers)} 格，分成 {len(groups)} 组")

    sr, sc = start
    n = ceil(0.265 / size)
    free = free | {
        (sr + dr, sc + dc)
        for dr in range(-n, n + 1)
        for dc in range(-n, n + 1)
        if hypot(dr, dc) * size <= 0.265
    }

    safe_cells = cells_with_clearance(free, size, radius=0.215)
    if start not in safe_cells:
        raise SystemExit("起点周围未满足当前的车身余量规则")

    travel = distances_from([start], safe_cells)
    goals = set()
    for group in groups:
        nearby = distances_from(group, free, max_steps=round(0.8 / size))
        options = travel.keys() & nearby.keys()
        options.discard(start)
        if min_distance > 0.0:
            options = {
                (row, col) for row, col in options
                if hypot(
                    origin.x + (col + 0.5) * size - position.x,
                    origin.y + (info.height - row - 0.5) * size - position.y,
                ) >= min_distance
            }
        options = {
            (row, col) for row, col in options
            if all(
                hypot(
                    origin.x + (col + 0.5) * size - visited_x,
                    origin.y + (info.height - row - 0.5) * size - visited_y,
                ) > 0.30
                for visited_x, visited_y in visited_points
            )
        }
        if options:
            goals.add(min(options, key=lambda cell: (
                nearby[cell], travel[cell], cell
            )))

    print(f"候选停车点：{len(goals)} 个")
    if not goals:
        raise SystemExit("当前地图和余量规则下没有找到新目标")

    if strategy == "most-visible":
        scores = {
            cell: visible_unknown(cell, info.width, info.height, occupied, unknown, size)
            for cell in goals
        }
        goal = min(goals, key=lambda cell: (-scores[cell], travel[cell], cell))
        visible_count = scores[goal]
    else:
        goal = min(goals, key=lambda cell: (travel[cell], cell))
        visible_count = visible_unknown(
            goal, info.width, info.height, occupied, unknown, size
        )

    row, col = goal
    x = origin.x + (col + 0.5) * size
    y = origin.y + (info.height - row - 0.5) * size
    print(f"{strategy} 策略预览目标：({x:.3f}, {y:.3f}) 米")
    print(f"预计可见未知格：{visible_count}")
    print(f"网格路径估计：{travel[goal] * size:.2f} 米")
    return x, y


def main():
    parser = ArgumentParser()
    parser.add_argument("--visited", nargs=2, type=float, metavar=("X", "Y"))
    parser.add_argument("--min-distance", type=float, default=0.0)
    parser.add_argument(
        "--strategy", choices=("nearest", "most-visible"), default="nearest"
    )
    args = parser.parse_args()
    if args.min_distance < 0.0:
        parser.error("--min-distance 必须大于或等于 0")
    rclpy.init(args=[])
    node = Node("frontier_live_preview")
    try:
        grid, position = read_inputs(node)
        preview(
            grid, position, visited=args.visited,
            min_distance=args.min_distance, strategy=args.strategy
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
