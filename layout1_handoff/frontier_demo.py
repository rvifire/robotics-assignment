from collections import deque
from math import ceil, cos, floor, hypot, radians, sin, sqrt
from pathlib import Path

import yaml


def load_map(config_path):
    """读取 Nav2 保存的 PGM 地图，并按 YAML 阈值分类。"""
    config = yaml.safe_load(config_path.read_text())
    if config["mode"] != "trinary" or config["negate"] != 0:
        raise SystemExit("这份练习脚本需要 trinary、negate: 0 的地图")

    with (config_path.parent / config["image"]).open("rb") as image:
        header = []
        while len(header) < 4:
            line = image.readline()
            if not line:
                raise SystemExit("PGM 文件头不完整")
            header.extend(line.split(b"#", 1)[0].split())
        magic, width, height, maximum = header
        width, height = int(width), int(height)
        pixels = image.read()

    if magic != b"P5" or maximum != b"255" or len(pixels) != width * height:
        raise SystemExit("PGM 格式或像素数量与预期不同")

    free, occupied, unknown = set(), set(), set()
    for index, pixel in enumerate(pixels):
        cell = divmod(index, width)
        occupancy = (255 - pixel) / 255
        if occupancy < config["free_thresh"]:
            free.add(cell)
        elif occupancy > config["occupied_thresh"]:
            occupied.add(cell)
        else:
            unknown.add(cell)
    return config, width, height, free, occupied, unknown


def neighbours(cell):
    row, col = cell
    return ((row - 1, col), (row + 1, col),
            (row, col - 1), (row, col + 1))


def distances_from(starts, allowed, max_steps=None):
    """在允许通行的格子中搜索，记录到每一格的最短步数。"""
    distances = {cell: 0 for cell in starts}
    queue = deque(starts)
    while queue:
        cell = queue.popleft()
        steps = distances[cell]
        if max_steps is not None and steps >= max_steps:
            continue
        for neighbour in neighbours(cell):
            if neighbour in allowed and neighbour not in distances:
                distances[neighbour] = steps + 1
                queue.append(neighbour)
    return distances


def connected_groups(cells):
    remaining = set(cells)
    groups = []
    while remaining:
        group = set(distances_from([min(remaining)], remaining))
        groups.append(group)
        remaining.difference_update(group)
    return sorted(groups, key=lambda group: (-len(group), min(group)))


def cells_with_clearance(free, resolution, radius):
    """只保留车身圆形范围内都是已知空地的中心格。"""
    check_radius = radius + resolution / sqrt(2)
    limit = ceil(check_radius / resolution)
    offsets = [
        (dr, dc)
        for dr in range(-limit, limit + 1)
        for dc in range(-limit, limit + 1)
        if hypot(dr, dc) * resolution <= check_radius
    ]
    return {
        (row, col) for row, col in free
        if all((row + dr, col + dc) in free for dr, dc in offsets)
    }


def visible_unknown(goal, width, height, occupied, unknown, resolution):
    """模拟一圈扫描，遇到已知障碍就停止，未知格只计一次。"""
    row, col = goal
    sample_step = resolution / 2
    seen = set()
    for degree in range(360):
        angle = radians(degree)
        dr = -sin(angle) * sample_step / resolution
        dc = cos(angle) * sample_step / resolution
        for step in range(1, floor(8.0 / sample_step) + 1):
            r = floor(row + 0.5 + step * dr)
            c = floor(col + 0.5 + step * dc)
            if not (0 <= r < height and 0 <= c < width):
                break
            cell = (r, c)
            if cell in occupied:
                break
            if step * sample_step >= 0.10 and cell in unknown:
                seen.add(cell)
    return len(seen)


def main():
    config_path = Path(__file__).with_name("room_partial.yaml")
    config, width, height, free, occupied, unknown = load_map(config_path)
    resolution = config["resolution"]
    origin_x, origin_y, yaw = config["origin"]
    if yaw != 0:
        raise SystemExit("这份练习脚本需要地图原点的旋转角为 0")

    # 这次离线实验使用之前核对过的小车起点。
    start = (39, 78)
    if start not in free:
        raise SystemExit("小车起点不在已知空地")

    large_unknown = set()
    for region in connected_groups(unknown):
        if len(region) >= 100:
            large_unknown.update(region)

    point_reachable = distances_from([start], free)
    frontiers = {
        cell for cell in point_reachable
        if any(neighbour in large_unknown for neighbour in neighbours(cell))
    }
    groups = connected_groups(frontiers)

    safe_cells = cells_with_clearance(free, resolution, radius=0.32)
    if start not in safe_cells:
        raise SystemExit("小车起点周围的已知空地不足以满足当前车身余量")
    travel_steps = distances_from([start], safe_cells)

    # 为每组找一个有车身余量、能从起点走到的停车格。
    # 不同组可能选中同一个停车格，同一个位置只评分一次。
    goal_groups = {}
    for group_id, group in enumerate(groups, start=1):
        nearby = distances_from(group, free, max_steps=round(0.8 / resolution))
        options = travel_steps.keys() & nearby.keys()
        if options:
            goal = min(options, key=lambda cell: (
                nearby[cell], travel_steps[cell], cell
            ))
            goal_groups.setdefault(goal, []).append(group_id)

    print(f"可达前沿 {len(frontiers)} 格，分成 {len(groups)} 组")
    print(f"找到 {len(goal_groups)} 个不同的候选停车点")
    if not goal_groups:
        raise SystemExit("当前地图和车身余量下没有候选停车点")

    scores = {
        goal: visible_unknown(goal, width, height, occupied, unknown, resolution)
        for goal in goal_groups
    }
    nearest = min(goal_groups, key=lambda cell: (travel_steps[cell], cell))
    most_visible = min(
        goal_groups, key=lambda cell: (-scores[cell], travel_steps[cell], cell)
    )

    def describe(goal):
        row, col = goal
        x = origin_x + (col + 0.5) * resolution
        y = origin_y + (height - row - 0.5) * resolution
        length = travel_steps[goal] * resolution
        area = scores[goal] * resolution ** 2
        return (
            f"第 {row} 行第 {col} 列，坐标 ({x:.2f}, {y:.2f}) 米，"
            f"路径 {length:.2f} 米，预计可见 {scores[goal]} 个未知格"
            f"（{area:.2f} 平方米）"
        )

    print("最近策略选择", describe(nearest))
    print("最大预计可见区域策略选择", describe(most_visible))
    print("两种策略选中了同一个点" if nearest == most_visible
          else "两种策略选中了不同的点")


if __name__ == "__main__":
    main()
