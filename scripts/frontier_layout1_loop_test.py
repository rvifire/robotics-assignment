from argparse import ArgumentParser
from time import sleep

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

from scripts.frontier_layout1_clearance_test import preview, read_inputs


class NavigationFailed(Exception):
    """Nav2 rejected or aborted a goal; the robot's state is still known."""


def navigate(node, client, frame, x, y):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = frame
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.w = 1.0

    print(f"发送目标 ({x:.3f}, {y:.3f}) 米", flush=True)
    request = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, request, timeout_sec=15.0)
    handle = request.result()
    if not handle.accepted:
        raise NavigationFailed("Nav2 Rejects Goal")

    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result, timeout_sec=90.0)
    if not result.done():
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        rclpy.spin_until_future_complete(node, result, timeout_sec=5.0)
        if result.done() and result.result().status == GoalStatus.STATUS_CANCELED:
            raise NavigationFailed("Timed out after 90 s; Nav2 confirmed the cancel")
        raise SystemExit("本轮超时，已请求取消，请检查小车和 Nav2 状态")

    response = result.result()
    if response.status != GoalStatus.STATUS_SUCCEEDED:
        raise NavigationFailed(
            f"导航失败。状态 {response.status}，"
            f"错误码 {response.result.error_code}，{response.result.error_msg}"
        )


def main():
    parser = ArgumentParser()
    parser.add_argument(
        "--strategy", choices=("nearest", "most-visible"), default="nearest"
    )
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--visited", nargs=2, type=float, action="append", default=[])
    args = parser.parse_args()
    if args.rounds < 1:
        parser.error("--rounds 至少为 1")
    rclpy.init(args=[])
    node = Node("frontier_live_loop")
    try:
        client = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        if not client.wait_for_server(timeout_sec=5.0):
            raise SystemExit("没有连接到 Nav2 导航服务器")

        history = list(args.visited)
        failures = 0

        for number in range(1, args.rounds + 1):
            print(f"\n第 {number} 轮", flush=True)
            grid, position = read_inputs(node, fresh_map=(number > 1))
            print(f"当前未知格 {grid.data.count(-1)} / {len(grid.data)}")
            x, y = preview(
                grid, position, min_distance=0.50,
                history=history, strategy=args.strategy
            )
            history.append((x, y))
            try:
                navigate(node, client, grid.header.frame_id, x, y)
            except NavigationFailed as error:
                failures += 1
                print(f"第 {number} 轮失败：{error} ({failures}/5)", flush=True)
                if failures >= 5:
                    raise SystemExit("Continuous navigation failure, aborting")
                sleep(2)
                continue
            failures = 0
            print(f"第 {number} 轮到达成功，已记录目标", flush=True)

        print(f"已达到 {args.rounds} 轮上限，停止探索。")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
