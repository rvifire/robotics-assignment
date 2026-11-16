from argparse import ArgumentParser

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

from scripts.frontier_layout1_clearance_test import preview, read_inputs


def navigate(node, client, frame, x, y):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = frame
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.w = 1.0

    print(f"发送目标 ({x:.3f}, {y:.3f}) 米", flush=True)
    request = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, request)
    handle = request.result()
    if not handle.accepted:
        raise SystemExit("Nav2 拒绝目标，停止探索")

    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result, timeout_sec=90.0)
    if not result.done():
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        rclpy.spin_until_future_complete(node, result, timeout_sec=5.0)
        if result.done() and result.result().status == GoalStatus.STATUS_CANCELED:
            raise SystemExit("本轮超时，Nav2 已确认取消，停止探索")
        raise SystemExit("本轮超时，已请求取消，请检查小车和 Nav2 状态")

    response = result.result()
    if response.status != GoalStatus.STATUS_SUCCEEDED:
        raise SystemExit(
            f"导航失败，停止探索。状态 {response.status}，"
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

        for number in range(1, args.rounds + 1):
            print(f"\n第 {number} 轮", flush=True)
            grid, position = read_inputs(node, fresh_map=(number > 1))
            print(f"当前未知格 {grid.data.count(-1)} / {len(grid.data)}")
            x, y = preview(
                grid, position, min_distance=0.50,
                history=history, strategy=args.strategy
            )
            navigate(node, client, grid.header.frame_id, x, y)
            history.append((x, y))
            print(f"第 {number} 轮到达成功，已记录目标", flush=True)

        print(f"已达到 {args.rounds} 轮上限，停止探索。")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
