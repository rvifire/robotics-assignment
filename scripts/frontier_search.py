"""Independent mission runner: frontier navigation, full spins, fallback search."""
from argparse import ArgumentParser
from math import hypot
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformException

from scripts.search_geometry import Grid, candidates
from scripts.mission_metrics import MissionMetrics


TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)


class StopMission(Exception):
    pass


class ActionFailed(Exception):
    pass


class Mission(Node):
    def __init__(self, args):
        super().__init__("frontier_search", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.args = args
        self.metrics = MissionMetrics(self)
        self.metrics.failures['backup'] = 0
        self.metrics.failures['recovery_navigation'] = 0
        self.latest_map = None
        self.marker_seen = False
        self.complete = False
        self.started = None
        self.wall_started = monotonic()
        self.active = None
        self.pending_request = None
        self.covered = set()
        self.views = []
        self.history = list(args.visited)
        self.blocked = []
        self.last_view = 0.
        self.observing = False
        self.map_sub = self.create_subscription(OccupancyGrid, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.marker_sub = self.create_subscription(Bool, "/markers/all_found", self.on_markers, 10)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.navigator = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.spinner = ActionClient(self, Spin, "/spin")
        self.backer = ActionClient(self, BackUp, "/backup")

    def on_map(self, msg):
        self.latest_map = msg

    def on_markers(self, msg):
        self.marker_seen = True
        self.complete = bool(msg.data)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def reason(self):
        if self.complete:
            return "MISSION SUCCESS: all three markers found."
        if self.started is not None and self.now() - self.started >= self.args.timeout:
            return "MISSION TIMEOUT: simulation-time budget reached."
        if monotonic() - self.wall_started >= self.args.wall_timeout:
            return "MISSION STOPPED: wall-time watchdog reached."
        return None

    def pose(self, frame):
        tf = self.buffer.lookup_transform(frame, "base_link", Time())
        return tf.transform.translation.x, tf.transform.translation.y

    def step(self, check=True):
        rclpy.spin_once(self, timeout_sec=.05)
        if self.observing and self.latest_map and monotonic() - self.last_view > .15:
            try:
                self.views.append(self.pose(self.latest_map.header.frame_id))
                self.last_view = monotonic()
            except TransformException:
                pass
        if check and self.reason():
            raise StopMission(self.reason())

    def inputs(self, newer_than=None):
        deadline = monotonic() + 20
        while monotonic() < deadline:
            self.step()
            msg = self.latest_map
            if msg is None:
                continue
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            if newer_than is not None and stamp <= newer_than:
                continue
            try:
                return Grid(msg), self.pose(msg.header.frame_id)
            except TransformException:
                pass
        raise StopMission("MISSION STOPPED: no usable fresh map/robot transform within 20 wall seconds.")

    def wait(self, future, seconds, check=True, simulation=False):
        wall_end = monotonic() + (max(120., seconds * 4) if simulation else seconds)
        sim_end = self.now() + seconds
        while not future.done() and monotonic() < wall_end:
            if simulation and self.now() >= sim_end:
                break
            self.step(check=check)
        return future.done()

    def cancel_active(self):
        if self.active is None:
            return
        handle, result = self.active
        if not result.done():
            cancel = handle.cancel_goal_async()
            self.wait(cancel, 5, check=False)
            self.wait(result, 5, check=False)
        if not result.done() or result.result() is None or result.result().status not in TERMINAL:
            raise RuntimeError("Action termination unconfirmed. Inspect Nav2 before sending another goal.")
        self.active = None

    def action(self, client, goal, seconds):
        try:
            return self._action(client, goal, seconds)
        except ActionFailed:
            kind = 'planning' if client is self.planner else 'navigation' if client is self.navigator else 'backup' if client is self.backer else 'spin'
            self.metrics.failures[kind] += 1
            raise

    def _action(self, client, goal, seconds):
        if self.reason():
            raise StopMission(self.reason())
        request = client.send_goal_async(goal)
        self.pending_request = request
        # Always obtain the handle before honouring completion/timeout so an
        # accepted movement goal can be explicitly cancelled.
        if not self.wait(request, 15, check=False):
            raise RuntimeError("Goal response timed out; acceptance is unknown. Inspect Nav2.")
        self.pending_request = None
        handle = request.result()
        if handle is None:
            raise RuntimeError("Missing action handle.")
        if not handle.accepted:
            raise ActionFailed("Goal rejected.")
        result = handle.get_result_async()
        self.active = (handle, result)
        try:
            if self.reason():
                raise StopMission(self.reason())
            if not self.wait(result, seconds, simulation=True):
                self.cancel_active()
                raise ActionFailed("Action timed out; terminal state confirmed.")
            response = result.result()
            self.active = None
            if response is None:
                raise RuntimeError("Missing action result.")
            if self.reason():
                raise StopMission(self.reason())
            if response.status != GoalStatus.STATUS_SUCCEEDED:
                code = getattr(response.result, "error_code", "unknown")
                message = getattr(response.result, "error_msg", "")
                raise ActionFailed(f"Action failed: status={response.status}, error={code}, {message}")
            return response.result
        except BaseException:
            self.cancel_active()
            raise

    def target(self, goal, grid, xy):
        goal.header.frame_id = grid.frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = xy
        goal.pose.orientation.w = 1.

    def back_up(self):
        """Reverse a short distance so the start footprint is clear again."""
        goal = BackUp.Goal()
        goal.target.x = 0.25
        goal.speed = 0.1
        goal.time_allowance.sec = 10
        print("Backing up 0.25 m to clear the start footprint", flush=True)
        try:
            self.action(self.backer, goal, 15)
            return True
        except ActionFailed as error:
            print(f"Back-up failed: {error}", flush=True)
            return False

    def recover_start(self):
        """Exceptional path only; normal proposals/ranking are unchanged."""
        from pathlib import Path
        import json
        folder = Path(self.args.results_dir).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        tag = str(self.get_clock().now().nanoseconds)
        grid, xy = self.inputs()
        msg = self.latest_map
        (folder / ("recovery_" + tag + ".json")).write_text(json.dumps({
            "simulation_s": self.now(), "robot_xy": xy,
            "frame": grid.frame, "width": grid.width, "height": grid.height,
            "resolution": grid.resolution, "origin_xy": [grid.ox, grid.oy],
            "radius": self.args.radius, "occupancy": list(msg.data),
        }))

        def clear(g, position):
            start = g.cell(*position)
            _, allowed = g.traversable(start, self.args.radius)
            return start in g.free and (start in allowed or g.start_clear(position, self.args.radius))

        # Permit an incoming map/TF update to resolve a transient discrepancy.
        end = monotonic() + 3
        while monotonic() < end:
            self.step()
        grid, xy = self.inputs()
        if clear(grid, xy):
            print("Start clearance restored after map/TF refresh", flush=True)
            return
        if self.backer.wait_for_server(timeout_sec=2):
            self.back_up()
            grid, xy = self.inputs()
            if clear(grid, xy):
                print("Start clearance restored after checked back-up", flush=True)
                return

        # No unchecked velocity commands: Nav2 must accept both path and motion.
        # A .5m planner tolerance may substitute an unsafe endpoint, so verify it.
        safe, _ = grid.traversable(grid.cell(*xy), self.args.radius)
        points = sorted(
            (cell for cell in safe if .4 <= hypot(
                grid.world(cell)[0] - xy[0], grid.world(cell)[1] - xy[1]) <= .8),
            key=lambda cell: (hypot(grid.world(cell)[0] - xy[0],
                                    grid.world(cell)[1] - xy[1]), cell))
        proposed = []
        for cell in points:
            point = grid.world(cell)
            if all(hypot(point[0]-p[0], point[1]-p[1]) >= .25 for p in proposed):
                proposed.append(point)
            if len(proposed) >= 3:
                break
        for point in proposed:
            plan = ComputePathToPose.Goal()
            self.target(plan.goal, grid, point)
            plan.planner_id = "GridBased"
            plan.use_start = False
            try:
                result = self.action(self.planner, plan, 10)
                if not result.path.poses or result.path.header.frame_id != grid.frame:
                    continue
                p = result.path.poses[-1].pose.position
                if grid.cell(p.x, p.y) not in safe:
                    print("Recovery planner endpoint is not clearance-safe; skipped", flush=True)
                    continue
                goal = NavigateToPose.Goal()
                self.target(goal.pose, grid, (p.x, p.y))
                print(f"Checked local recovery goal: {(p.x, p.y)}", flush=True)
                try:
                    self._action(self.navigator, goal, 20)
                except ActionFailed:
                    self.metrics.failures["recovery_navigation"] += 1
                    raise
            except ActionFailed as error:
                print(f"Local recovery rejected/failed: {error}", flush=True)
            grid, xy = self.inputs()
            if clear(grid, xy):
                print("Start clearance restored after local navigation", flush=True)
                return
            # Recompute proposals next time, rather than use stale map coordinates.
            break
        raise StopMission("MISSION INCOMPLETE: no checked recovery restored start clearance.")

    def observe(self, grid):
        goal = Spin.Goal()
        goal.target_yaw = 6.283185
        goal.time_allowance.sec = 60
        self.views = []
        self.observing = True
        print("Starting full observation spin", flush=True)
        try:
            self.action(self.spinner, goal, 70)
        finally:
            self.observing = False
        # Commit only a completed full spin. Actual position samples account
        # for small movement during the action; coverage is an approximation.
        updated, xy = self.inputs()
        self.views.append(xy)
        for view in self.views:
            cell = updated.cell(*view)
            if cell in updated.free:
                self.covered.update(updated.visible(cell))
        print(f"Observation completed; estimated observed bins={len(self.covered)}", flush=True)

    def run(self):
        for client in (self.planner, self.navigator, self.spinner):
            if not client.wait_for_server(timeout_sec=10):
                raise StopMission("MISSION STOPPED: a required Nav2 action server is unavailable.")
        grid, xy = self.inputs()
        deadline = monotonic() + 5
        while (not self.marker_seen or not self.metrics.ids_received) and monotonic() < deadline:
            self.step()
        if not self.marker_seen or not self.metrics.ids_received:
            raise StopMission("MISSION STOPPED: no marker status received.")
        self.metrics.begin()
        self.started = self.metrics.start
        print("BUILD: start_tf_fix_v3", flush=True)
        print(f"Mission started: strategy={self.args.strategy}, budget={self.args.timeout}s simulation time", flush=True)
        # Observe the starting location too, under the same rule for both strategies.
        self.observe(grid)
        failures = 0
        for number in range(1, self.args.rounds + 1):
            self.metrics.rounds = number
            grid, xy = self.inputs()
            self.blocked = [(p, until) for p, until in self.blocked if until > self.now()]
            blocked = [p for p, until in self.blocked]
            try:
                frontier, search, travel = candidates(
                    grid, xy, self.args.strategy, self.history, self.covered, blocked,
                    radius=self.args.radius, search_only=self.args.search_only)
            except ValueError as error:
                if str(error) not in (
                    "Start footprint intersects an obstacle or map boundary.",
                    "Robot centre is not in known free space; inspect map/TF.",
                ):
                    raise
                print(f"Start clearance recovery: {error}", flush=True)
                self.recover_start()
                continue
            print(f"Round {number}: frontier candidates={len(frontier)}, search candidates={len(search)}", flush=True)
            chosen = None
            for mode, pool in (("FRONTIER", frontier), ("SEARCH", search)):
                # Checking a bounded prefix avoids spending the whole budget planning.
                for cell in pool[:self.args.path_checks]:
                    point = grid.world(cell)
                    if any(hypot(point[0] - p[0], point[1] - p[1]) <= .30
                           for p, until in self.blocked if until > self.now()):
                        continue
                    goal = ComputePathToPose.Goal()
                    self.target(goal.goal, grid, point)
                    goal.planner_id = "GridBased"
                    goal.use_start = False
                    try:
                        path = self.action(self.planner, goal, 20)
                        if not path.path.poses:
                            raise ActionFailed("Empty planner path.")
                    except ActionFailed as error:
                        print(f"Path rejected {point}: {error}", flush=True)
                        self.blocked.append((point, self.now() + 60))
                        continue
                    chosen = mode, point
                    break
                if chosen:
                    break
            if chosen is None:
                raise StopMission("MISSION INCOMPLETE: no plannable goal within candidate checks. This is not marker success.")
            mode, point = chosen
            print(f"{mode} goal: ({point[0]:.3f}, {point[1]:.3f})", flush=True)
            goal = NavigateToPose.Goal()
            self.target(goal.pose, grid, point)
            try:
                self.action(self.navigator, goal, 90)
                actual = self.pose(grid.frame)
                self.history.append(actual)
                print(f"Navigation succeeded; actual position={actual}", flush=True)
                self.observe(grid)
                failures = 0
            except (ActionFailed, TransformException) as error:
                self.blocked.append((point, self.now() + 60))
                failures += 1
                print(f"Round failed ({failures}/5): {error}", flush=True)
                if failures >= 5:
                    raise StopMission("MISSION INCOMPLETE: five consecutive movement/observation failures.")
                continue
            # Let a post-motion map arrive before the next proposal.
            msg = self.latest_map
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            self.inputs(newer_than=stamp)
        raise StopMission("MISSION INCOMPLETE: round limit reached.")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--strategy", choices=("nearest", "most-visible"), default="nearest")
    parser.add_argument("--rounds", type=int, default=30)
    parser.add_argument("--timeout", type=float, default=600., help="Simulation seconds from mission start")
    parser.add_argument("--wall-timeout", type=float, default=1800., help="Paused/stalled simulation watchdog")
    parser.add_argument("--radius", type=float, default=.32, help="Match the configured Nav2 robot radius")
    parser.add_argument("--visited", nargs=2, type=float, action="append", default=[])
    parser.add_argument("--path-checks", type=int, default=10)
    parser.add_argument("--search-only", action="store_true", help="Exercise shared fallback search directly")
    parser.add_argument('--results-dir', default='~/Downloads/strategy_metrics', help='Automatic JSON result directory')
    args = parser.parse_args()
    if min(args.rounds, args.timeout, args.wall_timeout, args.radius, args.path_checks) <= 0:
        parser.error("Limits and radius must be positive.")
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Mission(args)
    exit_code = 2
    outcome = 'MISSION STOPPED: interrupted.'
    try:
        node.run()
    except StopMission as error:
        outcome = str(error)
        print(str(error), flush=True)
        exit_code = 0 if str(error).startswith("MISSION SUCCESS") else 2
    except KeyboardInterrupt:
        print("Interrupted; requesting active action cancellation.", flush=True)
    except (RuntimeError, ValueError, ActionFailed) as error:
        outcome = f'MISSION ERROR: {error}'
        print(f"MISSION ERROR: {error}", flush=True)
        exit_code = 1
    finally:
        try:
            node.metrics.finish(outcome)
        except OSError as error:
            print(f'METRICS SAVE FAILED: {error}', flush=True)
        try:
            if node.pending_request is not None:
                if node.wait(node.pending_request, 5, check=False):
                    handle = node.pending_request.result()
                    if handle is not None and handle.accepted:
                        node.active = handle, handle.get_result_async()
                else:
                    print("WARNING: goal acceptance remains unknown; inspect Nav2.", flush=True)
            node.cancel_active()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
