"""Independent mission runner: frontier navigation, full spins, fallback search."""
from argparse import ArgumentParser
from math import atan2, cos, hypot, pi, sin
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformException

from scripts.search_geometry import Grid, candidates
from scripts.mission_metrics import MissionMetrics


TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)

# LiDAR escape (used only when the start check fails). The robot body is
# 0.34 x 0.26 m, so the LiDAR centre is 0.17 m from the front/back bumper.
ESCAPE_SPEED = 0.05     # m/s, slow creep
ESCAPE_STOP = 0.27      # m, stop if the LiDAR sees anything closer ahead (0.17 + 0.10 margin)
ESCAPE_TURN_CLEAR = 0.27  # m, only turn on the spot if everything is this far (corner radius ~0.21 + 5 cm)
ESCAPE_DISTANCE = 0.60  # m, maximum creep before handing back to the planner
ESCAPE_MARGIN = 0.12    # m, stop once every LiDAR range exceeds radius + this (map cells are 5 cm, plus erosion)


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
        self.scan = None
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def on_map(self, msg):
        self.latest_map = msg

    def on_scan(self, msg):
        self.scan = msg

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
            kind = 'planning' if client is self.planner else 'navigation' if client is self.navigator else 'spin'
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

    def sector(self, centre, half_width=pi / 6):
        """Closest valid LiDAR range within +-half_width of a heading (0 = straight ahead)."""
        scan, closest = self.scan, self.scan.range_max
        for i, r in enumerate(scan.ranges):
            a = scan.angle_min + i * scan.angle_increment - centre
            if abs(atan2(sin(a), cos(a))) <= half_width and scan.range_min < r < closest:
                closest = r
        return closest

    def map_points(self, reach=1.0):
        """Occupied map cells within `reach` of the robot, in the robot frame.
        The start check uses the map, so the escape direction must account for them too."""
        try:
            grid = Grid(self.latest_map)
            tf = self.buffer.lookup_transform(grid.frame, "base_link", Time())
        except TransformException:
            return []
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        points = []
        for cell in grid.occupied:
            wx, wy = grid.world(cell)
            dx, dy = wx - t.x, wy - t.y
            if dx * dx + dy * dy <= reach * reach:
                points.append((dx * cos(yaw) + dy * sin(yaw), -dx * sin(yaw) + dy * cos(yaw)))
        return points

    def best_heading(self, step=0.3):
        """Try 16 directions: for each, predict how far the nearest obstacle (LiDAR points
        plus occupied map cells) would be after moving `step` metres that way; return the best.
        Safety (is the way open?) is judged from the LiDAR only."""
        scan = self.scan
        points = [(r * cos(scan.angle_min + i * scan.angle_increment),
                   r * sin(scan.angle_min + i * scan.angle_increment))
                  for i, r in enumerate(scan.ranges) if scan.range_min < r < scan.range_max]
        points += self.map_points()
        if not points:
            return None
        best, best_clear = None, -1.
        for k in range(16):
            h = k * pi / 8
            if self.sector(h) <= ESCAPE_STOP:
                continue
            dx, dy = step * cos(h), step * sin(h)
            clear = min(hypot(px - dx, py - dy) for px, py in points)
            if clear > best_clear:
                best, best_clear = h, clear
        return best

    def path_blocked(self, sign):
        """True if a LiDAR point lies in the strip the body would sweep through next
        (sign +1 = forward, -1 = backward): within 10 cm of the bumper, body width + 5 cm."""
        scan = self.scan
        for i, r in enumerate(scan.ranges):
            if scan.range_min < r < scan.range_max:
                a = scan.angle_min + i * scan.angle_increment
                x, y = sign * r * cos(a), r * sin(a)
                if 0. < x < 0.17 + 0.10 and abs(y) < 0.13 + 0.05:
                    return True
        return False

    def moved_from(self, start):
        try:
            x, y = self.pose(self.latest_map.header.frame_id)
            return hypot(x - start[0], y - start[1])
        except TransformException:
            return 0.

    def move(self, linear, angular, seconds, stop):
        """Send a raw velocity for at most `seconds` (sim time); always ends with a zero command."""
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = linear, angular
        end = self.now() + seconds
        try:
            while self.now() < end and not stop():
                self.cmd_pub.publish(cmd)
                self.step(check=False)
        finally:
            self.cmd_pub.publish(Twist())

    def back_up(self):
        """Start too close to an obstacle. Nav2's 0.32 m check refuses every motion here,
        so creep out using the real LiDAR ranges instead (exceptional path only)."""
        deadline = monotonic() + 2
        while self.scan is None and monotonic() < deadline:
            self.step(check=False)
        if self.scan is None:
            print("LiDAR escape skipped: no /scan received", flush=True)
            return
        # Up to 4 creeps; after each one, re-run the planner's own start check.
        for attempt in range(1, 5):
            # After a first try, the LiDAR may already look clear while the map still is not,
            # so later moves ignore the "LiDAR clear" early stop and creep the full distance.
            if not self.escape_step(stop_when_lidar_clear=(attempt == 1)):
                return
            if self.start_ok():
                print(f"LiDAR escape: start clearance restored after {attempt} move(s)", flush=True)
                return
        print("LiDAR escape: start still too close after 4 moves", flush=True)

    def start_ok(self):
        """Same test that candidates() uses before raising the start-footprint error."""
        grid, xy = self.inputs()
        start = grid.cell(*xy)
        return start in grid.free and start in grid.traversable(start, self.args.radius)[1]

    def escape_step(self, stop_when_lidar_clear=True):
        """One LiDAR-guided creep away from the nearest obstacle. Returns False if it cannot move."""
        # 1) Pick the direction that leaves the most room after a short move, then turn
        #    so it lies straight ahead or straight behind (whichever needs less turning).
        best = self.best_heading()
        if best is None:
            print("LiDAR escape: no open direction", flush=True)
            return False
        best = atan2(sin(best), cos(best))
        turn = best if abs(best) <= pi / 2 else best - (pi if best > 0 else -pi)
        if abs(turn) > 0.1 and self.sector(0., pi) >= ESCAPE_TURN_CLEAR:
            print(f"LiDAR escape: turning {turn * 180 / pi:.0f} deg towards the most open direction", flush=True)
            self.move(0., 0.3 if turn > 0 else -0.3, abs(turn) / 0.3,
                      lambda: self.sector(0., pi) < ESCAPE_TURN_CLEAR)
        # 2) Creep forward or backward (re-chosen after the turn), until every LiDAR
        #    range is beyond the planner's radius, the way ahead closes, or max distance.
        front, back = self.sector(0.), self.sector(pi)
        best = self.best_heading()
        if best is None:
            print("LiDAR escape: too tight to drive", flush=True)
            return False
        sign = 1 if cos(best) >= 0 else -1
        if self.path_blocked(sign):
            sign = -sign
        if self.path_blocked(sign):
            print("LiDAR escape: too tight to drive", flush=True)
            return False
        clear = self.args.radius + ESCAPE_MARGIN
        try:
            start = self.pose(self.latest_map.header.frame_id)
        except TransformException:
            print("LiDAR escape skipped: robot pose unavailable", flush=True)
            return False
        print(f"LiDAR escape: {'forward' if sign > 0 else 'backward'} "
              f"(front {front:.2f} m, back {back:.2f} m)", flush=True)
        self.move(sign * ESCAPE_SPEED, 0., 20., lambda: self.moved_from(start) >= ESCAPE_DISTANCE
                  or self.path_blocked(sign)
                  or (stop_when_lidar_clear and self.sector(0., pi) >= clear))
        print(f"LiDAR escape moved {self.moved_from(start):.2f} m", flush=True)
        return True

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
                # Robot stopped too close to an obstacle: treat as a normal failure.
                failures += 1
                print(f"Round failed ({failures}/5): {error}", flush=True)
                if failures >= 5:
                    raise StopMission("MISSION INCOMPLETE: five consecutive movement/observation failures.")
                # Avoid choosing goals right at this tight spot again for 60 s.
                self.blocked.append((xy, self.now() + 60))
                self.back_up()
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
