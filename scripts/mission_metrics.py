"""Mission metrics. Distance is an odometry estimate, not ground truth."""
import json
from datetime import datetime
from math import hypot, isfinite
from pathlib import Path
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class MissionMetrics:
    def __init__(self, node):
        self.node = node
        self.start = self.end = None
        self.ids_received = False
        self.found = set()
        self.initial = []
        self.first_seen = {}
        self.distance = 0.0
        self.previous = None
        self.samples = 0
        self.valid = True
        self.failures = dict(planning=0, navigation=0, spin=0)
        self.rounds = 0
        self.ids_sub = node.create_subscription(String, '/markers/found_ids', self.on_ids, 10)
        self.odom_sub = node.create_subscription(Odometry, '/odom', self.on_odom, 100)

    def on_ids(self, msg):
        try:
            ids = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(ids, list) or not all(isinstance(x, str) for x in ids):
            return
        self.ids_received = True
        self.found.update(ids)
        if self.start is not None and self.end is None:
            for marker in ids:
                self.first_seen.setdefault(marker, max(0.0, self.node.now() - self.start))

    def begin(self):
        self.start = self.node.now()
        self.initial = sorted(self.found)
        self.first_seen = {marker: 0.0 for marker in self.initial}

    def on_odom(self, msg):
        if self.start is None or self.end is not None:
            return
        p = msg.pose.pose.position
        xy = (p.x, p.y)
        if not all(isfinite(v) for v in xy):
            self.valid = False
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        frames = (msg.header.frame_id, msg.child_frame_id)
        if self.previous is not None:
            old_stamp, old_xy, old_frames = self.previous
            if stamp <= old_stamp or frames != old_frames:
                self.valid = False
                return
            self.distance += hypot(xy[0] - old_xy[0], xy[1] - old_xy[1])
        self.previous = stamp, xy, frames
        self.samples += 1

    def finish(self, outcome):
        self.end = self.node.now()
        result = dict(
            strategy=self.node.args.strategy, outcome=outcome,
            success=outcome.startswith('MISSION SUCCESS'),
            simulation_start_s=self.start, simulation_end_s=self.end,
            simulation_elapsed_s=None if self.start is None else self.end - self.start,
            budget_simulation_s=self.node.args.timeout,
            rounds_entered=self.rounds, initial_markers=self.initial,
            markers_reported=sorted(self.found),
            marker_first_received_simulation_s=self.first_seen,
            failure_counts=self.failures,
            odometry_distance_m=self.distance if self.samples >= 2 and self.valid else None,
            odometry_samples=self.samples,
            notes='Distance is sampled /odom distance, not ground truth. Marker times are receipt times; initial markers count at zero. Distance excludes motion before the first odometry sample and after the stop decision. Separate marker topics may arrive in different orders.')
        folder = Path(self.node.args.results_dir).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'{self.node.args.strategy}_{datetime.now():%Y%m%d_%H%M%S_%f}.json'
        path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
        print(f'RESULT SAVED: {path}', flush=True)
        print(f"METRICS: elapsed={result['simulation_elapsed_s']} sim s; odometry distance={result['odometry_distance_m']} m; failures={self.failures}", flush=True)
