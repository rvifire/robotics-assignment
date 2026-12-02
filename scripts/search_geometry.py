"""Grid proposals and approximate camera coverage; no ROS dependency."""
from collections import deque
from math import ceil, cos, floor, hypot, pi, sin, sqrt


def neighbours(cell):
    r, c = cell
    return ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1))


def distances(starts, allowed, limit=None):
    result = {s: 0 for s in starts if s in allowed}
    queue = deque(result)
    while queue:
        cell = queue.popleft()
        step = result[cell]
        if limit is not None and step >= limit:
            continue
        for other in neighbours(cell):
            if other in allowed and other not in result:
                result[other] = step + 1
                queue.append(other)
    return result


def groups(cells):
    remaining = set(cells)
    result = []
    while remaining:
        group = set(distances([min(remaining)], remaining))
        remaining.difference_update(group)
        result.append(group)
    return sorted(result, key=lambda g: (-len(g), min(g)))


class Grid:
    def __init__(self, message):
        info = message.info
        q = info.origin.orientation
        if hypot(q.x, q.y, q.z) > 1e-6:
            raise ValueError("Rotated map origins are not supported.")
        self.width, self.height = info.width, info.height
        self.resolution = info.resolution
        self.ox, self.oy = info.origin.position.x, info.origin.position.y
        self.frame = message.header.frame_id
        if self.resolution <= 0 or len(message.data) != self.width * self.height:
            raise ValueError("Invalid occupancy grid.")
        self.free, self.unknown, self.occupied = set(), set(), set()
        for index, value in enumerate(message.data):
            cell = divmod(index, self.width)  # native ROS bottom-up rows
            target = self.free if value == 0 else self.unknown if value == -1 else self.occupied
            target.add(cell)

    def cell(self, x, y):
        return floor((y - self.oy) / self.resolution), floor((x - self.ox) / self.resolution)

    def world(self, cell):
        r, c = cell
        return self.ox + (c + .5) * self.resolution, self.oy + (r + .5) * self.resolution

    def inside(self, cell):
        r, c = cell
        return 0 <= r < self.height and 0 <= c < self.width

    def coverage_key(self, cell):
        x, y = self.world(cell)
        return floor(x / .10), floor(y / .10)

    def visible(self, cell, radius=.8, unknown_gain=False):
        """Geometric full-spin estimate. Stop at unknown or first obstacle.

        Frontier information gain preserves the old optimistic 8 m model:
        rays continue through unknown cells until a known obstacle is hit.
        """
        r, c = cell
        seen = set()
        step = self.resolution / 2
        for angle in range(360):
            dr, dc = sin(angle * pi / 180), cos(angle * pi / 180)
            for i in range(1, ceil(radius / step) + 1):
                length = i * step
                if length > radius:
                    break
                other = (floor(r + .5 + dr * length / self.resolution),
                         floor(c + .5 + dc * length / self.resolution))
                if not self.inside(other):
                    break
                if other in self.occupied:
                    if not unknown_gain:
                        seen.add(self.coverage_key(other))
                    break
                if other in self.unknown:
                    if unknown_gain and length >= .10:
                        seen.add(other)
                    elif not unknown_gain:
                        break
                elif not unknown_gain:
                    seen.add(self.coverage_key(other))
        return seen

    def start_clear(self, position, radius):
        """Check the actual circular start against occupied cell rectangles.
        Unknown footprint cells retain the existing start-escape policy.
        Candidate goal clearance still uses the original conservative erosion.
        """
        x, y = position
        if self.cell(x, y) not in self.free:
            return False
        if (x - radius <= self.ox or y - radius <= self.oy or
                x + radius >= self.ox + self.width * self.resolution or
                y + radius >= self.oy + self.height * self.resolution):
            return False
        lo_r, lo_c = self.cell(x - radius, y - radius)
        hi_r, hi_c = self.cell(x + radius, y + radius)
        for r in range(lo_r, hi_r + 1):
            for c in range(lo_c, hi_c + 1):
                if (r, c) not in self.occupied:
                    continue
                left, bottom = self.ox + c * self.resolution, self.oy + r * self.resolution
                dx = max(left - x, 0., x - left - self.resolution)
                dy = max(bottom - y, 0., y - bottom - self.resolution)
                if dx * dx + dy * dy <= radius * radius + 1e-12:
                    return False
        return True

    def traversable(self, start, radius):
        """Strict known-free goal cells; a bounded start escape can tolerate
        unknown footprint cells, but never known obstacles or map boundaries.
        Every resulting proposal must also pass Nav2's path check.
        """
        check = radius + self.resolution / sqrt(2)
        n = ceil(check / self.resolution)
        offsets = [(r, c) for r in range(-n, n + 1) for c in range(-n, n + 1)
                   if hypot(r, c) * self.resolution <= check]
        strict, escape = set(), set()
        for cell in self.free:
            r, c = cell
            footprint = [(r + dr, c + dc) for dr, dc in offsets]
            if all(other in self.free for other in footprint):
                strict.add(cell)
            elif hypot(r - start[0], c - start[1]) * self.resolution <= .5:
                if all(self.inside(other) and other not in self.occupied for other in footprint):
                    escape.add(cell)
        return strict, strict | escape


def candidates(grid, position, strategy, history, covered, blocked,
               radius=.32, min_distance=.50, search_only=False):
    """Return separately ranked frontier and shared fallback proposals."""
    start = grid.cell(*position)
    if start not in grid.free:
        raise ValueError("Robot centre is not in known free space; inspect map/TF.")
    safe, allowed = grid.traversable(start, radius)
    if start not in allowed:
        if not grid.start_clear(position, radius):
            raise ValueError("Start footprint intersects an obstacle or map boundary.")
        # The occupied-cell erosion is centred on a cell, not the actual robot.
        # Admit only this verified start; keep every goal and other cell unchanged.
        allowed.add(start)
    travel = distances([start], allowed)

    def eligible(cell, exclusions, minimum):
        xy = grid.world(cell)
        return (cell in safe and cell in travel
                and hypot(xy[0] - position[0], xy[1] - position[1]) >= minimum
                and all(hypot(xy[0] - x, xy[1] - y) > .30 for x, y in exclusions))

    goals = set()
    if not search_only:
        large_unknown = set().union(*(g for g in groups(grid.unknown) if len(g) >= 100))
        reachable = distances([start], grid.free)
        frontiers = {c for c in reachable if any(n in large_unknown for n in neighbours(c))}
        for group in groups(frontiers):
            nearby = distances(group, grid.free, round(.8 / grid.resolution))
            options = [c for c in nearby.keys() & travel.keys()
                       if eligible(c, list(history) + list(blocked), min_distance)]
            if options:
                goals.add(min(options, key=lambda c: (nearby[c], travel[c], c)))
    if strategy == "most-visible":
        frontier = sorted(goals, key=lambda c: (-len(grid.visible(c, 8., True)), travel[c], c))
    else:
        frontier = sorted(goals, key=lambda c: (travel[c], c))

    # One candidate per 0.4 m world bin; deterministic and independent of strategy.
    bins = {}
    for cell in sorted(travel, key=lambda c: (travel[c], c)):
        if eligible(cell, blocked, .35):
            x, y = grid.world(cell)
            bins.setdefault((floor(x / .4), floor(y / .4)), cell)
    search = []
    for cell in bins.values():
        gain = len(grid.visible(cell) - covered)
        if gain:
            score = gain / (1 + travel[cell] * grid.resolution)
            search.append((cell, score, gain))
    search.sort(key=lambda item: (-item[1], travel[item[0]], item[0]))
    return frontier, [item[0] for item in search], travel
