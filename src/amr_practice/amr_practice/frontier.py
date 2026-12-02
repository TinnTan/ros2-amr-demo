"""Find reachable exploration goals in a partially observed 2D map."""

from collections import deque
from math import ceil, cos, floor, hypot, sin

# Keep uncertain cells out of the traversable area as well.
FREE_THRESHOLD = 25
NEIGHBORS = ((1, 0), (-1, 0), (0, 1), (0, -1))


class Grid:
    def __init__(self, width, height, resolution, origin, data, yaw=0.0):
        if width <= 0 or height <= 0 or resolution <= 0 or len(data) != width * height:
            raise ValueError('Invalid occupancy grid')
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin = origin
        self.data = data
        self.cos = cos(yaw)
        self.sin = sin(yaw)

    def contains(self, cell):
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def value(self, cell):
        x, y = cell
        return self.data[y * self.width + x]

    def free(self, cell):
        return self.contains(cell) and 0 <= self.value(cell) <= FREE_THRESHOLD

    def cell(self, point):
        x = point[0] - self.origin[0]
        y = point[1] - self.origin[1]
        return (floor((self.cos * x + self.sin * y) / self.resolution),
                floor((-self.sin * x + self.cos * y) / self.resolution))

    def point(self, cell):
        x = (cell[0] + 0.5) * self.resolution
        y = (cell[1] + 0.5) * self.resolution
        return (self.origin[0] + self.cos * x - self.sin * y,
                self.origin[1] + self.sin * x + self.cos * y)

    def neighbors(self, cell):
        for dx, dy in NEIGHBORS:
            candidate = cell[0] + dx, cell[1] + dy
            if self.contains(candidate):
                yield candidate

    def path_is_known(self, points):
        """Check between path samples too, in case a planner skips cells."""
        if not points or not self.free(self.cell(points[0])):
            return False
        for start, end in zip(points, points[1:]):
            samples = max(1, ceil(hypot(end[0] - start[0], end[1] - start[1])
                                  / (self.resolution / 2)))
            for i in range(1, samples + 1):
                fraction = i / samples
                point = (start[0] + fraction * (end[0] - start[0]),
                         start[1] + fraction * (end[1] - start[1]))
                if not self.free(self.cell(point)):
                    return False
        return True


def frontier_candidates(grid, robot, target, visited=(), clearance=0.22, limit=16):
    """Return known free standoff points near unexplored cells, nearest goal first."""
    start = grid.cell(robot)
    if not grid.free(start):
        return []
    radius = ceil(clearance / grid.resolution)
    offsets = [(dx, dy) for dx in range(-radius, radius + 1)
               for dy in range(-radius, radius + 1)
               if hypot(dx, dy) * grid.resolution <= clearance]

    def has_room(cell):
        for dx, dy in offsets:
            other = cell[0] + dx, cell[1] + dy
            if not grid.free(other):
                return False
        return True

    # Traverse known free cells only. Nav2 checks the full route with its costmap.
    parent = {start: None}
    queue = deque([start])
    ranked = {}
    min_travel = 0.30
    while queue:
        cell = queue.popleft()
        adjacent = list(grid.neighbors(cell))
        if any(grid.value(other) == -1 for other in adjacent):
            candidate = cell
            for _ in range(radius + 3):
                if candidate == start or has_room(candidate):
                    break
                candidate = parent[candidate]
            else:
                candidate = start
            point = grid.point(candidate)
            travel = hypot(point[0] - robot[0], point[1] - robot[1])
            if candidate != start and travel >= min_travel:
                distance = hypot(point[0] - target[0], point[1] - target[1])
                ranked[point] = distance + 0.4 * travel
        for other in adjacent:
            if other not in parent and grid.free(other):
                parent[other] = cell
                queue.append(other)

    selected = []
    for point in sorted(ranked, key=ranked.get):
        if all(hypot(point[0] - old[0], point[1] - old[1]) >= 0.38
               for old in (*visited, *selected)):
            selected.append(point)
            if len(selected) >= limit:
                break
    return selected
