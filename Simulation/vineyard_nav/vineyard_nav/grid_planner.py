"""
Step 5b: a small map of the headland and the A* path search on it.

The map is a grid of `res` x `res` m cells (default 10 cm) covering only the area around the
turn. Cells are marked occupied by the vine rows (from the vineyard file) and by everything
the LiDAR sees (posts, anchors, a tractor, a person).

For every cell the distance to the nearest occupied cell is worked out (a "distance
transform"). Then:
  closer than `hard_radius`   forbidden: the rover would touch it (it is 0.6 m wide and turns
                              on the spot, so 0.5 m keeps the corners clear)
  closer than `soft_radius`   allowed, but costs extra: paths keep a comfortable distance

A*: start at the rover's cell and always expand the cell with the lowest
    (cost so far) + (straight-line distance to the goal),
which finds the cheapest path without trying everything. Steps go to the 8 neighbours.

Smoothing: the grid path zig-zags from cell to cell, so it is shortened to a few straight
segments wherever the straight line stays at least `smooth_clearance` from everything.
"""
import heapq
import math

SQRT2 = math.sqrt(2.0)


class GridMap:
    def __init__(self, x_min, y_min, x_max, y_max, res=0.1, hard_radius=0.5, soft_radius=1.0,
                 soft_cost=4.0, smooth_clearance=0.6):
        self.res = res
        self.x0, self.y0 = x_min, y_min
        self.nx = int(math.ceil((x_max - x_min) / res)) + 1
        self.ny = int(math.ceil((y_max - y_min) / res)) + 1
        self.hard, self.soft, self.soft_cost = hard_radius, soft_radius, soft_cost
        self.smooth_clearance = smooth_clearance
        self.occupied = set()
        self.dist = None

    # ── coordinates ───────────────────────────────────────────────────────────
    def cell(self, x, y):
        return int(round((x - self.x0) / self.res)), int(round((y - self.y0) / self.res))

    def centre(self, c):
        return self.x0 + c[0] * self.res, self.y0 + c[1] * self.res

    def inside(self, c):
        return 0 <= c[0] < self.nx and 0 <= c[1] < self.ny

    # ── building ──────────────────────────────────────────────────────────────
    def add_point(self, x, y):
        c = self.cell(x, y)
        if self.inside(c):
            self.occupied.add(c)
        self.dist = None

    def add_segment(self, x0, y0, x1, y1):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / (self.res / 2)))
        for i in range(n + 1):
            self.add_point(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n)

    def _distances(self):
        """Distance (m) from every cell to the nearest occupied one, up to soft_radius
        (8-neighbour chamfer distances, breadth-first from all occupied cells at once)."""
        limit = self.soft + self.res
        dist = {}
        heap = [(0.0, c) for c in self.occupied]
        for c in self.occupied:
            dist[c] = 0.0
        heapq.heapify(heap)
        while heap:
            d, c = heapq.heappop(heap)
            if d > dist.get(c, 1e9):
                continue
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nc = (c[0] + dx, c[1] + dy)
                    if not self.inside(nc):
                        continue
                    nd = d + self.res * (SQRT2 if dx and dy else 1.0)
                    if nd < limit and nd < dist.get(nc, 1e9):
                        dist[nc] = nd
                        heapq.heappush(heap, (nd, nc))
        self.dist = dist

    def clearance(self, c):
        if self.dist is None:
            self._distances()
        return self.dist.get(c, float('inf'))

    def blocked(self, c):
        return not self.inside(c) or self.clearance(c) < self.hard

    def cost(self, c):
        d = self.clearance(c)
        return 0.0 if d >= self.soft else self.soft_cost * (self.soft - d) / (self.soft - self.hard)

    # ── A* ────────────────────────────────────────────────────────────────────
    def astar(self, start_xy, goal_xy):
        """Path [(x, y), ...] from start to goal, or None. A start or goal inside the safety
        margin is allowed (the rover may already stand there); the path just has to leave it."""
        if self.dist is None:
            self._distances()
        start, goal = self.cell(*start_xy), self.cell(*goal_xy)
        if not self.inside(start) or not self.inside(goal):
            return None
        free_zone = {start, goal}

        def ok(c):
            return self.inside(c) and (c in free_zone or not self.blocked(c)
                                       or (self.clearance(c) >= self.res and _near(c, start)))

        def _near(c, s):
            return abs(c[0] - s[0]) <= 3 and abs(c[1] - s[1]) <= 3

        def h(c):
            return math.hypot(c[0] - goal[0], c[1] - goal[1]) * self.res

        open_heap = [(h(start), 0.0, start)]
        came = {start: None}
        g = {start: 0.0}
        while open_heap:
            _, gc, c = heapq.heappop(open_heap)
            if c == goal:
                break
            if gc > g[c]:
                continue
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nc = (c[0] + dx, c[1] + dy)
                    if not ok(nc):
                        continue
                    step = self.res * (SQRT2 if dx and dy else 1.0)
                    ng = gc + step * (1.0 + self.cost(nc))
                    if ng < g.get(nc, 1e18):
                        g[nc] = ng
                        came[nc] = c
                        heapq.heappush(open_heap, (ng + h(nc), ng, nc))
        if goal not in came:
            return None
        cells = []
        c = goal
        while c is not None:
            cells.append(c)
            c = came[c]
        cells.reverse()
        path = self._smooth(cells)
        pts = [self.centre(c) for c in path]
        pts[0], pts[-1] = tuple(start_xy), tuple(goal_xy)
        return pts

    def _line_clear(self, a, b):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
        for i in range(n + 1):
            c = (round(a[0] + (b[0] - a[0]) * i / max(n, 1)), round(a[1] + (b[1] - a[1]) * i / max(n, 1)))
            if self.clearance(c) < self.smooth_clearance:
                return False
        return True

    def _smooth(self, cells):
        """Keep only the corners: jump ahead as far as a straight line stays clear."""
        if len(cells) <= 2:
            return cells
        out = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self._line_clear(cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def path_blocked(self, path):
        """Is any part of an existing path now inside the forbidden margin?"""
        for (x0, y0), (x1, y1) in zip(path, path[1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / self.res))
            for i in range(n + 1):
                c = self.cell(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n)
                if self.inside(c) and self.clearance(c) < self.hard * 0.8:
                    return True
        return False
