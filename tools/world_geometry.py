#!/usr/bin/env python3
"""Shared 2-D geometry helpers for Phase-2 world generation/validation.

Pure standard library (no ROS / numpy) so it can be used offline before any
ROS process is started.  Shapes are axis-aligned boxes or circles; the robot
is represented as a circle of radius ROBOT_RADIUS.
"""
import heapq
import math
from dataclasses import dataclass

WORLD_HALF = 10.0          # world is 20 x 20 m, walls centred on +/-10
WALL_T = 0.10
WALL_H = 0.50
INNER = WORLD_HALF - WALL_T / 2.0   # inner wall surface at +/-9.95
ROBOT_RADIUS = 0.30
ROT_CLEAR = 0.55
OBJECT_SIZE = 0.10
GRASP_DIST = 0.44
STAGING_DIST = 0.75
CORRIDOR_LEN = 1.10
CORRIDOR_WIDTH = 0.90
TARGET_MIN = 1.20
TARGET_MAX = 2.50
TARGET_SEP = 2.00
OBJECT_SEP = 3.00
SPAWN_CLEAR = 0.85
MIN_OBSTACLE_GAP = 0.75
WALL_GAP = 0.85
MIN_ROUTE_OBJECT_CLEAR = 0.70
GRID_RES = 0.05
INFLATE_MARGIN = 0.02


@dataclass
class Shape:
    name: str
    kind: str               # 'box' or 'cylinder'
    x: float
    y: float
    hx: float = 0.0
    hy: float = 0.0
    r: float = 0.0
    height: float = 0.50


def box_shape(name, x, y, sx, sy, height=0.5):
    return Shape(name, 'box', float(x), float(y),
                 hx=sx / 2.0, hy=sy / 2.0, height=float(height))


def circle_shape(name, x, y, r, height=0.5):
    return Shape(name, 'cylinder', float(x), float(y), r=float(r),
                 height=float(height))


def object_shape(name, obj):
    return Shape(name, 'box', float(obj['x']), float(obj['y']),
                 hx=OBJECT_SIZE / 2.0, hy=OBJECT_SIZE / 2.0, height=OBJECT_SIZE)


def point_distance(shape, px, py):
    """Distance from point to the shape boundary (0 inside)."""
    if shape.kind == 'box':
        dx = max(abs(px - shape.x) - shape.hx, 0.0)
        dy = max(abs(py - shape.y) - shape.hy, 0.0)
        return math.hypot(dx, dy)
    return max(math.hypot(px - shape.x, py - shape.y) - shape.r, 0.0)


def shape_distance(a, b):
    """Edge-to-edge distance between two shapes (0 if overlapping)."""
    if a.kind == 'box' and b.kind == 'box':
        dx = max(abs(a.x - b.x) - a.hx - b.hx, 0.0)
        dy = max(abs(a.y - b.y) - a.hy - b.hy, 0.0)
        return math.hypot(dx, dy)
    if a.kind == 'cylinder' and b.kind == 'cylinder':
        return max(math.hypot(a.x - b.x, a.y - b.y) - a.r - b.r, 0.0)
    if a.kind == 'box':
        return max(point_distance(a, b.x, b.y) - b.r, 0.0)
    return max(point_distance(b, a.x, a.y) - a.r, 0.0)


def segment_point_distance(p, q, x, y):
    """Distance from point (x,y) to segment p->q."""
    px, py = p
    qx, qy = q
    vx, vy = qx - px, qy - py
    wx, wy = x - px, y - py
    vv = vx * vx + vy * vy
    if vv <= 1e-12:
        return math.hypot(wx, wy)
    t = max(0.0, min(1.0, (wx * vx + wy * vy) / vv))
    cx, cy = px + t * vx, py + t * vy
    return math.hypot(x - cx, y - cy)


def segment_intersects_shape(shape, p, q, inflate=0.0):
    if shape.kind == 'cylinder':
        return segment_point_distance(p, q, shape.x, shape.y) <= shape.r + inflate
    x0, y0 = p
    x1, y1 = q
    dx, dy = x1 - x0, y1 - y0
    tmin, tmax = 0.0, 1.0
    for orig, d, centre, half in ((x0, dx, shape.x, shape.hx + inflate),
                                  (y0, dy, shape.y, shape.hy + inflate)):
        lo, hi = centre - half, centre + half
        if abs(d) < 1e-12:
            if orig < lo or orig > hi:
                return False
        else:
            t1 = (lo - orig) / d
            t2 = (hi - orig) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def segment_shape_distance(shape, p, q, step=0.02):
    """Minimum edge-to-edge distance between segment p->q and shape."""
    if segment_intersects_shape(shape, p, q, 0.0):
        return 0.0
    best = min(point_distance(shape, p[0], p[1]),
               point_distance(shape, q[0], q[1]))
    length = math.hypot(q[0] - p[0], q[1] - p[1])
    n = max(1, int(length / step))
    for i in range(1, n):
        t = i / n
        x = p[0] + t * (q[0] - p[0])
        y = p[1] + t * (q[1] - p[1])
        best = min(best, point_distance(shape, x, y))
    return best


def corridor_rect(obj, axis):
    """Axis-aligned corridor rectangle for an object/approach axis.

    Returns Shape(kind='box') covering from the object centre 1.10 m back
    along -axis, with total width 0.90 m.
    """
    ax, ay = axis
    cx = obj['x'] - 0.5 * CORRIDOR_LEN * ax
    cy = obj['y'] - 0.5 * CORRIDOR_LEN * ay
    if abs(ax) > 0.5:
        hx, hy = CORRIDOR_LEN / 2.0, CORRIDOR_WIDTH / 2.0
    else:
        hx, hy = CORRIDOR_WIDTH / 2.0, CORRIDOR_LEN / 2.0
    return Shape('corridor', 'box', cx, cy, hx=hx, hy=hy)


def rect_inside_bounds(rect, limit):
    return (abs(rect.x) + rect.hx <= limit
            and abs(rect.y) + rect.hy <= limit)


def corridor_pose(obj, axis, dist):
    ax, ay = axis
    yaw = math.atan2(ay, ax)
    return {'x': round(obj['x'] - dist * ax, 3),
            'y': round(obj['y'] - dist * ay, 3),
            'yaw': round(yaw, 6)}


class Grid:
    """0.05 m occupancy grid inflated by robot radius + margin."""

    def __init__(self, shapes, res=GRID_RES,
                 inflate=ROBOT_RADIUS + INFLATE_MARGIN,
                 bounds=INNER - ROBOT_RADIUS - INFLATE_MARGIN):
        self.res = res
        self.bounds = bounds
        self.n = int(round(2.0 * bounds / res)) + 1
        self.inflate = inflate
        self.blocked = bytearray(self.n * self.n)
        for s in shapes:
            if s.kind == 'box':
                rx, ry = s.hx + inflate, s.hy + inflate
            else:
                rx = ry = s.r + inflate
            i0 = max(0, int(math.floor((s.x - rx + bounds) / res)))
            i1 = min(self.n - 1, int(math.ceil((s.x + rx + bounds) / res)))
            j0 = max(0, int(math.floor((s.y - ry + bounds) / res)))
            j1 = min(self.n - 1, int(math.ceil((s.y + ry + bounds) / res)))
            for j in range(j0, j1 + 1):
                y = -bounds + j * res
                row = j * self.n
                for i in range(i0, i1 + 1):
                    x = -bounds + i * res
                    if point_distance(s, x, y) <= inflate:
                        self.blocked[row + i] = 1

    def cell(self, x, y):
        i = int(round((x + self.bounds) / self.res))
        j = int(round((y + self.bounds) / self.res))
        if i < 0 or j < 0 or i >= self.n or j >= self.n:
            return None
        return i, j

    def free_cell(self, i, j):
        return (0 <= i < self.n and 0 <= j < self.n
                and self.blocked[j * self.n + i] == 0)

    def is_free_xy(self, x, y):
        c = self.cell(x, y)
        return c is not None and self.free_cell(*c)


def astar(grid, start, goal):
    """8-connected A* on grid.  Returns list of (x,y) or None."""
    sc = grid.cell(start[0], start[1])
    gc = grid.cell(goal[0], goal[1])
    if sc is None or gc is None:
        return None
    if not grid.free_cell(*sc) or not grid.free_cell(*gc):
        return None
    gi, gj = gc
    res = grid.res

    def h(i, j):
        dx, dy = abs(i - gi), abs(j - gj)
        return (max(dx, dy) + (math.sqrt(2.0) - 1.0) * min(dx, dy)) * res

    open_heap = [(h(*sc), 0.0, sc[0], sc[1])]
    gscore = {sc: 0.0}
    came = {}
    dirs = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)))
    while open_heap:
        _f, g, i, j = heapq.heappop(open_heap)
        if (i, j) == gc:
            path = [(i, j)]
            cur = (i, j)
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            pts = [(-grid.bounds + ci * res, -grid.bounds + cj * res)
                   for ci, cj in path]
            # Keep exact start/goal rounded to grid may differ slightly; add
            # exact endpoints for length reporting when distinct.
            if math.hypot(pts[0][0] - start[0], pts[0][1] - start[1]) > 1e-9:
                pts.insert(0, (start[0], start[1]))
            if math.hypot(pts[-1][0] - goal[0], pts[-1][1] - goal[1]) > 1e-9:
                pts.append((goal[0], goal[1]))
            return pts
        if g > gscore.get((i, j), 1e18) + 1e-9:
            continue
        for di, dj, cost in dirs:
            ni, nj = i + di, j + dj
            if not grid.free_cell(ni, nj):
                continue
            if di != 0 and dj != 0:
                if not grid.free_cell(i + di, j) or not grid.free_cell(i, j + dj):
                    continue
            ng = g + cost * res
            node = (ni, nj)
            if ng < gscore.get(node, 1e18):
                gscore[node] = ng
                came[node] = (i, j)
                heapq.heappush(open_heap, (ng + h(ni, nj), ng, ni, nj))
    return None


def path_length(path):
    return sum(math.hypot(path[k + 1][0] - path[k][0],
                          path[k + 1][1] - path[k][1])
               for k in range(len(path) - 1))


def path_min_clearance(path, shapes, radius=ROBOT_RADIUS):
    best = 1e9
    for x, y in path:
        for s in shapes:
            best = min(best, point_distance(s, x, y) - radius)
    return best


def disk_clearance(shapes, x, y, radius):
    """Minimum edge distance from disk boundary to any shape."""
    if not shapes:
        return 1e9
    return min(point_distance(s, x, y) for s in shapes) - radius
