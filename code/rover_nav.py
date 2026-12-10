# -*- coding: utf-8 -*-
"""
WAVE ROVER — планування шляху на сітці (v2.10). Спільне для автокартографування, поїздки за точками на карті
і повернення на старт у тестах.

Сітка 5 см: зайняті клітинки (перешкоди), вільні (промінь лідара пройшов) і невідомі.
  * відстань до найближчої перешкоди — хвиля від зайнятих клітинок (8-зв'язна, «шахова» метрика);
  * клітинка прохідна, якщо до перешкоди ≥ robot_r (півширина ровера + запас);
  * ціна кроку росте біля перешкод (soft_r) — шлях тримається середини проходу;
  * невідомі клітинки: заборонені або дорожчі (unknown_cost);
  * A* (8 сусідів), потім спрощення лінією видимості → кілька точок маршруту.
Біля старту дозволено вужчий прохід (escape_r): ровер, що вже стоїть впритул до перешкоди, має змогу виїхати.
"""
import heapq
import math

CELL = 0.05
SQ2 = math.sqrt(2.0)
N8 = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))


def cell_of(x, y, c=CELL):
    return int(math.floor(x / c)), int(math.floor(y / c))


def center(k, c=CELL):
    return (k[0] + 0.5) * c, (k[1] + 0.5) * c


def ray_cells(a, b):
    """Integer cells from a to b (Bresenham), both ends included."""
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1 - x0), -abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx + dy
    out = []
    while True:
        out.append((x0, y0))
        if x0 == x1 and y0 == y1:
            return out
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


class Grid:
    """occ: set of occupied cells; free: set of known free cells (None = everything not occupied is free)."""

    def __init__(self, occ, free=None, cell=CELL, robot_r=0.17, soft_r=0.40, max_d=0.8):
        self.c = cell
        self.occ = set(occ)
        self.free = free
        self.robot_r = robot_r
        self.soft_r = soft_r
        self.dist = self._wave(int(math.ceil(max_d / cell)))
        self.max_d = max_d

    @classmethod
    def from_scans(cls, views, cell=CELL, max_r=4.0, **kw):
        """views: [(x0, y0, [(X, Y) world points of that scan]), ...] -> occupied hits + ray-traced free cells."""
        occ, free = set(), set()
        for (x0, y0, pts) in views:
            o = cell_of(x0, y0, cell)
            for (X, Y) in pts:
                if math.hypot(X - x0, Y - y0) > max_r:
                    continue
                h = cell_of(X, Y, cell)
                occ.add(h)
                cells = ray_cells(o, h)
                free.update(cells[:-1])
        free -= occ
        return cls(occ, free, cell, **kw)

    @classmethod
    def from_logodds(cls, lo, map_res, cell=CELL, occ_th=0.8, free_th=-0.6, **kw):
        f = max(1, int(round(cell / map_res)))
        occ, free = set(), set()
        for (ix, iy), v in lo.items():
            k = (ix // f, iy // f) if f > 1 else (ix, iy)
            if v > occ_th:
                occ.add(k)
            elif v < free_th:
                free.add(k)
        free -= occ
        return cls(occ, free, cell if f > 1 else map_res, **kw)

    def add_obstacles(self, pts):
        """Live points (world, m) added as obstacles; the distance field is updated around them."""
        new = {cell_of(x, y, self.c) for x, y in pts} - self.occ
        if not new:
            return 0
        self.occ |= new
        if self.free is not None:
            self.free -= new
        lim = int(math.ceil(self.max_d / self.c))
        q = [(0.0, k) for k in new]
        for k in new:
            self.dist[k] = 0.0
        heapq.heapify(q)
        while q:
            d, k = heapq.heappop(q)
            if d > self.dist.get(k, 1e9) or d >= lim:
                continue
            for dx, dy in N8:
                n = (k[0] + dx, k[1] + dy)
                nd = d + (SQ2 if dx and dy else 1.0)
                if nd < self.dist.get(n, 1e9) and nd <= lim:
                    self.dist[n] = nd
                    heapq.heappush(q, (nd, n))
        return len(new)

    def _wave(self, lim):
        dist = {k: 0.0 for k in self.occ}
        q = [(0.0, k) for k in self.occ]
        heapq.heapify(q)
        while q:
            d, k = heapq.heappop(q)
            if d > dist.get(k, 1e9) or d >= lim:
                continue
            for dx, dy in N8:
                n = (k[0] + dx, k[1] + dy)
                nd = d + (SQ2 if dx and dy else 1.0)
                if nd < dist.get(n, 1e9) and nd <= lim:
                    dist[n] = nd
                    heapq.heappush(q, (nd, n))
        return dist

    def clearance(self, k):
        """Distance from the cell centre to the nearest obstacle, m (max_d if far)."""
        d = self.dist.get(k)
        return self.max_d if d is None else d * self.c

    def known(self, k):
        return self.free is None or k in self.free or k in self.occ

    def passable(self, k, r=None, unknown_ok=False):
        if k in self.occ:
            return False
        if not unknown_ok and self.free is not None and k not in self.free:
            return False
        return self.clearance(k) >= (self.robot_r if r is None else r)

    def step_cost(self, k):
        d = self.clearance(k)
        if d >= self.soft_r:
            return 0.0
        z = (self.soft_r - d) / max(1e-6, self.soft_r - self.robot_r)
        return 3.0 * z * z

    def segment_ok(self, a, b, r=None, unknown_ok=False):
        r = self.robot_r if r is None else r
        for k in ray_cells(cell_of(a[0], a[1], self.c), cell_of(b[0], b[1], self.c)):
            if not self.passable(k, r, unknown_ok):
                return False
        return True

    def nearest_passable(self, x, y, within=0.5, unknown_ok=False):
        k0 = cell_of(x, y, self.c)
        if self.passable(k0, unknown_ok=unknown_ok):
            return k0
        n = int(math.ceil(within / self.c))
        best = None
        for dx in range(-n, n + 1):
            for dy in range(-n, n + 1):
                k = (k0[0] + dx, k0[1] + dy)
                d = math.hypot(dx, dy)
                if d <= n and self.passable(k, unknown_ok=unknown_ok) and (best is None or d < best[0]):
                    best = (d, k)
        return best[1] if best else None

    def plan(self, start, goal, unknown_cost=None, escape_r=0.35, goal_tol=0.0, max_nodes=60000):
        """start, goal: (x, y) m. unknown_cost None -> unknown cells forbidden, else extra cost per step.
        Returns a list of (x, y) cell centres from start to goal, or None."""
        c = self.c
        s = cell_of(start[0], start[1], c)
        unknown_ok = unknown_cost is not None
        g = self.nearest_passable(goal[0], goal[1], max(0.3, goal_tol), unknown_ok)
        if g is None:
            return None
        esc_n = escape_r / c
        relaxed = 0.6 * self.robot_r

        def ok(k):
            if k in self.occ:
                return False
            if math.hypot(k[0] - s[0], k[1] - s[1]) <= esc_n:      # near the start: narrower passage allowed
                return self.clearance(k) >= relaxed
            return self.passable(k, unknown_ok=unknown_ok)

        def h(k):
            return math.hypot(k[0] - g[0], k[1] - g[1])
        openq = [(h(s), 0.0, s)]
        came = {s: None}
        cost = {s: 0.0}
        n = 0
        while openq and n < max_nodes:
            n += 1
            _, gc, k = heapq.heappop(openq)
            if gc > cost.get(k, 1e18):
                continue
            if k == g:
                path = []
                while k is not None:
                    path.append(center(k, c))
                    k = came[k]
                return path[::-1]
            for dx, dy in N8:
                q = (k[0] + dx, k[1] + dy)
                if not ok(q):
                    continue
                if dx and dy and not (ok((k[0] + dx, k[1])) and ok((k[0], k[1] + dy))):
                    continue                                   # no corner cutting
                st = (SQ2 if dx and dy else 1.0) * (1.0 + self.step_cost(q) +
                                                     (unknown_cost if unknown_ok and not self.known(q) else 0.0))
                nc = gc + st
                if nc < cost.get(q, 1e18):
                    cost[q] = nc
                    came[q] = k
                    heapq.heappush(openq, (nc + h(q), nc, q))
        return None

    def simplify(self, path, unknown_ok=False, max_seg=0.8, want_r=0.26):
        """Line-of-sight shortcut of the cell path -> waypoints (start excluded, goal included). A shortcut may not
        come closer to obstacles than the planned cells it replaces (up to want_r): the soft cost of the planner
        keeps the route in the middle of a passage and the shortcut must not undo that at corners."""
        if not path or len(path) < 2:
            return list(path[1:]) if path else []
        cl = [self.clearance(cell_of(p[0], p[1], self.c)) for p in path]
        out = []
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1:
                a, b = path[i], path[j]
                need = min(want_r, min(cl[i + 1:j + 1])) - 0.5 * self.c
                if i == 0:
                    need = min(need, 0.6 * self.robot_r)     # the start may be in a narrow place
                if math.hypot(b[0] - a[0], b[1] - a[1]) <= max_seg and \
                        self._seg_clear(a, b, max(need, 0.6 * self.robot_r), unknown_ok):
                    break
                j -= 1
            out.append(path[j])
            i = j
        return out

    def _seg_clear(self, a, b, r, unknown_ok):
        cells = ray_cells(cell_of(a[0], a[1], self.c), cell_of(b[0], b[1], self.c))
        for idx, k in enumerate(cells):
            if k in self.occ or (not unknown_ok and self.free is not None and k not in self.free and idx > 0):
                return False
            if idx > 0 and self.clearance(k) < r:
                return False
        return True

    def path_blocked(self, wps, pose_xy, ahead=1.5, r=None):
        """True if the remaining route (within `ahead` m) now crosses a cell that is not passable."""
        r = 0.8 * (self.robot_r if r is None else r)
        pts = [pose_xy] + list(wps)
        left = ahead
        for a, b in zip(pts, pts[1:]):
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            cells = ray_cells(cell_of(a[0], a[1], self.c), cell_of(b[0], b[1], self.c))
            for idx, k in enumerate(cells):
                if idx < 3 and a is pose_xy:
                    continue                                     # the rover's own footprint
                if k in self.occ or self.clearance(k) < r:
                    return True
            left -= L
            if left <= 0:
                break
        return False


def best_axis(scan_pts, half_w=0.15, step_deg=10):
    """For an in-place reposition: the rover-frame axis (deg, CCW) along which min(free ahead, free behind) is
    largest. scan_pts: [(x, y)] in the rover frame (m). Returns (angle_deg, front_m, back_m)."""
    best = None
    for a in range(0, 180, step_deg):
        ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
        f = b = 6.0
        for (x, y) in scan_pts:
            u = x * ca + y * sa
            v = -x * sa + y * ca
            if abs(v) <= half_w:
                if u > 0:
                    f = min(f, u)
                else:
                    b = min(b, -u)
        sc = min(f, b)
        if best is None or sc > best[3] + 1e-6:
            best = (a, f, b, sc)
    return best[0], best[1], best[2]
