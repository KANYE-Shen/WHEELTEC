"""Grid coordinates are (column, row), at cell centres. Public goals are in map metres."""
from dataclasses import dataclass
from math import atan2, cos, radians, sin
from time import perf_counter

import cv2
import numpy as np

FOV = radians(58.4)
VIEW_RANGE = 2.45
VIEW_CLEARANCE = .32
# Group gains smaller than one observation stop so a few cells cannot force a detour.
STOP_AREA = np.pi * VIEW_CLEARANCE**2
BROAD_VIEW = 2*STOP_AREA
# Pedestrian radius + corner sweep + goal tolerance + ~7 cm margin.
STOP_CLEARANCE = .62
# A transit stop may be followed by an in-place turn: 16 cm goal tolerance
# plus the 19.1 cm corner sweep, rounded up to whole centimetres.
TRANSIT_CLEARANCE = .36
LIVE_WINDOW = .9
K3 = np.ones((3, 3), np.uint8)


@dataclass(frozen=True)
class Geometry:
    shape: tuple
    res: float
    origin: tuple

    def cells(self, x, y):
        ox, oy, a = self.origin
        x, y = x-ox, y-oy
        return ((x*cos(a)+y*sin(a))/self.res-.5, (y*cos(a)-x*sin(a))/self.res-.5)

    def world(self, u, v):
        ox, oy, a = self.origin
        x, y = (u+.5)*self.res, (v+.5)*self.res
        return ox+x*cos(a)-y*sin(a), oy+x*sin(a)+y*cos(a)

    def inside(self, u, v):
        h, w = self.shape
        return (u >= 0) & (v >= 0) & (u < w) & (v < h)


class AstraCoverage:
    geometry = None

    def align(self, geometry):
        old = self.geometry
        if old == geometry:
            return
        bitmap = np.zeros(geometry.shape, np.uint8)
        if old:
            v, u = np.nonzero(self.seen)
        self.geometry, self.seen = geometry, bitmap
        if old:
            self._project(*old.world(u, v))

    def _project(self, x, y):
        u, v = np.rint(self.geometry.cells(x, y)).astype(np.int32)
        valid = self.geometry.inside(u, v)
        self.seen[v[valid], u[valid]] = 1

    def mark(self, pose, points):
        x, y, yaw = pose
        a, b = points.T
        r = np.hypot(a, b)
        ok = (r >= .62) & (r <= 2.5)
        a, b = a[ok], b[ok]
        self._project(x+a*cos(yaw)-b*sin(yaw), y+b*cos(yaw)+a*sin(yaw))

    def update(self, pose, ranges):
        g = self.geometry
        x, y, yaw = pose
        r = np.asarray(ranges)
        valid = np.isfinite(r) & (r >= .65)
        angles = np.linspace(-FOV/2, FOV/2, r.size+1) + yaw-g.origin[2]
        rays = np.column_stack((np.cos(angles), np.sin(angles))) / g.res
        start = np.array(g.cells(x, y))
        inner = start + .62*rays
        length = np.where(valid, np.minimum(r, VIEW_RANGE), 0)[:, None]
        quads = np.stack((inner[:-1], start+length*rays[:-1],
                          start+length*rays[1:], inner[1:]), axis=1)
        # Fixed sensor sectors, independent of raster dimensions. OpenCV scan converts.
        for sector in np.rint(quads[valid]*256).astype(np.int32):
            cv2.fillConvexPoly(self.seen, sector, 1, shift=8)


def reachability(grid, g, pose, clearance, snap_radius=.45):
    esdf = cv2.distanceTransform((grid < 50).astype(np.uint8), cv2.DIST_L2, 5)*g.res
    safe = (grid >= 0) & (grid < 50) & (esdf >= clearance)
    _, labels = cv2.connectedComponents(safe.astype(np.uint8), connectivity=8)
    x, y = g.cells(*pose[:2])
    u, v = round(x), round(y)
    if not g.inside(u, v) or not safe[v, u]:
        rows, cols = np.nonzero(safe)
        d2 = (cols-x)**2 + (rows-y)**2
        if not d2.size or d2.min() > (snap_radius/g.res)**2:
            return esdf, np.zeros_like(safe)
        i = d2.argmin()
        u, v = cols[i], rows[i]
    return esdf, labels == labels[v, u]


def components(mask, minimum, maximum=np.inf):
    _, _, stats, centres = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    sizes = stats[1:, cv2.CC_STAT_AREA]
    ok = (sizes >= minimum) & (sizes <= maximum)
    return np.column_stack((centres[1:][ok], sizes[ok]))


def sight(blocked, x, y, u, v, skip=0):
    """Batched, half-cell ray sampling. Exclude the target itself."""
    dx, dy = u-x, v-y
    n = max(2, int(np.ceil(np.hypot(dx, dy).max()*2)))
    t = np.arange(1, n)[:, None]/n
    col = np.rint(x+t*dx).astype(np.int32)
    row = np.rint(y+t*dy).astype(np.int32)
    hit = blocked[row, col]
    if skip:
        hit &= (1-t)*np.hypot(dx, dy) > skip
    return ~hit.any(axis=0)


def frontier_gain(grid, g, x, y, heading):
    """Potential new m² in the observation sector, in grid coordinates."""
    radius = VIEW_RANGE/g.res
    angles = heading + np.linspace(-FOV/2, FOV/2, 1+int(np.ceil(2*radius*FOV)))
    r = np.arange(1, int(2*radius)+1)[:, None]*.5
    u = np.rint(x+r*np.cos(angles)).astype(np.int32)
    v = np.rint(y+r*np.sin(angles)).astype(np.int32)
    # Unknown is a possible observation, never permission to drive.
    cells = np.full(u.shape, 100, np.int8)
    inside = g.inside(u, v)
    cells[inside] = grid[v[inside], u[inside]]
    visible = np.logical_and.accumulate(cells < 50, axis=0)
    new = visible & (cells < 0) & (r*g.res >= .62)
    return np.unique(v[new]*g.shape[1]+u[new]).size * g.res**2


@dataclass
class Plan:
    kind: str
    target: tuple | None
    coverage_ratio: float
    astra_coverage_ratio: float
    frontier_count: int
    uncovered_count: int
    plan_ms: float
    clearance_m: float
    stop_m: float
    candidate_count: int
    wait_cause: str = ''
    gain_m2: float = 0.


def pedestrian_centres(ranges, angles):
    """Candidate torso/leg arcs on a horizontal scan, including outside camera FOV."""
    idx = np.flatnonzero(np.isfinite(ranges) & (ranges > .2) & (ranges < 5.))
    r = ranges[idx]
    cuts = np.flatnonzero((np.diff(idx) > 3) | (abs(np.diff(r)) > .14))+1
    start, end = np.r_[0, cuts], np.r_[cuts, r.size]-1
    long = end-start >= 5
    a, b = start[long], end[long]
    mid = (a+b)//2
    theta = .5*(angles[idx[a]]+angles[idx[b]])
    d = r[mid]+.20
    width = 2*d*np.sin(.5*(angles[idx[b]]-angles[idx[a]]))
    curved = (r[a]+r[b])*.5-r[mid]
    ok = (np.minimum(r[a], r[b])-r[mid] > .015) & (width > .28) & (width < .53) & (curved > .025) & (curved < .24)
    return np.column_stack((d*np.cos(theta), d*np.sin(theta)))[ok]


class Planner:
    def __init__(self, safe_clearance_m=.22, min_frontier_cells=4, min_uncovered_cells=12,
                 target_astra_coverage=.85, gaze_enabled=True, gaze_cooldown_s=60.,
                 gaze_min_range_m=.75, gaze_max_range_m=2.4):
        self.clearance = safe_clearance_m
        self.min_frontier, self.min_uncovered = min_frontier_cells, min_uncovered_cells
        self.threshold = target_astra_coverage
        self.gaze_enabled, self.cooldown = gaze_enabled, gaze_cooldown_s
        self.near, self.far = gaze_min_range_m, gaze_max_range_m
        self.gazes = {}
        self.failures = []
        self.deferred = []
        self.visits = []
        self.pedestrians = {}
        self.edges = self.scan_hits = None

    def scan_edges(self, pose, ranges, angles):
        # A thin leg can subtend just one beam, which SLAM's speckle filter
        # deliberately drops. Use these edges for looking only, never mapping.
        x, y, a = pose
        r = np.where(np.isfinite(ranges), ranges, np.inf)
        near = (r > 0) & (r < 2.)
        theta = angles[near]+a
        self.scan_hits = (x+.03163*cos(a)+r[near]*np.cos(theta),
                          y+.03163*sin(a)+r[near]*np.sin(theta))
        isolated = (r < self.far) & (r > self.near) & (np.roll(r, 2) > r+.2) & (np.roll(r, -2) > r+.2)
        d, theta = r[isolated], angles[isolated]+a
        self.edges = x+.03163*cos(a)+d*np.cos(theta), y+.03163*sin(a)+d*np.sin(theta)

    def escape_pose(self, grid, g, pose, *, forward_only=False):
        """Rank visible, known-free stops, including live returns missing from SLAM."""
        x, y = g.cells(*pose[:2])
        if not g.inside(round(x), round(y)):
            return None
        if self.scan_hits is not None:
            col, row = np.rint(g.cells(*self.scan_hits)).astype(int)
            valid = g.inside(col, row)
            grid = grid.copy()
            grid[row[valid], col[valid]] = 100
        esdf = cv2.distanceTransform((grid < 50).astype(np.uint8), cv2.DIST_L2, 5)*g.res
        v, u = np.nonzero((grid >= 0) & (grid < 50) & (esdf >= .20))
        distance = np.hypot(u-x, v-y)*g.res
        idx = np.flatnonzero((distance >= .25-1e-6) & (distance <= .90+1e-6))
        # Don't request an extra spin when already inside the passage margin.
        if forward_only or esdf[round(y), round(x)] < self.clearance:
            heading = np.arctan2(v[idx]-y, u[idx]-x)+g.origin[2]
            idx = idx[np.cos(heading-pose[2]) >= cos(.35)]
        if not idx.size:
            return None
        blocked = (grid < 0) | (grid >= 65)
        blocked[round(y), round(x)] = False  # start cell can be stale
        idx = idx[sight(blocked, x, y, u[idx], v[idx])]
        if idx.size:
            i = idx[esdf[v[idx], u[idx]].argmax()]
            wx, wy = g.world(u[i], v[i])
            return wx, wy, atan2(wy-pose[1], wx-pose[0])

    def track(self, pose, centres, now):
        x, y, yaw = pose
        for a, b in centres:
            px = x+(a+.03163)*cos(yaw)-b*sin(yaw)
            py = y+(a+.03163)*sin(yaw)+b*cos(yaw)
            self.pedestrians[round(px, 1), round(py, 1)] = now

    def traffic(self, g, now):
        self.pedestrians = {p: t for p, t in self.pedestrians.items() if now-t < 100.}
        if not self.pedestrians:
            return None
        u, v = np.rint(g.cells(*np.asarray(list(self.pedestrians)).T)).astype(int)
        valid = g.inside(u, v)
        # Stationary corners also produce short curved arcs. Only retain a
        # corridor after adjacent detections span at least 30 cm of travel.
        tracks = np.zeros(g.shape, np.uint8)
        tracks[v[valid], u[valid]] = 1
        radius = max(1, round(.10/g.res))
        kernel = np.ones((2*radius+1, 2*radius+1), np.uint8)
        _, labels, stats, _ = cv2.connectedComponentsWithStats(cv2.dilate(tracks, kernel))
        moving = (stats[:, 2:4].max(axis=1)-2*radius-1)*g.res >= .30
        tracks &= moving[labels]
        if not tracks.any():
            return None
        return cv2.distanceTransform(1-tracks, cv2.DIST_L2, 5)*g.res

    def projected_cost(self, g, traffic, now, yield_horizon):
        """Short forward sweep on confirmed lanes only. Never extend the history."""
        recent = np.array([(*p, now-t) for p, t in self.pedestrians.items() if 0 <= now-t < .6])
        if not recent.size:
            return None
        # Match the newest 10 Hz returns to a half-second-old sample. Ignore
        # stationary arcs and jumps too fast to be a walking pedestrian.
        current, past = recent[recent[:, 2] < .18], recent[recent[:, 2] >= .4]
        if not len(current) or not len(past):
            return None
        delta = current[:, None, :2] - past[:, :2]
        nearest = np.linalg.norm(delta, axis=2).argmin(axis=1)
        elapsed = past[nearest, 2] - current[:, 2]
        velocity = (current[:, :2] - past[nearest, :2])/elapsed[:, None]
        speed = np.linalg.norm(velocity, axis=1)
        moving = (speed >= .30) & (speed <= 1.55)
        if not moving.any():
            return None

        # One stopping clearance at cruise speed, plus a scan interval.
        horizon = np.linspace(0., 1.6, 1+int(np.ceil(1.6*1.55/g.res)))
        points = current[moving, :2] + horizon[:, None, None]*velocity[moving]
        u, v = np.rint(g.cells(points[..., 0], points[..., 1])).astype(int)
        supported = g.inside(u, v)
        # Stop at the first gap; never project through a break onto a different lane.
        supported[supported] &= traffic[v[supported], u[supported]] < .16
        supported = np.logical_and.accumulate(supported, axis=0)

        def distance(mask):
            clear = np.ones(g.shape, np.uint8)
            clear[v[mask], u[mask]] = 0
            return cv2.distanceTransform(clear, cv2.DIST_L2, 5)*g.res

        cost = np.clip((.78-distance(supported))*300, 0, 98)
        if yield_horizon:
            # The wide, long-range detour band must not stop a robot already
            # exiting a crossing. Only the imminent body reaches local cost 99.
            imminent = supported & (horizon[:, None] <= current[moving, 2]+yield_horizon)
            cost[distance(imminent) <= .24] = 99
        return cost

    def fail(self, target, now):
        x, y = target[:2]
        repeat = any((x-u)**2+(y-v)**2 < .45**2 for u, v, _ in self.failures)
        self.failures.append((x, y, np.inf if repeat else now+90))

    def record_gaze(self, target, now):
        self.gazes[tuple(target[:2])] = now+self.cooldown

    def _gaze(self, grid, g, pose, seen, now):
        occupied = grid >= 50
        _, labels, stats, centres = cv2.connectedComponentsWithStats(occupied.astype(np.uint8), connectivity=8)
        ids = np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] <= 8)+1
        u, v = centres[ids].T
        # Unseen object edges supply saccades even when LiDAR merges nearby legs.
        edge = occupied & (cv2.dilate(seen, K3) == 0) & (stats[labels, cv2.CC_STAT_AREA] > 8)
        ey, ex = np.nonzero(edge)
        u, v = np.r_[u, ex], np.r_[v, ey]
        ids = np.r_[ids, labels[ey, ex]]
        if self.edges is not None:
            ex, ey = np.rint(g.cells(*self.edges)).astype(int)
            inside = g.inside(ex, ey)
            ex, ey = ex[inside], ey[inside]
            u, v = np.r_[u, ex], np.r_[v, ey]
            ids = np.r_[ids, labels[ey, ex]]
        x, y = g.world(u, v)
        d = np.hypot(x-pose[0], y-pose[1])
        a = np.arctan2(y-pose[1], x-pose[0])
        turn = np.arccos(np.clip(np.cos(a-pose[2]), -1, 1))
        confirmed = seen[np.rint(v).astype(int), np.rint(u).astype(int)]
        ok = (d >= self.near) & (d <= self.far) & (turn > FOV/2) & (confirmed == 0)
        # A one-cell map shift can cross a bin edge without revealing a new object.
        for (gx, gy), expiry in self.gazes.items():
            if expiry > now:
                ok &= (x-gx)**2+(y-gy)**2 >= .35**2
        idx = np.flatnonzero(ok)
        if idx.size:
            rx, ry = g.cells(*pose[:2])
            dx, dy = u[idx]-rx, v[idx]-ry
            t = np.arange(1, int(2*self.far/g.res))[:, None]*g.res/(2*self.far)
            hits = labels[np.rint(ry+t*dy).astype(int), np.rint(rx+t*dx).astype(int)]
            idx = idx[~((hits > 0) & (hits != ids[idx])).any(axis=0)]
            if idx.size:
                i = idx[turn[idx].argmin()]
                return x[i], y[i], a[i]

    def _person_near_robot(self, pose, now, radius=.95):
        return any(now-t < LIVE_WINDOW and (x-pose[0])**2+(y-pose[1])**2 < radius**2
                   for (x, y), t in self.pedestrians.items())

    def _busy_crossing(self, pose, goal, now):
        # Yield to current scan positions, not the history of a shuttle track.
        recent = np.asarray([xy for xy, t in self.pedestrians.items() if now-t < LIVE_WINDOW])
        if not recent.size:
            return False
        delta = np.subtract(goal[:2], pose[:2])
        offset = recent-pose[:2]
        t = np.clip(offset @ delta/(delta @ delta), 0., 1.)
        return np.any(np.linalg.norm(offset-t[:, None]*delta, axis=1) < .90)

    @staticmethod
    def _crossing_waypoint(g, pose, goal, u, v, col, row, areas, safe, esdf, traffic):
        curb = safe & (traffic >= STOP_CLEARANCE) & (esdf >= TRANSIT_CLEARANCE)
        if traffic[v, u] <= .95:
            # Choose the shortest straight exit, not a diagonal toward the view.
            y, x = np.nonzero(curb & (areas == areas[row, col]))
            wx, wy = g.world(x, y)
            d = np.hypot(wx-pose[0], wy-pose[1])
            near = np.flatnonzero(d <= 1.45)
            if near.size:
                clear = sight(~safe, x[near], y[near], u, v)
                if clear.any():
                    i = near[clear][d[near[clear]].argmin()]
                    return wx[i], wy[i], atan2(goal[1]-wy[i], goal[0]-wx[i])

        # Approach on this side, including when Nav2 stopped short of the curb.
        y, x = np.nonzero(curb & (areas == areas[v, u]) & (traffic <= .95))
        # Require more progress toward the view than Nav2's 16 cm goal tolerance.
        onward = np.hypot(x-col, y-row)
        closer = onward*g.res + .16 < np.hypot(goal[0]-pose[0], goal[1]-pose[1])
        # A connected curb may still require crossing another lane or circling a wall.
        idx = np.flatnonzero(closer)
        if idx.size:
            idx = idx[sight(~safe | (traffic < .46), x[idx], y[idx], u, v)]
        if idx.size:
            # For equal total distance prefer the stop nearer the far side.
            total = np.hypot(x[idx]-u, y[idx]-v) + onward[idx]
            i = idx[np.lexsort((onward[idx], total))[0]]
            wx, wy = g.world(x[i], y[i])
            return wx, wy, atan2(goal[1]-wy, goal[0]-wx)

    def _detour(self, g, u, v, col, row, safe, esdf, traffic):
        """Find a visible intermediate goal around a lane, leaving control to Nav2."""
        # Cast short rays to candidate stops, with clearance for goal tolerance.
        angle = np.linspace(-np.pi, np.pi, 96, endpoint=False)
        r = np.arange(1, 2.6/g.res)[:, None]
        x = np.clip(np.rint(u+r*np.cos(angle)).astype(int), 0, g.shape[1]-1)
        y = np.clip(np.rint(v+r*np.sin(angle)).astype(int), 0, g.shape[0]-1)
        lane_free = safe & (traffic >= .50)
        visible = np.logical_and.accumulate(lane_free[y, x], axis=0)
        stops = visible & (r*g.res >= .45) & (traffic[y, x] >= STOP_CLEARANCE) & (esdf[y, x] >= TRANSIT_CLEARANCE)
        x, y = x[stops], y[stops]
        if not x.size:
            return None
        # Expand through free space from the far side until we reach a visible stop.
        wave = np.zeros(g.shape, np.uint8)
        wave[row, col] = 1
        mask = lane_free.astype(np.uint8)
        for _ in range(sum(g.shape)):
            cv2.dilate(wave, K3, dst=wave)
            wave &= mask
            if wave[v, u]:  # No visible stop shortens the remaining route.
                return None
            hit = wave[y, x] > 0
            if hit.any():
                x, y = x[hit], y[hit]
                i = np.argmax(esdf[y, x]+np.minimum(traffic[y, x], 1.))
                wx, wy = g.world(x[i], y[i])
                tx, ty = g.world(col, row)
                return wx, wy, atan2(ty-wy, tx-wx)

    def plan_next_target(self, grid, g, pose, seen, now, departure=None, yield_gaze=False,
                         relax_level=0, at_frontier=False):
        start = perf_counter()
        relaxed = relax_level >= 1
        clearance = min(self.clearance, .13) if relaxed else self.clearance
        esdf, safe = reachability(grid, g, pose, clearance, .75 if relaxed else .45)
        free = (grid >= 0) & (grid < 50)
        # Do not let a tight doorway (< 2*clearance, passable by 0.237 m wide mini_4wd)
        # pinch the robot into a tiny pocket and falsely report 100% map coverage.
        if clearance > .16 and np.count_nonzero(safe) < .75*np.count_nonzero(free & (esdf >= .16)):
            clearance = .16
            esdf, safe = reachability(grid, g, pose, clearance)
        unknown = grid < 0
        band = cv2.distanceTransform((~safe).astype(np.uint8), cv2.DIST_L2, 5)*g.res <= .35
        accessible = band & free & (esdf >= .05-1e-6)
        ratio = np.count_nonzero(accessible & (seen > 0))/max(1, np.count_nonzero(accessible))
        known = 1-np.count_nonzero(unknown)/grid.size
        fronts = components(free & (cv2.dilate(unknown.astype(np.uint8), K3) > 0), self.min_frontier)
        gaps = components(band & ~unknown & (seen == 0), self.min_uncovered)

        min_travel, min_clear = (.22, .20) if relaxed else (.36, VIEW_CLEARANCE)
        candidates = 0

        def result(kind, target=None, *, wait_cause='', gain_m2=0.):
            return Plan(kind, target, known, ratio, len(fronts), len(gaps),
                        (perf_counter()-start)*1000, clearance, min_clear, candidates, wait_cause, gain_m2)

        rx, ry = g.cells(*pose[:2])
        u, v = round(rx), round(ry)
        # A single live detection matters even before a track has formed.
        if self._person_near_robot(pose, now):
            return result('WAIT', wait_cause='near')
        traffic = self.traffic(g, now)
        gaze = None
        if (self.gaze_enabled and not yield_gaze and g.inside(u, v) and esdf[v, u] >= max(.21, min_clear)
                and (traffic is None or traffic[v, u] >= STOP_CLEARANCE)):
            gaze = self._gaze(grid, g, pose, seen, now)

        rows, cols = np.nonzero(safe)
        x, y = g.world(cols, rows)
        travel = np.hypot(x-pose[0], y-pose[1])
        # A standoff must also leave room for the goal tolerance and skid
        # during alignment. Narrow aisles are still usable in transit.
        valid = (travel >= min_travel) & (esdf[rows, cols] >= min_clear)
        self.deferred = [entry for entry in self.deferred if entry[2] > now]
        # Failed and already visited stops remain traversable. Do not reissue
        # them as intermediate curbs just because the final viewpoint changed.
        stop_esdf = esdf.copy()
        for bx, by, until in self.failures + self.deferred:
            if until > now:
                near_failure = (x-bx)**2+(y-by)**2 < .45**2
                valid &= ~near_failure
                stop_esdf[rows[near_failure], cols[near_failure]] = 0
        if not relaxed:
            for bx, by in self.visits:
                visited = (x-bx)**2+(y-by)**2 < .55**2
                valid &= ~visited
                stop_esdf[rows[visited], cols[visited]] = 0
        if traffic is not None:
            valid &= traffic[rows, cols] >= STOP_CLEARANCE
        if departure is not None:
            # Leave obliquely, outside the initial forward blind cone. Require
            # measured free floor along the observable part of the approach.
            heading = np.arctan2(y-pose[1], x-pose[0])
            valid &= (travel >= .8) & (travel <= 1.65) & (seen[rows, cols] > 0)
            valid &= abs(np.cos(heading-departure)) < cos(radians(63))
            ids = np.flatnonzero(valid)
            if ids.size:
                t = np.linspace(.69, travel[ids], 18)/travel[ids]
                r = np.rint(ry+t*(rows[ids]-ry)).astype(int)
                c = np.rint(rx+t*(cols[ids]-rx)).astype(int)
                valid[ids] &= (seen[r, c] > 0).all(axis=0) & safe[r, c].all(axis=0)
        if traffic is not None and departure is not None:
            ids = np.flatnonzero(valid)
            valid[:] = False
            if ids.size:
                t = np.linspace(.1, 1., 28)[:, None]
                r = np.rint(ry+t*(rows[ids]-ry)).astype(int)
                c = np.rint(rx+t*(cols[ids]-rx)).astype(int)
                valid[ids] = (esdf[r, c] >= .21).all(axis=0)
                clear = valid[ids] & (traffic[r, c] >= .46).all(axis=0)
                if clear.any():
                    valid[ids] = clear
        cols, rows = cols[valid], rows[valid]
        candidates = int(cols.size)
        merit = (1+.5*esdf[rows, cols])/(travel[valid]+.6)
        crossing = np.zeros(cols.size, bool)
        my_area = 0
        if traffic is not None:
            # Prefer this side, but keep physically connected viewpoints eligible.
            # Snap to the nearest corridor-safe cell when robot sits inside clearance
            # so background label 0 never falsely flags the whole map as cross-lane.
            corridor_safe = safe & (traffic >= .46)
            _, areas = cv2.connectedComponents(corridor_safe.astype(np.uint8))
            au, av = u, v
            if not g.inside(au, av) or not corridor_safe[av, au]:
                cr, cc = np.nonzero(corridor_safe)
                if cr.size:
                    cd2 = (cc-rx)**2 + (cr-ry)**2
                    if cd2.min() <= ((.75 if relaxed else .55)/g.res)**2:
                        ci = cd2.argmin()
                        au, av = int(cc[ci]), int(cr[ci])
            if g.inside(au, av):
                my_area = int(areas[av, au])
                if my_area > 0:
                    crossing = areas[rows, cols] != my_area
            # Prefer local stops outside the yield radius; keep crossing dashes short.
            merit *= np.where(crossing, 1., np.minimum(traffic[rows, cols], .95))

        tasks = [('FRONTIER', fronts, .65, 1.8)]
        if ratio < self.threshold:
            tasks.append(('COVERAGE', gaps, 1., 2.2))
        wait_cause = 'deferred' if self.deferred else ''
        for kind, clusters, near, far in tasks:
            # A single connected area can have several independent approaches.
            # Keep its other broad openings until the best approach clears the
            # live-person check. Do not try a succession of different crossings.
            args = g, rows, cols, merit, esdf, grid
            local_views = self._views(kind, clusters, near, far, ~crossing, *args)
            choices = [view for rank, view in enumerate(local_views) if not rank or view[2] >= BROAD_VIEW]
            if crossing.any():
                across = self._view(kind, clusters, near, far, crossing, *args)
                if across:
                    # Two curb stops are worth the trip for a much larger opening.
                    here = choices[0][2] if choices else 0.
                    gain = across[2]
                    if gain >= BROAD_VIEW and (here < BROAD_VIEW or gain//STOP_AREA > here//STOP_AREA+2):
                        choices.insert(0, across)
                    else:
                        choices.append(across)
            for rank, (chosen, goal, gain) in enumerate(choices):
                # One depth look on arrival, including intermediate survey stops.
                if gaze and (at_frontier or gain < BROAD_VIEW):
                    break
                if traffic is None or not g.inside(u, v):
                    return result(kind, goal, gain_m2=gain)
                cross = crossing[chosen]
                move = kind
                col, row = cols[chosen], rows[chosen]
                if cross and my_area > 0 and (traffic[av, au] > .95 or np.hypot(goal[0]-pose[0], goal[1]-pose[1]) > 1.55):
                    staged = self._crossing_waypoint(g, pose, goal, au, av, col, row, areas, safe, stop_esdf, traffic)
                    if staged is not None:
                        goal = staged
                        move = 'TRANSIT'
                direct = sight(traffic < .46, np.array([col]), np.array([row]), u, v)[0]
                if not direct and not cross and departure is None:
                    via = self._detour(g, u, v, col, row, safe, stop_esdf, traffic)
                    if via:
                        if self._busy_crossing(pose, via, now):
                            # Other frontiers may have an independent, clear approach.
                            wait_cause = 'detour'
                            continue
                        return result('TRANSIT', via, gain_m2=gain)
                if (direct and not cross and not rank) or not (yield_gaze or self._busy_crossing(pose, goal, now)):
                    return result(move, goal, gain_m2=gain)
                if rank+1 < len(choices):
                    # A second broad view is worth a detour on this side.
                    # Only take a small gap when it is directly accessible.
                    i, _, alternate_gain = choices[rank+1]
                    if not crossing[i] and (alternate_gain >= BROAD_VIEW or
                                            sight(~safe | (traffic < .46), cols[[i]], rows[[i]], u, v)[0]):
                        continue
                if gaze:
                    break
                # While yielding, reobserve ambiguous returns from a new angle
                # on this side. Only the sensor fusion pipeline may clear them.
                uncertain = components((grid >= 50) & (traffic < .30), 2)
                local = np.flatnonzero(~crossing)
                if local.size and departure is None:
                    local = local[np.argsort(-merit[local])[:256]]
                    visible = sight(~safe | (traffic < .46), cols[local], rows[local], u, v)
                    # A busy crossing need not idle a reachable survey on this side.
                    for task, objects, lo, hi in [('RECHECK', uncertain, .85, 2.4), *tasks[1:]]:
                        if task == 'COVERAGE':
                            visible &= traffic[rows[local], cols[local]] >= .95
                        alternate = self._view(task, objects, lo, hi, visible, g,
                                               rows[local], cols[local], merit[local], esdf, grid)
                        if alternate and (task == 'RECHECK' or not self._busy_crossing(pose, alternate[1], now)):
                            return result(task, alternate[1])
                return result('WAIT', wait_cause='crossing')
            if gaze:
                return result('GAZE', gaze)
        return result('WAIT', wait_cause=wait_cause) if wait_cause else result('DONE')

    @staticmethod
    def _view(*args):
        choices = Planner._views(*args)
        return choices[0] if choices else None

    @staticmethod
    def _views(kind, clusters, near, far, eligible, g, rows, cols, merit, esdf, grid):
        blocked = grid >= 50
        views = []
        for cx, cy, size in clusters:
            d2 = ((cols-cx)**2+(rows-cy)**2)*g.res**2
            idx = np.flatnonzero(eligible & (d2 >= near**2) & (d2 <= far**2))
            if not idx.size:
                continue
            if kind == 'FRONTIER':
                clear = esdf[rows[idx], cols[idx]]
                idx = idx[np.lexsort((-merit[idx], -clear))]
            else:
                idx = idx[np.argsort(-merit[idx])]
            # A spacious stop across a wall cannot observe this frontier.
            for start in range(0, len(idx), 128):
                batch = idx[start:start+128]
                visible = sight(blocked, cols[batch], rows[batch], cx, cy, skip=1)
                if visible.any():
                    i = batch[visible.argmax()]
                    break
            else:
                continue
            angle = atan2(cy-rows[i], cx-cols[i])
            if kind == 'FRONTIER':
                area = frontier_gain(grid, g, cols[i], rows[i], angle)
                score = area//STOP_AREA, merit[i]
            else:
                area, score = 0., (0, merit[i]*size**.7)
            wx, wy = g.world(cols[i], rows[i])
            views.append((score, (i, (wx, wy, angle+g.origin[2]), area)))
        views.sort(key=lambda item: item[0], reverse=True)
        return [view for _, view in views]
