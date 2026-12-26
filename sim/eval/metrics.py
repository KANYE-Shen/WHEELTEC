"""M1 scoring. Grid origins, trajectories and metadata must share world coordinates.

OccupancyGrid values >= 50 are occupied. Object recall allows half a grid cell
(diagonal) for quantization. Distances are metres and ratios are fractions.
"""
from math import atan2, cos, dist, pi, sin

import cv2
import numpy as np
from scipy.spatial import cKDTree


def _cells(grid):
    info = grid.info
    p, q = info.origin.position, info.origin.orientation
    yaw = 2*atan2(q.z, q.w)
    r = info.resolution
    x = (np.arange(info.width)+.5)*r
    y = (np.arange(info.height)[:, None]+.5)*r
    occupied = np.asarray(grid.data).reshape(info.height, info.width) >= 50
    return p.x + cos(yaw)*x - sin(yaw)*y, p.y + sin(yaw)*x + cos(yaw)*y, occupied


def _inside(x, y, obj, margin):
    dx, dy = x-obj['x'], y-obj['y']
    if 'radius' in obj:
        return dx*dx + dy*dy <= (obj['radius']+margin)**2
    return (abs(dx) <= obj['sx']/2+margin) & (abs(dy) <= obj['sy']/2+margin)


def _recall(grid, objects):
    x, y, occupied = _cells(grid)
    x, y = x[occupied], y[occupied]
    hits = sum(_inside(x, y, obj, grid.info.resolution / np.sqrt(2)).any() for obj in objects)
    return float(hits / len(objects)) if objects else 1.


def thin_leg_recall(grid, meta):
    return _recall(grid, meta['legs'])


def floor_clutter_recall(grid, meta):
    return _recall(grid, meta['clutter'])


def dynamic_ghost_ratio(grid, meta):
    """Occupied fraction of actor-swept cells, excluding known static obstacles."""
    x, y, occupied = _cells(grid)
    swept = np.zeros_like(occupied)
    for actor in meta['actors']:
        x0, y0 = actor['start']
        dx, dy = np.subtract(actor['end'], actor['start'])
        t = np.clip(((x-x0)*dx + (y-y0)*dy)/(dx*dx+dy*dy), 0, 1)
        swept |= (x-x0-t*dx)**2 + (y-y0-t*dy)**2 <= actor['radius']**2
    for obj in meta['walls'] + meta['legs'] + meta['clutter']:
        swept &= ~_inside(x, y, obj, grid.info.resolution / np.sqrt(2))
    return float(occupied[swept].mean()) if swept.any() else 0.


def wall_accuracy_p95(grid, meta):
    """95th percentile nearest occupied distance along the room-facing wall surfaces."""
    x, y, occupied = _cells(grid)
    if not occupied.any():
        return float('inf')
    tree = cKDTree(np.column_stack((x[occupied], y[occupied])))
    distances = []
    for wall in meta['walls']:
        vertical = wall['sy'] > wall['sx']
        across, along = ('x', 'y') if vertical else ('y', 'x')
        length, width = wall['s'+along], wall['s'+across]
        count = int(np.ceil(length/grid.info.resolution))
        samples = wall[along] + ((np.arange(count)+.5)/count-.5)*length
        faces = [-np.sign(wall[across])] if abs(wall[across]) > meta.get('size', 0)/2 else [-1, 1]
        for sign in faces:
            face = np.full(count, wall[across]+sign*width/2)
            points = np.column_stack((face, samples) if vertical else (samples, face))
            distances.append(tree.query(points)[0])
    return float(np.percentile(np.concatenate(distances), 95))


def goal_errors(goal, result_pose, result_time, trajectory, meta):
    """Return (map TF error, simulator truth error) in metres at action completion."""
    # The generated worlds spawn at (x,y,z) with zero yaw; SLAM starts at (0,0).
    # Do not realign truth with the estimated TF being evaluated.
    target = (goal[0]+meta['spawn'][0], goal[1]+meta['spawn'][1])
    sample = min(trajectory, key=lambda p: abs(p[3]-result_time), default=None)
    if sample is None or not abs(sample[3]-result_time) <= .1:
        raise ValueError(f'no simulator truth within 100 ms of result at {result_time:.3f} s')
    return dist(goal[:2], result_pose[:2]), dist(target, sample[:2])


def check_collisions(trajectory_poses, meta, footprint):
    """Return colliding sample indices for (x, y, yaw[, sim_seconds]).

    Timestamps enable moving-actor checks on the nominal cosine paths.
    The low chassis clears seats and tabletops, but not their supporting legs.
    """
    rectangles = [((o['x'], o['y']), (o['sx'], o['sy']), 0.)
                  for o in meta['walls'] + meta['clutter']]
    legs = [(o['x'], o['y'], o['radius']) for o in meta['legs']]
    hits = []
    for index, (x, y, yaw, *stamp) in enumerate(trajectory_poses):
        rot = [[cos(yaw), sin(yaw)], [-sin(yaw), cos(yaw)]]
        poly = (np.asarray(footprint) @ rot + [x, y]).astype(np.float32)
        body = cv2.minAreaRect(poly)
        circles = legs.copy()
        if stamp:
            for actor in meta['actors']:
                t = .5*(1-cos(2*pi*stamp[0]/actor['period']))
                pos = np.array(actor['start']) + t*np.subtract(actor['end'], actor['start'])
                circles.append((*pos, actor['radius']))
        if (any(cv2.pointPolygonTest(poly, (cx, cy), True) >= -r for cx, cy, r in circles)
                or any(cv2.rotatedRectangleIntersection(body, rect)[0] for rect in rectangles)):
            hits.append(index)
    return hits


def report_collisions(poses, meta, footprint):
    """Score timestamped poses as before; identify consecutive samples per object.

    Only recheck failing samples. Simultaneous overlaps get separate log lines
    but still count as one sample in the acceptance gate.
    """
    hits = check_collisions(poses, meta, footprint)
    if not hits:
        return hits
    failed = [poses[i] for i in hits]
    empty = dict(walls=[], clutter=[], legs=[], actors=[])
    spans = []
    for kind in empty:
        for number, obj in enumerate(meta[kind]):
            subset = {**empty, kind: [obj]}
            matching = check_collisions(failed, subset, footprint)
            if not matching:
                continue
            indices = np.asarray([hits[i] for i in matching])
            name = obj.get('name', f'{kind}[{number}]')
            for group in np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1):
                spans.append((group[0], group[-1], name))
    for start, end, name in sorted(spans):
        print(f'  overlap {name}: {poses[start][3]:.3f}–{poses[end][3]:.3f} s, '
              f'samples={end-start+1}, indices={start}..{end}', flush=True)
    return hits
