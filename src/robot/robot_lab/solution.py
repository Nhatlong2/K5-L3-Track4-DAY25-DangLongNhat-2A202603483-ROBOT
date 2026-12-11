"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = q
    heading = q1 + q2
    return np.array([l1 * math.cos(q1) + l2 * math.cos(heading),
                     l1 * math.sin(q1) + l2 * math.sin(heading)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    if l1 <= 0 or l2 <= 0:
        raise ValueError("Link lengths must be positive")
    cosine = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if not -1.0 - 1e-12 <= cosine <= 1.0 + 1e-12:
        return None
    q2 = math.acos(min(1.0, max(-1.0, cosine)))
    if elbow_up:
        q2 = -q2
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return wrap([q1, q2])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    cells = np.asarray(occ, dtype=bool)
    grown = cells.copy()
    if radius <= 0 or not cells.any():
        return grown
    if res <= 0:
        raise ValueError("Grid resolution must be positive")
    nx, ny = cells.shape
    disc = math.nextafter(radius / res, math.inf)
    reach_x = min(math.floor(disc), nx - 1)
    reach_y = min(math.floor(disc), ny - 1)
    for di in range(-reach_x, reach_x + 1):
        source_x = slice(max(0, -di), min(nx, nx - di))
        destination_x = slice(max(0, di), min(nx, nx + di))
        for dj in range(-reach_y, reach_y + 1):
            if di * di + dj * dj > disc * disc:
                continue
            source_y = slice(max(0, -dj), min(ny, ny - dj))
            destination_y = slice(max(0, dj), min(ny, ny + dj))
            grown[destination_x, destination_y] |= cells[source_x, source_y]
    return grown
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    ranges, angles = np.asarray(ranges, float), np.asarray(angles, float)
    valid = np.isfinite(ranges) & (ranges >= 0) & (ranges < max_range) & np.isfinite(angles)
    heading = angles[valid] + pose[2]
    endpoints = np.asarray(pose[:2], float) + ranges[valid, None] * np.column_stack(
        (np.cos(heading), np.sin(heading))
    )
    cells = np.floor((endpoints - [spec.x0, spec.y0]) / spec.res).astype(np.intp)
    inside = np.all((cells >= 0) & (cells < spec.shape), axis=1)
    i, j = cells[inside].T
    hits[i, j] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    cells = np.asarray(occ, dtype=bool)
    start, goal = tuple(start), tuple(goal)
    nx, ny = cells.shape
    diagonal = math.sqrt(2)

    def inside(cell):
        return 0 <= cell[0] < nx and 0 <= cell[1] < ny

    def heuristic(cell):
        dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return max(dx, dy) + (diagonal - 1) * min(dx, dy)

    if not inside(start) or not inside(goal) or cells[start] or cells[goal]:
        return None, 0
    moves = [(di, dj, diagonal if di and dj else 1.0)
             for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
    h = heuristic(start)
    frontier = [(h, h, 0.0, start)]
    costs = {start: 0.0}
    parents = {}
    expanded = set()
    while frontier:
        _, _, cost, cell = heapq.heappop(frontier)
        if cell in expanded:
            continue
        expanded.add(cell)
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parents[cell]
                path.append(cell)
            path.reverse()
            return path, len(expanded)

        i, j = cell
        for di, dj, step_cost in moves:
            next_cell = (i + di, j + dj)
            if not inside(next_cell) or next_cell in expanded or cells[next_cell]:
                continue
            if di and dj and (cells[i + di, j] or cells[i, j + dj]):
                continue
            next_cost = cost + step_cost
            if next_cost < costs.get(next_cell, math.inf):
                costs[next_cell] = next_cost
                parents[next_cell] = cell
                h = heuristic(next_cell)
                heapq.heappush(frontier, (next_cost + h, h, next_cost, next_cell))
    return None, len(expanded)
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    lower, upper = np.asarray(bounds[:2], float), np.asarray(bounds[2:], float)
    if np.any(start < lower) or np.any(start > upper) or not is_free(start, start):
        return None, {"n_nodes": 0, "cost": math.inf, "first_iter": None}
    if np.any(goal < lower) or np.any(goal > upper) or not is_free(goal, goal):
        return None, {"n_nodes": 1, "cost": math.inf, "first_iter": None}

    nodes = np.empty((n_iter + 1, 2))
    parents = np.full(n_iter + 1, -1, dtype=np.intp)
    costs = np.empty(n_iter + 1)
    children = [set()]
    nodes[0], costs[0] = start, 0.0
    count = 1
    goal_links = []
    first_iter = None
    start_gap = float(np.linalg.norm(start - goal))
    if start_gap <= goal_tol and is_free(start, goal):
        goal_links.append((0, start_gap))
        first_iter = 0

    for iteration in range(n_iter):
        sample = goal if rng.random() < goal_bias else rng.uniform(lower, upper)
        offsets = sample - nodes[:count]
        distances = np.hypot(offsets[:, 0], offsets[:, 1])
        nearest = int(np.argmin(distances))
        distance = distances[nearest]
        if distance <= 1e-12:
            continue
        new = nodes[nearest] + offsets[nearest] * min(1.0, step / distance)
        if not is_free(nodes[nearest], new):
            continue

        edges = new - nodes[:count]
        lengths = np.hypot(edges[:, 0], edges[:, 1])
        if np.any(lengths <= 1e-12):
            continue
        neighbours = np.flatnonzero(lengths <= radius)
        via = costs[neighbours] + lengths[neighbours]
        parent = nearest
        cost = costs[nearest] + lengths[nearest]
        for i in np.argsort(via, kind="stable"):
            candidate = int(neighbours[i])
            if via[i] >= cost - 1e-12:
                break
            if is_free(nodes[candidate], new):
                parent, cost = candidate, via[i]
                break

        nodes[count], parents[count], costs[count] = new, parent, cost
        children[parent].add(count)
        children.append(set())
        for candidate in neighbours:
            via_new = cost + lengths[candidate]
            if via_new >= costs[candidate] - 1e-12 or not is_free(new, nodes[candidate]):
                continue
            children[parents[candidate]].remove(candidate)
            parents[candidate] = count
            children[count].add(candidate)
            # Every descendant keeps its edge lengths and inherits the lowered cost.
            reduction = costs[candidate] - via_new
            descendants = [candidate]
            while descendants:
                node = descendants.pop()
                costs[node] -= reduction
                descendants.extend(children[node])

        gap = float(np.linalg.norm(new - goal))
        if gap <= goal_tol and is_free(new, goal):
            if first_iter is None:
                first_iter = iteration
            goal_links.append((count, gap))
        count += 1

    info = {"n_nodes": count, "cost": math.inf, "first_iter": first_iter}
    if not goal_links:
        return None, info
    finish, _ = min(goal_links, key=lambda link: costs[link[0]] + link[1])
    indices = [finish]
    while parents[indices[-1]] >= 0:
        indices.append(parents[indices[-1]])
    path = nodes[indices[::-1]]
    if not np.array_equal(path[-1], goal):
        path = np.vstack((path, goal))
    info["cost"] = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    return path, info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    shortened = np.array(path, dtype=float, copy=True)
    for _ in range(n_iter):
        if len(shortened) <= 2:
            break
        i = int(rng.integers(len(shortened) - 2))
        j = int(rng.integers(i + 2, len(shortened)))
        if is_free(shortened[i], shortened[j]):
            shortened = np.concatenate((shortened[:i + 1], shortened[j:]))
    return shortened
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    if len(path) < 2:
        return np.empty(0)
    points = resample(path, spacing)
    edges = np.diff(points, axis=0)
    ab, bc = edges[:-1], edges[1:]
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    denominator = (np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1)
                   * np.linalg.norm(ab + bc, axis=1))
    return np.divide(2 * cross, denominator, out=np.zeros_like(cross), where=denominator > 0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    points = np.asarray(path, float)
    if not len(points) or lookahead <= 0:
        raise ValueError("Pure pursuit needs a path and a positive lookahead")
    idx = min(max(idx, 0), len(points) - 1)
    remaining = points[idx:]
    edges = np.diff(remaining, axis=0)
    arc = np.r_[0.0, np.cumsum(np.hypot(edges[:, 0], edges[:, 1]))]
    limit = np.searchsorted(arc, 2 * lookahead + 1e-12, side="right")
    offsets = remaining - pose[:2]
    distances = np.hypot(offsets[:, 0], offsets[:, 1])
    nearest = int(np.argmin(distances[:limit]))
    idx += nearest
    ahead = np.flatnonzero(distances[nearest:] >= lookahead)
    selected = nearest + int(ahead[0]) if len(ahead) else len(remaining) - 1
    target = remaining[selected]
    distance = distances[selected]
    if distance <= 1e-12:
        return 0.0, 0.0, idx, target

    dx, dy = offsets[selected]
    alpha = float(wrap(math.atan2(dy, dx) - pose[2]))
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx, target
    yaw_rate = 2 * v_ref * math.sin(alpha) / distance
    if abs(yaw_rate) > w_max:
        v_ref *= w_max / abs(yaw_rate)
        yaw_rate = math.copysign(w_max, yaw_rate)
    return v_ref, yaw_rate, idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    if not len(path) or lookahead <= 0:
        raise ValueError("Navigation needs a path and a positive lookahead")
    points = resample(path, 0.05)
    start = world.start if start_pose is None else start_pose
    state = np.array([*start, 0.0, 0.0], dtype=float)
    trajectory = [state]
    idx = 0
    goal = points[-1]
    steps = max(0, math.floor(max_time / DT + 1e-10))
    status = "timeout"
    for step_index in range(steps + 1):
        if world.collides(state[:2]):
            status = "collision"
            break
        distance = math.hypot(*(state[:2] - goal))
        if distance <= goal_tol:
            status = "goal"
            break
        if step_index == steps:
            break
        speed = v_ref
        if distance < lookahead:
            speed = min(v_ref, max(0.1, v_ref * distance / lookahead))
        v, w, idx, _ = pure_pursuit(state[:3], points, idx, lookahead, speed)
        state = unicycle_step(state, v, w)
        trajectory.append(state)
    return {"status": status, "time": (len(trajectory) - 1) * DT, "traj": np.asarray(trajectory)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
