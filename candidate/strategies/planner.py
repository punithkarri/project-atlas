"""
Collision-aware 3D and joint-space path planner for ATLAS-6R.

Uses analytical IK branch filtering, swept-path collision queries,
dynamic obstacle-aware waypoint generation, lazy weighted A* search
in joint space, and greedy segment shortcutting.
"""

from __future__ import annotations

import heapq
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

# ATLAS-6R joint max velocities (rad/s) from docs/API_AND_ROBOT.md
JOINT_MAX_VEL = [2.2, 2.0, 2.4, 3.2, 3.2, 4.0]
MOVE_OVERHEAD_SEC = 0.15


def vec_dist(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def joint_time_estimate(q_a: Sequence[float], q_b: Sequence[float], speed_scale: float = 0.7) -> float:
    """Lower-bound synchronized joint motion time in seconds (matches slowest-axis bottleneck)."""
    max_t = 0.0
    for i in range(6):
        dq = abs(q_b[i] - q_a[i])
        t = dq / (JOINT_MAX_VEL[i] * speed_scale)
        if t > max_t:
            max_t = t
    return max_t


def is_config_clear(client: Any, joints: Sequence[float], safety_margin: float = 0.0) -> Tuple[bool, float]:
    """Static collision check for a single joint configuration."""
    opts = {"safetyMargin": safety_margin} if safety_margin > 0 else {}
    res = client.check_collision(list(joints), opts)
    if not res.get("ok"):
        return False, -1.0
    data = res["data"]
    return (not data["colliding"]), float(data.get("minClearance", 0.0))


def is_segment_clear(
    client: Any,
    q_from: Sequence[float],
    q_to: Sequence[float],
    safety_margin: float = 0.0,
) -> Tuple[bool, float]:
    """Swept collision check across a joint-space segment (arm links, gripper, held box)."""
    opts = {"safetyMargin": safety_margin} if safety_margin > 0 else {}
    res = client.check_collision(
        {"fromJoints": list(q_from), "toJoints": list(q_to)},
        opts,
    )
    if not res.get("ok"):
        return False, -1.0
    data = res["data"]
    return (not data["colliding"]), float(data.get("minClearance", 0.0))


def solve_valid_ik_branches(
    client: Any,
    position: Sequence[float],
    yaw: float = 0.0,
    seed_joints: Optional[Sequence[float]] = None,
    safety_margin: float = 0.0,
) -> List[List[float]]:
    """
    Solve analytical IK for a top-down pose and return all collision-free joint branches,
    sorted closest to seed_joints.
    """
    pose = client.create_top_down_pose(list(position), float(yaw))
    opts = {"seedJoints": list(seed_joints)} if seed_joints is not None else {}
    ik = client.solve_ik(pose, opts)
    if not ik.get("ok"):
        return []

    solutions = ik["data"].get("allSolutions") or [{"joints": ik["data"]["joints"]}]
    valid: List[List[float]] = []
    for sol in solutions:
        q = sol["joints"]
        ok, _ = is_config_clear(client, q, safety_margin=safety_margin)
        if ok:
            valid.append(q)
    return valid


def _clamp_to_workspace(
    pt: Sequence[float],
    workspace: Dict[str, float],
    margin: float = 0.06,
) -> List[float]:
    return [
        max(workspace["xMin"] + margin, min(workspace["xMax"] - margin, pt[0])),
        max(workspace["yMin"] + margin, min(workspace["yMax"] - margin, pt[1])),
        max(workspace["zMin"] + 0.06, min(workspace["zMax"] - margin, pt[2])),
    ]


def _in_reach(pt: Sequence[float], r_min: float = 0.14, r_max: float = 0.78) -> bool:
    """Rough radial check relative to shoulder (0, 0, 0.32) to skip obviously unreachable points."""
    dx, dy, dz = pt[0], pt[1], pt[2] + 0.14 - 0.32
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    return r_min <= dist <= r_max


def generate_candidate_waypoints(
    env: Dict[str, Any],
    start_pos: Sequence[float],
    goal_pos: Sequence[float],
) -> List[List[float]]:
    """
    Dynamically synthesize 3D candidate waypoints from workspace bounds,
    detected obstacles, and start/goal geometry (no hardcoded scenario paths).
    """
    ws = env["workspace"]
    obstacles = env.get("obstacles", [])
    candidates: List[List[float]] = []
    seen = set()

    def add_pt(x: float, y: float, z: float) -> None:
        clamped = _clamp_to_workspace((x, y, z), ws)
        if not _in_reach(clamped):
            return
        key = (round(clamped[0], 3), round(clamped[1], 3), round(clamped[2], 3))
        if key not in seen:
            seen.add(key)
            candidates.append(clamped)

    # 1. Vertical staging points above start and goal
    for dz in (0.14, 0.28, 0.44):
        add_pt(start_pos[0], start_pos[1], start_pos[2] + dz)
        add_pt(goal_pos[0], goal_pos[1], goal_pos[2] + dz)

    # 2. Obstacle-aware overhead and perimeter detour points
    mid_z_levels = [0.24, 0.38, 0.54, 0.68]
    for obs in obstacles:
        ox, oy, oz = obs["position"]
        if obs.get("type") == "cylinder":
            hx = hy = float(obs["radius"])
            hz = float(obs["height"]) * 0.5
        else:
            sx, sy, sz = obs.get("size", [0.1, 0.1, 0.1])
            yaw = abs(float(obs.get("yaw", 0.0)))
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            hx = 0.5 * (sx * c + sy * s)
            hy = 0.5 * (sx * s + sy * c)
            hz = 0.5 * sz

        top_z = oz + hz
        if top_z + 0.15 < ws["zMax"] - 0.06:
            add_pt(ox, oy, top_z + 0.16)
            add_pt(ox, oy, top_z + 0.24)

        for clearance in (0.14, 0.23, 0.32):
            dx = hx + clearance
            dy = hy + clearance
            for sx_sign, sy_sign in (
                (1, 0), (-1, 0), (0, 1), (0, -1),
                (1, 1), (1, -1), (-1, 1), (-1, -1),
            ):
                px = ox + sx_sign * dx
                py = oy + sy_sign * dy
                for pz in mid_z_levels:
                    add_pt(px, py, pz)

    # 3. Polar/angular workspace corridor grid between start and goal azimuths
    theta_a = math.atan2(start_pos[1], start_pos[0])
    theta_b = math.atan2(goal_pos[1], goal_pos[0])
    diff = ((theta_b - theta_a + math.pi) % (2 * math.pi)) - math.pi
    num_ang = 5
    angles = [theta_a + diff * (i / num_ang) for i in range(num_ang + 1)]
    # Also include opposite arc midpoint in case direct arc is totally blocked
    opp_diff = diff - math.copysign(2 * math.pi, diff) if abs(diff) > 1e-3 else math.pi
    angles.extend([theta_a + opp_diff * 0.33, theta_a + opp_diff * 0.5, theta_a + opp_diff * 0.67])

    for r in (0.24, 0.36, 0.48, 0.62):
        for th in angles:
            px = r * math.cos(th)
            py = r * math.sin(th)
            for pz in (0.26, 0.44, 0.62):
                add_pt(px, py, pz)

    return candidates


def _shortcut_path(
    client: Any,
    path: List[List[float]],
) -> List[List[float]]:
    """Greedily remove unnecessary intermediate waypoints when swept segment is collision-free."""
    if len(path) <= 2:
        return path
    simplified = [path[0]]
    i = 0
    n = len(path)
    while i < n - 1:
        next_idx = i + 1
        for j in range(n - 1, i + 1, -1):
            clear, _ = is_segment_clear(client, path[i], path[j])
            if clear:
                next_idx = j
                break
        simplified.append(path[next_idx])
        i = next_idx
    return simplified


def plan_joint_path(
    client: Any,
    q_start: Sequence[float],
    goal_branches: List[List[float]],
    env: Dict[str, Any],
    start_pos: Sequence[float],
    goal_pos: Sequence[float],
    transit_yaw: float = 0.0,
    speed_scale: float = 0.7,
) -> Optional[List[List[float]]]:
    """
    Plan a collision-free joint-space trajectory from `q_start` to any branch in `goal_branches`.

    1. Attempts direct swept connection to each goal branch (fastest path).
    2. Otherwise builds a collision-free IK roadmap from dynamic candidate waypoints and
       runs Lazy Weighted A* (verifying swept collision only when expanding edges).
    3. Greedily shortcuts the resulting path to eliminate redundant waypoints.
    """
    if not goal_branches:
        return None

    # Sort goal branches by estimated joint time from start
    ordered_goals = sorted(goal_branches, key=lambda qg: joint_time_estimate(q_start, qg, speed_scale))

    # Tier 1: Direct swept segment check
    for qg in ordered_goals:
        clear, _ = is_segment_clear(client, q_start, qg)
        if clear:
            return [list(q_start), list(qg)]

    # Tier 2: Build roadmap nodes (node 0 = start, 1..G = goals, G+1..N = intermediate waypoints)
    nodes: List[List[float]] = [list(q_start)]
    goal_indices = set()
    for qg in ordered_goals:
        goal_indices.add(len(nodes))
        nodes.append(list(qg))

    waypoints = generate_candidate_waypoints(env, start_pos, goal_pos)
    for wp in waypoints:
        branches = solve_valid_ik_branches(client, wp, yaw=transit_yaw, seed_joints=q_start)
        # Keep up to 2 distinct collision-free branches (e.g., closest + alternate elbow/shoulder)
        for br in branches[:2]:
            nodes.append(br)

    num_nodes = len(nodes)
    edge_cache: Dict[Tuple[int, int], bool] = {}

    def check_edge(u: int, v: int) -> bool:
        key = (u, v) if u < v else (v, u)
        if key not in edge_cache:
            clear, _ = is_segment_clear(client, nodes[u], nodes[v])
            edge_cache[key] = clear
        return edge_cache[key]

    def heuristic(idx: int) -> float:
        q = nodes[idx]
        return min(joint_time_estimate(q, nodes[g], speed_scale) for g in goal_indices)

    # Precompute neighbor rankings by joint motion time
    k_neighbors = 14
    neighbors_cache: Dict[int, List[int]] = {}

    def get_neighbors(u: int) -> List[int]:
        if u not in neighbors_cache:
            q_u = nodes[u]
            scored = []
            for v in range(1, num_nodes):
                if v == u:
                    continue
                t_est = joint_time_estimate(q_u, nodes[v], speed_scale)
                # Always consider goal nodes; keep top K non-goal neighbors
                scored.append((t_est, v))
            scored.sort()
            chosen = [v for _, v in scored if v in goal_indices]
            non_goals = [v for _, v in scored if v not in goal_indices][:k_neighbors]
            chosen.extend(non_goals)
            neighbors_cache[u] = chosen
        return neighbors_cache[u]

    # Lazy A* search: verify swept segment collision only when popping from heap
    best_g: Dict[int, float] = {}
    parent: Dict[int, Optional[int]] = {}
    heap: List[Tuple[float, float, int, Optional[int]]] = []
    heapq.heappush(heap, (heuristic(0), 0.0, 0, None))

    found_goal: Optional[int] = None
    while heap:
        f_est, g_est, u, p = heapq.heappop(heap)
        if u in best_g and best_g[u] <= g_est + 1e-9:
            continue

        if p is not None:
            if not check_edge(p, u):
                continue

        best_g[u] = g_est
        parent[u] = p

        if u in goal_indices:
            found_goal = u
            break

        for v in get_neighbors(u):
            if v in best_g:
                continue
            edge_cost = joint_time_estimate(nodes[u], nodes[v], speed_scale) + MOVE_OVERHEAD_SEC
            ng = g_est + edge_cost
            nf = ng + heuristic(v)
            heapq.heappush(heap, (nf, ng, v, u))

    if found_goal is None:
        return None

    # Reconstruct and shortcut
    raw_path: List[List[float]] = []
    cur: Optional[int] = found_goal
    while cur is not None:
        raw_path.append(nodes[cur])
        cur = parent[cur]
    raw_path.reverse()

    return _shortcut_path(client, raw_path)
