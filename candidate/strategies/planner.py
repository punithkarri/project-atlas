"""
Collision-aware 3D and joint-space path planner for ATLAS-6R.

Uses analytical IK branch filtering, swept-path collision queries,
dynamic obstacle-aware waypoint generation (including vertical gap corridors),
exact trapezoidal/triangular time-cost Lazy A* search in joint space,
and greedy segment shortcutting.
"""

from __future__ import annotations

import heapq
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

# ATLAS-6R joint limits from packages/robot-model/index.js
JOINT_MAX_VEL = [2.2, 2.0, 2.4, 3.2, 3.2, 4.0]
JOINT_MAX_ACC = [5.5, 5.0, 6.0, 8.0, 8.0, 10.0]
MOVE_OVERHEAD_SEC = 0.15


def vec_dist(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def compute_joint_move_duration(
    q_a: Sequence[float],
    q_b: Sequence[float],
    speed_scale: float = 1.0,
) -> float:
    """Exact synchronized trapezoidal/triangular joint-space move duration (excluding overhead)."""
    max_time = 0.0
    for i in range(6):
        dq = abs(q_b[i] - q_a[i])
        if dq < 1e-9:
            continue
        v_max = JOINT_MAX_VEL[i] * speed_scale
        a_max = JOINT_MAX_ACC[i] * speed_scale
        d_accel = (v_max * v_max) / a_max
        if dq <= d_accel:
            t = 2.0 * math.sqrt(dq / a_max)
        else:
            t = (dq / v_max) + (v_max / a_max)
        if t > max_time:
            max_time = t
    return max_time


def joint_delta_sum(q_a: Sequence[float], q_b: Sequence[float]) -> float:
    return sum(abs(q_b[i] - q_a[i]) for i in range(6))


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
    detected obstacles (including vertical gaps), and start/goal geometry.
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

    # 1. Vertical staging points above start and goal (covers lift clearance when needed)
    for dz in (0.09, 0.16, 0.28, 0.44):
        add_pt(start_pos[0], start_pos[1], start_pos[2] + dz)
        add_pt(goal_pos[0], goal_pos[1], goal_pos[2] + dz)

    # 2. Direct chord midpoint at multiple heights (great for over-barrier / mid-corridor)
    mid_x = 0.5 * (start_pos[0] + goal_pos[0])
    mid_y = 0.5 * (start_pos[1] + goal_pos[1])
    for z in (0.24, 0.34, 0.42, 0.46, 0.52, 0.58):
        add_pt(mid_x, mid_y, z)

    # 3. Obstacle-aware overhead, gap, and perimeter detour points
    obs_bounds: List[Tuple[float, float, float, float, float]] = []
    mid_z_levels = [0.22, 0.34, 0.44, 0.54]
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

        bot_z = oz - hz
        top_z = oz + hz
        obs_bounds.append((ox, oy, bot_z, top_z, max(hx, hy)))

        if top_z + 0.10 < ws["zMax"] - 0.06:
            add_pt(ox, oy, top_z + 0.10)
            add_pt(ox, oy, top_z + 0.15)

        for clearance in (0.13, 0.22, 0.31):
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

    # Detect vertical gaps between lower and overhead obstacles (e.g. lower_baffle + overhead_duct)
    for i, (ox1, oy1, b1, t1, r1) in enumerate(obs_bounds):
        for j, (ox2, oy2, b2, t2, r2) in enumerate(obs_bounds):
            if i >= j:
                continue
            if t1 < b2 - 0.12:
                gap_z = 0.5 * (t1 + b2)
                add_pt(0.5 * (ox1 + ox2), 0.5 * (oy1 + oy2), gap_z)
                add_pt(ox1, oy1, gap_z)
            elif t2 < b1 - 0.12:
                gap_z = 0.5 * (t2 + b1)
                add_pt(0.5 * (ox1 + ox2), 0.5 * (oy1 + oy2), gap_z)
                add_pt(ox2, oy2, gap_z)

    # 4. Polar/angular workspace corridor grid between start and goal azimuths
    theta_a = math.atan2(start_pos[1], start_pos[0])
    theta_b = math.atan2(goal_pos[1], goal_pos[0])
    diff = ((theta_b - theta_a + math.pi) % (2 * math.pi)) - math.pi
    num_ang = 5
    angles = [theta_a + diff * (i / num_ang) for i in range(num_ang + 1)]
    opp_diff = diff - math.copysign(2 * math.pi, diff) if abs(diff) > 1e-3 else math.pi
    angles.extend([theta_a + opp_diff * 0.33, theta_a + opp_diff * 0.5, theta_a + opp_diff * 0.67])

    for r in (0.24, 0.36, 0.48, 0.60):
        for th in angles:
            px = r * math.cos(th)
            py = r * math.sin(th)
            for pz in (0.26, 0.44, 0.60):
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


def _edge_cost(q_a: Sequence[float], q_b: Sequence[float], speed_scale: float) -> float:
    """Combined exact move duration + overhead + joint-travel smoothness weight."""
    return (
        compute_joint_move_duration(q_a, q_b, speed_scale)
        + MOVE_OVERHEAD_SEC
        + 0.045 * joint_delta_sum(q_a, q_b)
    )


def plan_joint_path(
    client: Any,
    q_start: Sequence[float],
    goal_branches: List[List[float]],
    env: Dict[str, Any],
    start_pos: Sequence[float],
    goal_pos: Sequence[float],
    transit_yaw: float = 0.0,
    speed_scale: float = 1.0,
) -> Optional[List[List[float]]]:
    """
    Plan a time- and joint-travel-optimal collision-free trajectory from `q_start`
    to any branch in `goal_branches`.
    """
    if not goal_branches:
        return None

    ordered_goals = sorted(goal_branches, key=lambda qg: _edge_cost(q_start, qg, speed_scale))

    # Tier 1 fast-exit: accept direct swept connection only when it avoids a wrist flip
    # (prevents accepting an 8+ rad wrist-flip jump when a 2-hop corridor path is faster and smoother).
    for qg in ordered_goals:
        wrist_jump = sum(abs(qg[i] - q_start[i]) for i in range(3, 6))
        if wrist_jump > 1.8:
            continue
        clear, _ = is_segment_clear(client, q_start, qg)
        if clear:
            return [list(q_start), list(qg)]

    # Tier 2: Build roadmap nodes (0 = start, 1..G = goals, G+1..N = intermediate waypoints)
    nodes: List[List[float]] = [list(q_start)]
    goal_indices = set()
    for qg in ordered_goals:
        goal_indices.add(len(nodes))
        nodes.append(list(qg))

    waypoints = generate_candidate_waypoints(env, start_pos, goal_pos)
    for wp in waypoints:
        branches = solve_valid_ik_branches(client, wp, yaw=transit_yaw, seed_joints=q_start)
        # Keep closest non-flipped branch (plus at most 1 alternate if shoulder/elbow differs)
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
        return min(
            compute_joint_move_duration(q, nodes[g], speed_scale) + 0.045 * joint_delta_sum(q, nodes[g])
            for g in goal_indices
        )

    k_neighbors = 28
    neighbors_cache: Dict[int, List[int]] = {}

    def get_neighbors(u: int) -> List[int]:
        if u not in neighbors_cache:
            q_u = nodes[u]
            scored = []
            for v in range(1, num_nodes):
                if v == u:
                    continue
                c = _edge_cost(q_u, nodes[v], speed_scale)
                scored.append((c, v))
            scored.sort()
            chosen = [v for _, v in scored if v in goal_indices]
            non_goals = [v for _, v in scored if v not in goal_indices][:k_neighbors]
            chosen.extend(non_goals)
            neighbors_cache[u] = chosen
        return neighbors_cache[u]

    best_g: Dict[int, float] = {}
    parent: Dict[int, Optional[int]] = {}
    heap: List[Tuple[float, float, int, Optional[int]]] = []
    heapq.heappush(heap, (heuristic(0), 0.0, 0, None))

    found_goal: Optional[int] = None
    while heap:
        _, g_est, u, p = heapq.heappop(heap)
        if u in best_g and best_g[u] <= g_est + 1e-9:
            continue

        if p is not None and not check_edge(p, u):
            continue

        best_g[u] = g_est
        parent[u] = p

        if u in goal_indices:
            found_goal = u
            break

        for v in get_neighbors(u):
            if v in best_g:
                continue
            ng = g_est + _edge_cost(nodes[u], nodes[v], speed_scale)
            nf = ng + heuristic(v)
            heapq.heappush(heap, (nf, ng, v, u))

    if found_goal is None:
        return None

    raw_path: List[List[float]] = []
    cur: Optional[int] = found_goal
    while cur is not None:
        raw_path.append(nodes[cur])
        cur = parent[cur]
    raw_path.reverse()

    return _shortcut_path(client, raw_path)
