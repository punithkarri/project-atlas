"""
PROJECT ATLAS — Autonomous Fault-Resilient Python Mission Controller (Level 1)

Finite-state mission workflow:
  INIT_SCAN -> PRE_GRASP_APPROACH -> DESCEND_TO_GRASP -> GRASP_AND_RECOVER
  -> LIFT_TO_CLEAR -> TRANSIT_TO_DEST -> DESCEND_TO_PLACE
  -> RELEASE_AND_RETRACT -> VERIFY_MISSION
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))
sys.path.insert(0, str(REPO_ROOT / "candidate"))

from atlas_client import AtlasClient  # noqa: E402
from strategies.planner import (  # noqa: E402
    is_segment_clear,
    joint_time_estimate,
    plan_joint_path,
    solve_valid_ik_branches,
)

DEFAULT_SPEED_SCALE = 0.85
APPROACH_SPEED_SCALE = 0.65
MAX_GRASP_RETRIES = 5


def _rotate_xy(dx: float, dy: float, angle: float) -> Tuple[float, float]:
    c = math.cos(angle)
    s = math.sin(angle)
    return (dx * c - dy * s, dx * s + dy * c)


def _execute_joint_path(
    client: AtlasClient,
    path: List[List[float]],
    speed_scale: float = DEFAULT_SPEED_SCALE,
) -> None:
    """Publish TCP trajectory preview and execute verified collision-free joint segments."""
    tcp_points: List[List[float]] = []
    for q in path:
        fk = client.compute_fk(q)
        if fk.get("ok"):
            tcp_points.append(fk["data"]["tcp"]["position"])
    if tcp_points:
        client.set_planned_path(tcp_points)

    for q in path[1:]:
        res = client.move_joints(q, {"speedScale": speed_scale})
        if not res.get("ok"):
            raise RuntimeError(f"move_joints failed [{res.get('code')}]: {res.get('message')}")


def _select_hover_and_target_branches(
    client: AtlasClient,
    target_pos: List[float],
    yaw: float,
    seed_joints: List[float],
    z_offsets: Tuple[float, ...] = (0.14, 0.10, 0.18, 0.24, 0.08),
) -> Tuple[List[float], List[List[float]], List[List[float]]]:
    """
    Find collision-free IK branches for `target_pos` and a directly connected hover pose
    above it so vertical approach/descent stays in a consistent joint branch.
    """
    target_branches = solve_valid_ik_branches(client, target_pos, yaw=yaw, seed_joints=seed_joints)
    if not target_branches:
        raise RuntimeError(f"No collision-free IK branch found for target {target_pos} (yaw={yaw:.3f}).")

    for dz in z_offsets:
        hover_pos = [target_pos[0], target_pos[1], target_pos[2] + dz]
        hover_branches = solve_valid_ik_branches(client, hover_pos, yaw=yaw, seed_joints=seed_joints)
        compatible_hover: List[List[float]] = []
        for qh in hover_branches:
            for qt in target_branches:
                clear, _ = is_segment_clear(client, qh, qt)
                if clear:
                    compatible_hover.append(qh)
                    break
        if compatible_hover:
            return hover_pos, compatible_hover, target_branches

    raise RuntimeError(f"Could not find a collision-free hover pose above {target_pos}.")


def _pick_best_connected_target(
    client: AtlasClient,
    q_current: List[float],
    target_branches: List[List[float]],
) -> List[float]:
    ordered = sorted(target_branches, key=lambda q: joint_time_estimate(q_current, q))
    for qt in ordered:
        clear, _ = is_segment_clear(client, q_current, qt)
        if clear:
            return qt
    raise RuntimeError("No collision-free swept descent segment from hover to target.")


def run_mission(client: AtlasClient) -> Dict[str, Any]:
    # 1. INIT_SCAN: Dynamic environment perception
    env = client.scan_environment()["data"]
    state = client.get_robot_state()["data"]
    dest = env["destination"]
    target_id = dest["targetObjectId"]

    obj_res = client.get_object_pose(target_id)
    if not obj_res.get("ok"):
        raise RuntimeError(f"Target object {target_id!r} not found: {obj_res.get('message')}")
    obj = obj_res["data"]

    q_curr = list(state["joints"])
    tcp_curr = list(state["endEffectorPose"]["position"])
    obj_pos = list(obj["position"])
    pickup_yaw = float(obj.get("yaw", 0.0))

    print(
        f"[atlas-py] Scenario={env['scenarioId']} | Object={target_id}@{[round(v, 4) for v in obj_pos]} "
        f"yaw={pickup_yaw:.3f} | Dest={[round(v, 4) for v in dest['position']]} | Obstacles={len(env.get('obstacles', []))}"
    )

    # 2. PRE_GRASP_APPROACH: Plan collision-free path to hover above EM-01
    pre_grasp_pos, pre_grasp_branches, grasp_branches = _select_hover_and_target_branches(
        client, obj_pos, yaw=pickup_yaw, seed_joints=q_curr
    )
    approach_path = plan_joint_path(
        client,
        q_curr,
        pre_grasp_branches,
        env,
        start_pos=tcp_curr,
        goal_pos=pre_grasp_pos,
        transit_yaw=pickup_yaw,
        speed_scale=DEFAULT_SPEED_SCALE,
    )
    if approach_path is None:
        raise RuntimeError("Failed to find collision-free path to pre-grasp hover pose.")
    _execute_joint_path(client, approach_path, speed_scale=DEFAULT_SPEED_SCALE)

    # 3. DESCEND_TO_GRASP: Refresh sensor pose and descend safely to module center
    q_curr = client.get_joint_positions()["data"]
    refreshed_obj = client.get_object_pose(target_id)["data"]
    grasp_pos = list(refreshed_obj["position"])
    grasp_yaw = float(refreshed_obj.get("yaw", pickup_yaw))
    if grasp_pos != obj_pos or abs(grasp_yaw - pickup_yaw) > 1e-4:
        grasp_branches = solve_valid_ik_branches(client, grasp_pos, yaw=grasp_yaw, seed_joints=q_curr)
    q_grasp = _pick_best_connected_target(client, q_curr, grasp_branches)
    _execute_joint_path(client, [q_curr, q_grasp], speed_scale=APPROACH_SPEED_SCALE)

    # 4. GRASP_AND_RECOVER: Grasp with bounded retry on GRIPPER_SLIP_FAULT
    grasped = False
    for attempt in range(1, MAX_GRASP_RETRIES + 1):
        close_res = client.close_gripper()
        grip = client.inspect_gripper()["data"]

        if close_res.get("ok") and grip.get("holdingObjectId") == target_id and grip.get("state") == "closed":
            print(f"[atlas-py] Grasp succeeded on attempt {attempt} (quality={grip.get('graspQuality')}).")
            grasped = True
            break

        code = close_res.get("code", "UNKNOWN")
        print(f"[atlas-py] Grasp attempt {attempt} failed ({code}); releasing and refreshing state.")
        open_res = client.open_gripper()
        if not open_res.get("ok"):
            raise RuntimeError(f"open_gripper during recovery failed: {open_res.get('message')}")

        # Refresh object reading & re-center only if reading changed significantly
        refreshed = client.get_object_pose(target_id)["data"]
        tcp_now = client.get_end_effector_pose()["data"]["position"]
        dxy = math.hypot(refreshed["position"][0] - tcp_now[0], refreshed["position"][1] - tcp_now[1])
        if dxy > 0.005:
            q_now = client.get_joint_positions()["data"]
            realign_branches = solve_valid_ik_branches(
                client, refreshed["position"], yaw=float(refreshed.get("yaw", grasp_yaw)), seed_joints=q_now
            )
            if realign_branches:
                q_realign = _pick_best_connected_target(client, q_now, realign_branches)
                _execute_joint_path(client, [q_now, q_realign], speed_scale=APPROACH_SPEED_SCALE)

    if not grasped:
        raise RuntimeError(f"Failed to grasp {target_id} after {MAX_GRASP_RETRIES} attempts.")

    # Double-check held state before lifting/transporting
    grip_verify = client.inspect_gripper()["data"]
    if grip_verify.get("holdingObjectId") != target_id:
        raise RuntimeError("Safety abort: gripper does not confirm held object before transport.")

    # 5. COMPUTE_GRASP_OFFSET: Held object pose is noise-free; compensate TCP target for exact placement
    held_obj = client.get_object_pose(target_id)["data"]
    tcp_at_grasp = client.get_end_effector_pose()["data"]["position"]
    held_yaw = float(held_obj.get("yaw", grasp_yaw))
    grasp_offset = [
        held_obj["position"][0] - tcp_at_grasp[0],
        held_obj["position"][1] - tcp_at_grasp[1],
        held_obj["position"][2] - tcp_at_grasp[2],
    ]

    dest_yaw = dest.get("yaw")
    place_yaw = float(dest_yaw) if (dest.get("yawTolerance") is not None and dest_yaw is not None) else grasp_yaw
    rot_ox, rot_oy = _rotate_xy(grasp_offset[0], grasp_offset[1], place_yaw - grasp_yaw)

    # Release slightly (+2 mm) above nominal resting height: keeps box clear of platform solid and well within drop tolerance (45 mm)
    dest_pos = list(dest["position"])
    place_tcp_pos = [
        dest_pos[0] - rot_ox,
        dest_pos[1] - rot_oy,
        dest_pos[2] - grasp_offset[2] + 0.002,
    ]

    # 6. LIFT_TO_CLEAR: Lift vertically out of Source Station A
    q_curr = client.get_joint_positions()["data"]
    tcp_now = client.get_end_effector_pose()["data"]["position"]
    lift_pos = [tcp_now[0], tcp_now[1], tcp_now[2] + 0.14]
    lift_branches = solve_valid_ik_branches(client, lift_pos, yaw=grasp_yaw, seed_joints=q_curr)
    if not lift_branches:
        # Try slightly higher or lower lift clearance if 0.14m hits an overhead bound
        for dz in (0.10, 0.18, 0.24, 0.07):
            cand_pos = [tcp_now[0], tcp_now[1], tcp_now[2] + dz]
            lift_branches = solve_valid_ik_branches(client, cand_pos, yaw=grasp_yaw, seed_joints=q_curr)
            if lift_branches:
                lift_pos = cand_pos
                break
    q_lift = _pick_best_connected_target(client, q_curr, lift_branches)
    _execute_joint_path(client, [q_curr, q_lift], speed_scale=APPROACH_SPEED_SCALE)

    # 7. TRANSIT_TO_DEST: Plan collision-free path (with carried module) to pre-place hover
    q_curr = client.get_joint_positions()["data"]
    pre_place_pos, pre_place_branches, place_branches = _select_hover_and_target_branches(
        client, place_tcp_pos, yaw=place_yaw, seed_joints=q_curr
    )
    transit_path = plan_joint_path(
        client,
        q_curr,
        pre_place_branches,
        env,
        start_pos=lift_pos,
        goal_pos=pre_place_pos,
        transit_yaw=place_yaw,
        speed_scale=DEFAULT_SPEED_SCALE,
    )
    if transit_path is None:
        raise RuntimeError("Failed to find collision-free transit path to Processing Station B.")
    _execute_joint_path(client, transit_path, speed_scale=DEFAULT_SPEED_SCALE)

    # 8. DESCEND_TO_PLACE & RELEASE_AND_RETRACT
    q_curr = client.get_joint_positions()["data"]
    q_place = _pick_best_connected_target(client, q_curr, place_branches)
    _execute_joint_path(client, [q_curr, q_place], speed_scale=APPROACH_SPEED_SCALE)

    open_res = client.open_gripper()
    if not open_res.get("ok"):
        raise RuntimeError(f"Release failed [{open_res.get('code')}]: {open_res.get('message')}")

    # Retract vertically to leave station clear
    q_curr = client.get_joint_positions()["data"]
    retract_pos = [place_tcp_pos[0], place_tcp_pos[1], place_tcp_pos[2] + 0.14]
    retract_branches = solve_valid_ik_branches(client, retract_pos, yaw=place_yaw, seed_joints=q_curr)
    if retract_branches:
        try:
            q_retract = _pick_best_connected_target(client, q_curr, retract_branches)
            _execute_joint_path(client, [q_curr, q_retract], speed_scale=APPROACH_SPEED_SCALE)
        except RuntimeError:
            pass

    # 9. VERIFY_MISSION
    status = client.get_mission_status()["data"]
    m = status["metrics"]
    print(
        f"[atlas-py] Mission success={status['success']} | simTime={m['simTime']}s | "
        f"collisions={m['collisionCount']} | violations={m['constraintViolationCount']} | "
        f"dXY={status['placementError']['xy'] * 1000:.2f}mm"
    )
    if not status["success"]:
        raise RuntimeError(f"Mission incomplete: {status['reason']}")
    return status


if __name__ == "__main__":
    with AtlasClient() as atlas:
        run_mission(atlas)
