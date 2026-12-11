"""Level 1 fault-resilient ATLAS-6R pick-and-place controller.

The controller deliberately plans in joint space.  Cartesian waypoints are only
used to generate top-down IK targets; each resulting joint segment is swept
checked before it can be executed.  This matters because the simulator checks
the full arm and, after a grasp, the carried Energy Module as well.
"""

import math
import sys
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

# Allow importing the zero-dependency SDK client from sdk/python/
REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "sdk" / "python"))

from atlas_client import AtlasClient  # noqa: E402


JointPath = List[List[float]]
Point = List[float]

# Deliberately modest: this is a planning clearance, not a change to the
# simulator's physical constraints.  Executed moves are still collision-checked
# independently by the simulator at its normal (zero-margin) threshold.
PLANNING_MARGIN = 0.003
# The source model permits [0.05, 1.0].  Use its legal maximum once every path
# has already passed the same swept collision checks as the simulator.
MOVE_SPEED = 1.0
MAX_FRONTIER = 10


class MissionError(RuntimeError):
    """An expected planning or actuation failure with a readable reason."""


def _data(result: Dict[str, Any], operation: str) -> Any:
    """Return a successful tool result's data, or stop before unsafe motion."""
    if not result.get("ok"):
        raise MissionError(f"{operation} failed [{result.get('code')}]: {result.get('message')}")
    return result.get("data")


def _joint_cost(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(abs(x - y) for x, y in zip(a, b))


def _unique_points(points: Iterable[Sequence[float]]) -> List[Point]:
    seen = set()
    result: List[Point] = []
    for point in points:
        key = tuple(round(float(value), 5) for value in point)
        if key not in seen:
            seen.add(key)
            result.append([float(value) for value in point])
    return result


def _unique_joints(joint_sets: Iterable[Sequence[float]]) -> JointPath:
    seen = set()
    result: JointPath = []
    for joints in joint_sets:
        key = tuple(round(float(value), 7) for value in joints)
        if key not in seen:
            seen.add(key)
            result.append([float(value) for value in joints])
    return result


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _pose(client: AtlasClient, position: Sequence[float], yaw: float) -> Dict[str, Any]:
    """Use the simulator helper so every target has a genuine downward approach."""
    return client.create_top_down_pose(list(position), yaw)


def _ik_candidates(
    client: AtlasClient,
    position: Sequence[float],
    yaw: float,
    seed: Sequence[float],
) -> JointPath:
    """Return every valid analytical IK branch, closest branch first."""
    solved = client.solve_ik(_pose(client, position, yaw), {"seedJoints": list(seed)})
    if not solved.get("ok"):
        return []
    details = solved["data"]
    candidates: List[Sequence[float]] = [details["joints"]]
    for solution in details.get("allSolutions", []):
        if isinstance(solution, dict) and isinstance(solution.get("joints"), list):
            candidates.append(solution["joints"])
    return _unique_joints(candidates)


def _collision_free_segment(client: AtlasClient, start: Sequence[float], end: Sequence[float]) -> bool:
    check = client.check_collision(
        {"fromJoints": list(start), "toJoints": list(end)},
        {"safetyMargin": PLANNING_MARGIN},
    )
    return bool(check.get("ok") and not check["data"].get("colliding"))


def _plan_waypoints(
    client: AtlasClient,
    start_joints: Sequence[float],
    positions: Sequence[Sequence[float]],
    yaws: Sequence[float],
) -> Optional[JointPath]:
    """Find a collision-free joint path through Cartesian waypoint positions.

    A small dynamic-programming frontier preserves several IK branches at each
    waypoint.  Picking only the nearest IK branch is brittle: it may collide on
    a later segment even though another valid elbow/wrist branch is safe.
    """
    frontier: List[Tuple[float, List[float], JointPath]] = [(0.0, list(start_joints), [])]

    for position in positions:
        next_frontier: List[Tuple[float, List[float], JointPath]] = []
        for cost, previous, path in frontier:
            for yaw in yaws:
                for candidate in _ik_candidates(client, position, yaw, previous):
                    if _collision_free_segment(client, previous, candidate):
                        next_frontier.append(
                            (cost + _joint_cost(previous, candidate), candidate, path + [candidate])
                        )
        if not next_frontier:
            return None

        # Retain distinct low-cost branches to keep HTTP planning bounded and deterministic.
        next_frontier.sort(key=lambda item: item[0])
        deduped: List[Tuple[float, List[float], JointPath]] = []
        seen = set()
        for node in next_frontier:
            key = tuple(round(value, 5) for value in node[1])
            if key not in seen:
                seen.add(key)
                deduped.append(node)
            if len(deduped) >= MAX_FRONTIER:
                break
        frontier = deduped

    return frontier[0][2] if frontier else None


def _execute_path(client: AtlasClient, path: JointPath, label: str) -> None:
    for index, joints in enumerate(path, start=1):
        result = client.move_joints(joints, {"speedScale": MOVE_SPEED})
        _data(result, f"{label} segment {index}/{len(path)}")


def _try_routes(
    client: AtlasClient,
    routes: Sequence[Sequence[Sequence[float]]],
    yaws: Sequence[float],
    label: str,
) -> List[Point]:
    """Plan every candidate without moving, then execute the first verified route."""
    start = _data(client.get_joint_positions(), f"read joints before {label}")
    for route in routes:
        path = _plan_waypoints(client, start, route, yaws)
        if path is None:
            continue
        # This is visual-only; a failed dashboard hint never affects the mission.
        client.set_planned_path([list(p) for p in route])
        _execute_path(client, path, label)
        return [list(p) for p in route]
    raise MissionError(f"No collision-free {label} route was found.")


def _obstacle_bounds(obstacle: Dict[str, Any]) -> Tuple[float, float, float, float, float]:
    """Axis-aligned conservative bounds for dynamically supplied obstacles."""
    position = obstacle["position"]
    if obstacle.get("type") == "cylinder":
        radius = float(obstacle["radius"])
        height = float(obstacle["height"])
        return (
            position[0] - radius,
            position[0] + radius,
            position[1] - radius,
            position[1] + radius,
            position[2] + height * 0.5,
        )
    size = obstacle["size"]
    return (
        position[0] - size[0] * 0.5,
        position[0] + size[0] * 0.5,
        position[1] - size[1] * 0.5,
        position[1] + size[1] * 0.5,
        position[2] + size[2] * 0.5,
    )


def _yaw_choices(object_yaw: float) -> List[float]:
    """Square module: several top-down wrist rotations give useful IK alternatives."""
    return _unique_scalars([object_yaw, 0.0, math.pi / 2, -math.pi / 2])


def _unique_scalars(values: Iterable[float]) -> List[float]:
    seen = set()
    result: List[float] = []
    for value in values:
        normalized = ((float(value) + math.pi) % (2 * math.pi)) - math.pi
        key = round(normalized, 6)
        if key not in seen:
            seen.add(key)
            result.append(normalized)
    return result


def _pick_routes(env: Dict[str, Any], obj_position: Sequence[float]) -> List[List[Point]]:
    """Generate direct and staged top-down approaches to the source station.

    A high obstacle can block the arm's *entry* into an otherwise clear source
    station (the Level 2 overhead duct does exactly this).  Staging points are
    derived from the live source pose and expanded obstacle bounds, rather than
    assuming a fixed entry direction.
    """
    workspace = env["workspace"]
    highest = min(float(workspace["zMax"]) - 0.18, max(float(obj_position[2]) + 0.42, 0.54))
    heights = _unique_scalars([highest, highest - 0.05, highest - 0.10, 0.46])
    routes: List[List[Point]] = []
    x_low = float(workspace["xMin"]) + 0.12
    x_high = float(workspace["xMax"]) - 0.12
    y_low = float(workspace["yMin"]) + 0.12
    y_high = float(workspace["yMax"]) - 0.12
    staging_xy: List[Point] = []
    for x_offset in (-0.12, 0.12):
        for y_offset in (-0.12, 0.12):
            staging_xy.append([
                _clamp(obj_position[0] + x_offset, x_low, x_high),
                _clamp(obj_position[1] + y_offset, y_low, y_high),
            ])
    for xmin, xmax, ymin, ymax, _top in (_obstacle_bounds(o) for o in env.get("obstacles", [])):
        staging_xy.extend([
            [_clamp(xmin - 0.08, x_low, x_high), _clamp(obj_position[1] - 0.12, y_low, y_high)],
            [_clamp(xmax + 0.08, x_low, x_high), _clamp(obj_position[1] + 0.12, y_low, y_high)],
            [_clamp(obj_position[0] - 0.12, x_low, x_high), _clamp(ymin - 0.08, y_low, y_high)],
            [_clamp(obj_position[0] + 0.12, x_low, x_high), _clamp(ymax + 0.08, y_low, y_high)],
        ])
    unique_staging = _unique_points(staging_xy)
    for height in heights:
        if height > obj_position[2] + 0.10:
            source_high = [obj_position[0], obj_position[1], height]
            routes.append([source_high, list(obj_position)])
            for x, y in unique_staging:
                routes.append([[x, y, height], source_high, list(obj_position)])
    return routes


def _transfer_routes(
    env: Dict[str, Any],
    source: Sequence[float],
    destination: Sequence[float],
) -> List[List[Point]]:
    """Build deterministic overhead and side-corridor routes from live obstacle data.

    The candidate x/y corridors come from expanded obstacle bounds and workspace
    fractions; they are not scenario coordinates.  Every route is subsequently
    rejected unless its full arm-and-payload swept path is safe.
    """
    workspace = env["workspace"]
    bounds = [_obstacle_bounds(obstacle) for obstacle in env.get("obstacles", [])]
    low_tops = [top for *_unused, top in bounds if top <= 0.60]
    required_z = max(source[2] + 0.38, destination[2] + 0.38, (max(low_tops) + 0.14) if low_tops else 0.0)
    max_tcp_z = min(float(workspace["zMax"]) - 0.20, 0.62)
    heights = [height for height in _unique_scalars([max_tcp_z, required_z, 0.58, 0.54, 0.50, 0.46]) if height >= required_z - 1e-9]
    if not heights:
        heights = [max_tcp_z]

    x_low = float(workspace["xMin"]) + 0.12
    x_high = float(workspace["xMax"]) - 0.12
    y_low = float(workspace["yMin"]) + 0.12
    y_high = float(workspace["yMax"]) - 0.12
    corridor_clearance = 0.14
    x_corridors: List[float] = []
    y_corridors: List[float] = []
    for xmin, xmax, ymin, ymax, _top in bounds:
        x_corridors.extend([xmin - corridor_clearance, xmax + corridor_clearance])
        y_corridors.extend([ymin - corridor_clearance, ymax + corridor_clearance])
    # Workspace-fraction samples cover unseen layouts without embedding a map.
    span_x = x_high - x_low
    span_y = y_high - y_low
    x_corridors.extend([x_low + span_x * fraction for fraction in (0.35, 0.50, 0.65, 0.78)])
    y_corridors.extend([y_low + span_y * fraction for fraction in (0.25, 0.75)])
    x_corridors = _unique_scalars(_clamp(value, x_low, x_high) for value in x_corridors)
    y_corridors = _unique_scalars(_clamp(value, y_low, y_high) for value in y_corridors)

    routes: List[List[Point]] = []
    for height in heights:
        start_high = [source[0], source[1], height]
        end_high = [destination[0], destination[1], height]
        # A direct high transfer is fastest and is sufficient in a clear workcell.
        routes.append([start_high, end_high])
        # Side corridors bypass tall obstacles that cannot be flown over.
        for x in x_corridors:
            routes.append([start_high, [x, source[1], height], [x, destination[1], height], end_high])
        # Front/back corridors help when an unseen obstacle blocks one x side.
        for y in y_corridors:
            routes.append([start_high, [source[0], y, height], [destination[0], y, height], end_high])
    return routes


def _grasp_with_recovery(
    client: AtlasClient,
    env: Dict[str, Any],
    object_id: str,
    yaws: Sequence[float],
) -> Dict[str, Any]:
    """Close, inspect, then recover from the documented transient slip fault."""
    for attempt in range(3):
        obj = _data(client.get_object_pose(object_id), "read object before grasp")
        if attempt:
            # Do not invent an XY correction under bounded sensor noise.  Replan
            # directly from the fresh measurement and let the grasp envelope absorb it.
            _try_routes(client, [[obj["position"]]], yaws, "grasp retry alignment")
        closed = client.close_gripper()
        grip = _data(client.inspect_gripper(), "inspect gripper after close")
        if closed.get("ok") and grip.get("holdingObjectId") == object_id:
            return obj

        code = closed.get("code")
        print(f"[level-1] grasp attempt {attempt + 1} did not hold {object_id}: {code}")
        # Required clean recovery for GRIPPER_SLIP_FAULT; also clears a closed,
        # empty gripper before a bounded retry of a noisy measurement.
        _data(client.open_gripper(), "open gripper for grasp recovery")
        if code not in {"GRIPPER_SLIP_FAULT", "OBJECT_NOT_IN_RANGE"}:
            break
    raise MissionError(f"Unable to grasp {object_id} after bounded recovery attempts.")


def run_mission(client: AtlasClient) -> None:
    env = _data(client.scan_environment(), "scan environment")
    destination = env["destination"]
    object_id = destination["targetObjectId"]
    obj = _data(client.get_object_pose(object_id), "read target object")
    yaws = _yaw_choices(float(obj.get("yaw", 0.0)))

    print(
        f"[level-1] scenario={env['scenarioId']} target={object_id} "
        f"obstacles={len(env.get('obstacles', []))} sensor_noise={env['sensorModel']['noiseEnabled']}"
    )

    try:
        # Enter the source station from a verified top-down approach, then grasp.
        _try_routes(client, _pick_routes(env, obj["position"]), yaws, "source approach")
        _grasp_with_recovery(client, env, object_id, yaws)

        # Once held, collision checks include the Energy Module.  First lift and
        # then choose a dynamically generated high/side route to the destination.
        held_obj = _data(client.get_object_pose(object_id), "read held object")
        source_position = held_obj["position"]
        destination_position = list(destination["position"])
        route = _try_routes(
            client,
            _transfer_routes(env, source_position, destination_position),
            yaws,
            "loaded transfer",
        )
        print(f"[level-1] selected transfer route with {len(route)} waypoints")

        # Descend only after arriving above the destination, then release at the
        # destination's specified object-centre height (safe drop height = zero).
        _try_routes(client, [[destination_position]], yaws, "destination descent")
        released = client.open_gripper()
        _data(released, "release at destination")

        status = _data(client.get_mission_status(), "verify mission")
        print(f"[level-1] mission={'PASS' if status['success'] else 'FAIL'}: {status['reason']}")
    except MissionError as error:
        # Keep the process healthy so the simulator can return an actionable
        # mission status and command log, rather than hiding it behind a crash.
        print(f"[level-1] mission aborted safely: {error}")


if __name__ == "__main__":
    atlas = AtlasClient()
    run_mission(atlas)
