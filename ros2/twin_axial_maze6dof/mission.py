"""M1: a reachable 6-DOF-plant serpentine maze in the longitudinal plane.

The frozen G12 guide, allocated PID, xdyn 6-DOF plant and acceptance-style
state checks are reused.  Only the scene, its A* path and the maze-specific
guidance speed/lookahead are new.  The vehicle has no yaw/sway actuator, so the
maze stays in the reachable x-z plane; out-of-plane states are checked, not
commanded.
"""
import json
import math
from xml.etree import ElementTree as ET

from core import Path, Pose
from environment import Boundary, Obstacle, WorldModel
from planner import (AStarPlanner, AStarConfig, PlanningConstraints,
                     PlanningRequest, EnvironmentPlanningSpace, validate_path)
from planner.candidates import simplify_path
from trajectory import generate_trajectory, TrajectoryConfig
from ros2.twin_axial_g12_real_v3 import mission as parent
from ros2.twin_axial_navigation.mission import (obstacle_extents,
                                                world_xml as baseline_world)
from ros2.twin_axial_navigation.current_model import FLOWS
from ros2.twin_axial_v2.model import prepare as vessel_prepare
import ros2.twin_axial_feasible_v2.guidance as base_guidance

SCENE = "M1"
GOAL = (26.0, -10.0)
# Four alternating baffles force four vertical transitions.  The domain is
# widened to 28 m so the existing G12 guide has enough horizontal room to turn.
MAZE = [
    [5.0, 5.5, -20.0, -8.0],
    [11.0, 11.5, -11.5, 0.0],
    [17.0, 17.5, -20.0, -8.0],
    [23.0, 23.5, -11.5, 0.0],
]
# Existing feasible-v2 configuration, with only the two maze-specific values
# changed.  No PID, allocator, model or safety threshold is retuned.
GUIDE_CONFIG = {
    **base_guidance.CONFIG,
    "cruise_speed": 0.30,
    "lookahead": 1.20,
    "turn_speed": 0.10,
    "revision": "maze6dof_v1",
}
CONFIG = {
    **GUIDE_CONFIG,
    "scene": SCENE,
    "goal": list(GOAL),
    "planning_clearance_m": 1.7,
    "safety_clearance_m": 0.9,
    "timeout_s": 300.0,
    "pitch_limit_deg": 70.0,
    "rms_limit_m": 0.35,
    "max_error_m": 0.8,
}
PLANNING_CLEARANCE = 1.7


def world_xml(case="P0", gui=False):
    """Build the SDF from the existing S2 template, replacing its two baffles."""
    root = ET.fromstring(baseline_world(case, "S2", gui))
    world = root.find("world")
    for node in list(world.findall("model")):
        if node.get("name", "").startswith("double_baffle_obstacle_"):
            world.remove(node)
    for index, (xmin, xmax, zmin, zmax) in enumerate(MAZE):
        node = ET.SubElement(world, "model", name=f"maze_{index}_obstacle")
        ET.SubElement(node, "static").text = "true"
        ET.SubElement(node, "pose").text = (
            f"{(xmin + xmax) / 2} 0 {(zmin + zmax) / 2 - 20} 0 0 0")
        link = ET.SubElement(node, "link", name="base_link")
        for kind in ("visual", "collision"):
            shape = ET.SubElement(link, kind, name="baffle")
            box = ET.SubElement(ET.SubElement(shape, "geometry"), "box")
            ET.SubElement(box, "size").text = f"{xmax - xmin} 4 {zmax - zmin}"
            if kind == "visual":
                material = ET.SubElement(shape, "material")
                rgba = "0.16 0.53 0.92 1" if index % 2 == 0 else "0.8 0.25 0.65 1"
                ET.SubElement(material, "ambient").text = rgba
                ET.SubElement(material, "diffuse").text = rgba
    title = world.find("./gui/plugin/gz-gui/title")
    if title is not None:
        title.text = "M1 6-DOF maze: live UUV dynamics"
    # The current WSL stack has working IPv6 loopback but not IPv4 loopback.
    for uri in root.findall(".//uri"):
        if uri.text and uri.text.strip() == "ws://127.0.0.1:12356":
            uri.text = "ws://[::1]:12356"
    return ET.tostring(root, encoding="unicode")


def environment_from_world(xml):
    """Parse the same SDF obstacles, but with the wider M1 boundary."""
    base = parent.environment_from_world(xml)
    return WorldModel(Boundary.rectangle(x_min=0, x_max=28, z_min=-20, z_max=0),
                      list(base.obstacles))


def segment_clearance(world, a, b):
    boundary = min(a.x, 28 - a.x, a.z + 20, -a.z,
                   b.x, 28 - b.x, b.z + 20, -b.z)
    return min(boundary, world.segment_clearance(a, b))


def _world():
    obstacles = [Obstacle.rectangle(f"maze_{i}_obstacle", x_min=a, x_max=b,
                                    z_min=c, z_max=d)
                 for i, (a, b, c, d) in enumerate(MAZE)]
    return WorldModel(Boundary.rectangle(x_min=0, x_max=28, z_min=-20, z_max=0),
                      obstacles)


def make_plan(case="P0", scene=SCENE, flow="F0"):
    if scene != SCENE or case != "P0" or flow not in FLOWS:
        raise ValueError("Unknown M1 case/flow")
    world = _world()
    space = EnvironmentPlanningSpace(world)
    constraints = PlanningConstraints(.7, PLANNING_CLEARANCE - .7, goal_tolerance=0.)
    request = PlanningRequest(parent.initial(case), Pose(x=GOAL[0], z=GOAL[1]), constraints)
    result = AStarPlanner(AStarConfig(resolution=.5, connectivity=8)).plan(request, space)
    if not result.success:
        raise RuntimeError("M1 planning failed: " + str(result.message))
    trajectory = generate_trajectory(
        result.path, space, constraints,
        TrajectoryConfig(nominal_speed=GUIDE_CONFIG["cruise_speed"],
                         sample_spacing=.05, shortcut=True), request=request)
    path = simplify_path(trajectory.shortcut_path)
    checked = validate_path(path, space, constraints, request=request)
    if not checked.valid:
        raise RuntimeError("M1 planned path is invalid: " + str(checked.message))
    points = [[p.x, p.z] for p in path]
    return {
        "case": case,
        "scene": SCENE,
        "flow": flow,
        "path": points,
        "goal": list(GOAL),
        "obstacles": MAZE,
        "config": dict(GUIDE_CONFIG),
        "planning_clearance_m": PLANNING_CLEARANCE,
        "geometry": {
            "length_m": sum(math.dist(a, b) for a, b in zip(points, points[1:])),
            "expanded_nodes": result.expanded_nodes,
        },
        "planner": "existing AStarPlanner + safe shortcut + simplify_path",
        "scope": "6-DOF plant, reachable longitudinal x-z maze; no yaw/sway command",
    }


def prepare(directory, case="P0", scene=SCENE, gui=False, flow="F0"):
    plan = make_plan(case, scene, flow)
    xml = world_xml(case, gui)
    if obstacle_extents(environment_from_world(xml)) != MAZE:
        raise ValueError("M1 SDF geometry mismatch")
    output = vessel_prepare(directory)
    (output / "model.yml").write_text(
        json.dumps(parent.model_config(case, flow), indent=2), encoding="utf-8")
    (output / "worlds/minimal.world").write_text(xml, encoding="utf-8")
    (output / "plan.json").write_text(json.dumps(plan, indent=2), encoding="utf-8")
    return output


class MazeMission(parent.Mission):
    """Inherit G12's update loop; replace only the frozen-plan constructor."""

    def __init__(self, plan, xml):
        if plan.get("scene") != SCENE or plan.get("case") != "P0":
            raise ValueError("Not an M1 plan")
        base_guidance.CONFIG.update(plan["config"])
        self.scene = SCENE
        self.flow = plan["flow"]
        self.world = environment_from_world(xml)
        if obstacle_extents(self.world) != MAZE:
            raise ValueError("M1 scene geometry mismatch")
        self.path = Path(tuple(Pose(x=x, z=z) for x, z in plan["path"]))
        self.config = {**plan["config"], "current": list(FLOWS[self.flow]),
                       "pitch_limit_deg": CONFIG["pitch_limit_deg"]}
        self.guide = base_guidance.Guide(plan["path"], FLOWS[self.flow])
        self.previous_pose = parent.initial("P0").pose
        self.arrived = False
        self.arrival_time = None
        self.inside_since = None
