"""M1 is an exploratory 6-DOF-plant maze; these checks are geometry/plan only."""
from planner import EnvironmentPlanningSpace, PlanningConstraints, PlanningRequest
from planner import validate_path
from ros2.twin_axial_maze6dof import mission
from ros2.twin_axial_navigation.mission import obstacle_extents


def test_world_contains_four_maze_obstacles():
    xml = mission.world_xml("P0")
    world = mission.environment_from_world(xml)
    assert obstacle_extents(world) == mission.MAZE
    assert len(world.obstacles) == 4


def test_plan_is_valid_and_keeps_planning_clearance():
    plan = mission.make_plan()
    world = mission.environment_from_world(mission.world_xml("P0"))
    constraints = PlanningConstraints(.7, mission.PLANNING_CLEARANCE - .7, goal_tolerance=0.)
    path = mission.Path(tuple(mission.Pose(x=x, z=z) for x, z in plan["path"]))
    request = PlanningRequest(mission.parent.initial("P0"),
                              mission.Pose(x=mission.GOAL[0], z=mission.GOAL[1]),
                              constraints)
    result = validate_path(path, EnvironmentPlanningSpace(world), constraints, request=request)
    assert result.valid, result.message
    assert plan["geometry"]["length_m"] > 10
    assert plan["obstacles"] == mission.MAZE


def test_plan_reaches_goal_and_is_serialisable():
    plan = mission.make_plan()
    assert plan["path"][0] == [2.0, -10.0]
    assert plan["path"][-1] == [26.0, -10.0]
    assert plan["scene"] == "M1"
    assert plan["config"]["cruise_speed"] == 0.30
