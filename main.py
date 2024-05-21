import copy
import time
from typing import List, Optional, Tuple

import commonroad_dc.pycrccosy as pycrccosy
import numpy as np
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.util import Interval
from commonroad.geometry.shape import Polygon
from commonroad.planning.planning_problem import PlanningProblem, PlanningProblemSet
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import State
from commonroad.scenario.trajectory import Trajectory
from commonroad.scenario.scenario import Scenario
from commonroad.visualization.draw_params import MPDrawParams, ShapeParams
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad_dc.geometry.geometry import CurvilinearCoordinateSystem
from commonroad_route_planner.route_planner import RoutePlanner
from matplotlib import pyplot as plt
from matplotlib.pyplot import Axes, Slider

import cr_reach_flow.cr_reach_flow_core as core
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory


def main() -> None:
    # config values
    dt = 0.2
    step_start = 0
    step_end = 15
    initial_uncertainty = 0.01
    params = core.layers.propagation.PointMassParameters()
    params.a_lon_min = -6.0
    params.a_lon_max = 6.0
    params.v_lon_min = 0.0
    params.v_lon_max = 20.0
    # read scenario
    scenario_path = "scenarios/ZAM_Merge-1_1_T-1.xml"
    scenario, planning_problems = CommonRoadFileReader(scenario_path).open()
    scenario, planning_problems = downsample_scenario(scenario, planning_problems, dt)
    planning_problem = list(planning_problems.planning_problem_dict.values())[0]

    # plan route and create clcs
    route = RoutePlanner(scenario, planning_problem).plan_routes().retrieve_first_route()
    reference_path = pycrccosy.Util.resample_polyline(route.reference_path, 2.0)
    clcs = pycrccosy.CurvilinearCoordinateSystem(reference_path)

    # create reach set executor
    cc = CollisionCheckerFactory(step_start, step_end, 0.9).create_curvilinear_collision_checker(scenario, clcs)
    # specs = ["G (!Behind_V8 -> LeftOf_V8)"]
    # specs = ["F G InFrontOf_V8"]
    specs = ["F[20,20] G (LeftOf_V8 -> (Behind_V8 | InFrontOf_V8))"]
    automaton = core.model_checking.FiniteAutomaton(specs)
    init = core.initializers.base_set.CurvilinearUncertaintyInitializer(clcs, *([initial_uncertainty] * 4))
    layers = [
        core.layers.propagation.PointMassPropagator(dt, params),
        core.layers.semantic.SemanticSplitter(automaton, scenario_path, dt, clcs),
        core.layers.collision.CollisionFilter(cc),
        core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
    ]
    post = [
        core.post_processors.pruning.SemanticFinalStatePruner(automaton),
        core.post_processors.pruning.DanglingNodePruner(),
    ]
    rs = core.executors.DynamicReachExecutor(
        init, core.layers.meta.Sequential(layers), core.post_processors.meta.Sequential(post)
    )
    # rs = core.executors.CollisionReachExecutor(dt, params, cc, uncertainty, clcs)
    # rs = core.executors.SemanticReachExecutor(dt, params, cc, uncertainty, specs, scenario_path, clcs)

    # compute reachable sets
    tic = time.perf_counter()
    rs.initialize(*initialize_from_planning_problem(planning_problem))
    rs.compute(step_start + 1, step_end)
    toc = time.perf_counter()
    print(f"Reachable set computation took {toc - tic:3f} seconds")

    # create reachability graph
    tic = time.perf_counter()
    graph = rs.into_reach_graph()
    toc = time.perf_counter()
    print(f"Graph creation took {toc - tic:3f} seconds")

    # extract driving corridors
    tic = time.perf_counter()
    dc_extractor = core.driving_corridor.DynamicDrivingCorridorExtractor()
    driving_corridors = dc_extractor.extract(graph)
    toc = time.perf_counter()
    print(f"Driving corridor extraction took {toc - tic:3f} seconds")
    print(f"Found {len(driving_corridors)} driving corridors")

    draw_with_slider(step_start, step_end, scenario, planning_problem, graph, clcs)

    for corridor in driving_corridors:
        draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)


def initialize_from_planning_problem(planning_problem: PlanningProblem) -> Tuple[int, float, float, float, float]:
    """Create arguments to initialize an executor from a planning problem."""
    state = planning_problem.initial_state
    return state.time_step, state.position[0], state.position[1], state.velocity, state.orientation


def draw_with_slider(
    step_start: int,
    step_end: int,
    scenario: Scenario,
    planning_problem: PlanningProblem,
    graph: core.reach_graph.DynamicReachGraph,
    clcs: CurvilinearCoordinateSystem,
) -> None:
    fig, ax = plt.subplots()
    step_slider = Slider(
        fig.add_axes([0.2, 0.1, 0.65, 0.03]), "Step", step_start, step_end, valinit=step_start, valstep=1, initcolor="none"
    )
    draw_with_reach_set(int(step_slider.val), scenario, planning_problem, graph, clcs, ax)

    def update(val):
        step = int(step_slider.val)
        draw_with_reach_set(step, scenario, planning_problem, graph, clcs, ax)

    step_slider.on_changed(update)
    plt.show()


def draw_with_reach_set(
    step: int,
    scenario: Scenario,
    planning_problem: PlanningProblem,
    graph: core.reach_graph.DynamicReachGraph,
    clcs: CurvilinearCoordinateSystem,
    ax: Axes,
) -> None:
    """Draw the scenario with the reachable set."""
    # draw scenario
    draw_params = MPDrawParams()
    draw_params.time_begin = step
    rnd = MPRenderer(draw_params, ax=ax)
    scenario.draw(rnd)
    planning_problem.draw(rnd)

    # draw reachable set
    reach_set_params = ShapeParams(facecolor="deepskyblue", edgecolor="black")
    for node in graph.get_nodes_at_step(step):
        drivable_area = node.set.position_rectangle
        cart_polygons = convert_to_cartesian_polygons(drivable_area, clcs, split_wrt_angle=True)
        for polygon in cart_polygons:
            polygon.draw(rnd, reach_set_params)

    rnd.render()


def downsample_scenario(
    scenario: Scenario, planning_problems: PlanningProblemSet, new_dt: float
) -> Tuple[Scenario, PlanningProblemSet]:
    """Down samples a scenario to a new time delta (only works for scenarios with trajectory predictions)."""
    assert new_dt > 0, "New time delta must be positive"
    assert scenario.dt <= new_dt, "New time delta must be larger than the old one"
    assert new_dt % scenario.dt == 0, "New time delta must be a multiple of the old one"

    scenario_downsampled = copy.deepcopy(scenario)
    pps_downsampled = copy.deepcopy(planning_problems)

    step_width = int(round(new_dt / scenario.dt))

    if step_width == 1:
        return scenario_downsampled, pps_downsampled

    for planning_problem in planning_problems.planning_problem_dict.values():
        planning_problem.initial_state.time_step = planning_problem.initial_state.time_step // step_width
        planning_problem.goal.state_list = _downsample_state_list(planning_problem.goal.state_list, step_width)

    for obs in scenario_downsampled.dynamic_obstacles:
        if obs.initial_state.time_step % step_width != 0:
            # find minimum time step in prediction that is a multiple of step_width
            step = min(
                state.time_step
                for state in obs.prediction.trajectory.state_list
                if state.time_step % step_width == 0 and state.time_step >= obs.initial_state.time_step
            )
            obs.initial_state = obs.prediction.trajectory.state_at_time_step(step)
        obs.initial_state.time_step = obs.initial_state.time_step // step_width
        obs.prediction.trajectory = _downsample_trajectory(obs.prediction.trajectory, step_width)
        obs.history = _downsample_state_list(obs.history, step_width)
        # TODO: also downsample signal states if they are present

    # TODO: downsample traffic light cycles

    return scenario_downsampled, pps_downsampled


def _downsample_trajectory(trajectory: Trajectory, step_width: int) -> Optional[Trajectory]:
    """Down samples a trajectory with the given step width."""
    state_list = _downsample_state_list(trajectory.state_list, step_width)

    if not state_list:
        return None

    return Trajectory(state_list[0].time_step, state_list)


def _downsample_state_list(state_list: List[State], step_width: int) -> List[State]:
    """Down samples a list of states with the given step width."""
    state_list = [
        state
        for state in state_list
        if (isinstance(state.time_step, int) and state.time_step % step_width == 0)
        or (isinstance(state.time_step, Interval) and state.time_step.length >= step_width)
    ]
    for state in state_list:
        if isinstance(state.time_step, Interval):
            state.time_step = Interval(state.time_step.start // step_width, state.time_step.end // step_width)
        else:
            state.time_step = state.time_step // step_width
    return state_list


def convert_to_cartesian_polygons(
    rectangle_cvln, CLCS: pycrccosy.CurvilinearCoordinateSystem, split_wrt_angle: bool
) -> List[Polygon]:
    """
    Returns a list of rectangles converted to Cartesian coordinate system.

    If `split_wrt_angle` set to True, the converted rectangles will be further split into smaller ones if their
    upper and lower edges has a difference in angle greater than a threshold. This is to smoothen the plotting.
    """
    return convert_to_cartesian_polygon(rectangle_cvln.bounds, CLCS, split_wrt_angle)


def convert_to_cartesian_polygon(
    tuple_vertices, CLCS: pycrccosy.CurvilinearCoordinateSystem, split_wrt_angle
) -> List[Polygon]:
    """Converts a curvilinear polygon into list of cartesian polygons.

    If split_wrt_angle is set to True, the converted rectangle will be recursively split if its upper and lower edges
    have a difference in angle greater than the threshold.
    """
    p_lon_min, p_lat_min, p_lon_max, p_lat_max = tuple_vertices

    try:
        vertex1 = CLCS.convert_to_cartesian_coords(p_lon_min, p_lat_min)
        vertex2 = CLCS.convert_to_cartesian_coords(p_lon_max, p_lat_min)
        vertex3 = CLCS.convert_to_cartesian_coords(p_lon_max, p_lat_max)
        vertex4 = CLCS.convert_to_cartesian_coords(p_lon_min, p_lat_max)

    except ValueError:
        return []

    else:
        vector_p_lon_min = vertex1 - vertex4
        vector_p_lon_max = vertex2 - vertex3
        unit_vector_1 = vector_p_lon_min / np.linalg.norm(vector_p_lon_min)
        unit_vector_2 = vector_p_lon_max / np.linalg.norm(vector_p_lon_max)
        dot_product = np.dot(unit_vector_1, unit_vector_2)
        angle = np.arccos(dot_product)

        if split_wrt_angle and np.abs(angle) > 0.2:
            p_lon_mid = (p_lon_min + p_lon_max) / 2

            list_polygons_p_lon_min = convert_to_cartesian_polygon(
                (p_lon_min, p_lat_min, p_lon_mid, p_lat_max), CLCS, True
            )
            list_polygon_p_lon_max = convert_to_cartesian_polygon(
                (p_lon_mid, p_lat_min, p_lon_max, p_lat_max), CLCS, True
            )

            return list_polygons_p_lon_min + list_polygon_p_lon_max

        else:
            return [Polygon(np.array((vertex1, vertex2, vertex3, vertex4)))]


if __name__ == "__main__":
    main()
