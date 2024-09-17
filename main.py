import time
from typing import List, Tuple

import commonroad_dc.pycrccosy as pycrccosy
import numpy as np
import seaborn as sns
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.geometry.shape import Polygon
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad.visualization.draw_params import MPDrawParams, ShapeParams
from commonroad.visualization.mp_renderer import MPRenderer
from commonroad_dc.geometry.geometry import CurvilinearCoordinateSystem
from commonroad_route_planner.route_planner import RoutePlanner
from matplotlib import pyplot as plt
from matplotlib.pyplot import Axes, Slider

import cr_reach_flow.cr_reach_flow_core as core
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario


def main() -> None:
    # config values
    dt = 0.2
    step_start = 0
    step_end = 15
    initial_uncertainty = 0.01
    point_mass_params = core.layers.propagation.PointMassParameters()
    point_mass_params.a_lon_min = -6.0
    point_mass_params.a_lon_max = 10.0
    point_mass_params.v_lon_min = 0.0
    point_mass_params.v_lon_max = 40.0
    inflation_radius = 0.9
    splitter_params = core.layers.semantic.SemanticSplitterParameters()
    splitter_params.minimum_region_area = 0.01
    splitter_params.lanelet_inflation_radius = inflation_radius
    # read scenario
    # scenario_path = "scenarios/ZAM_Merge-1_1_T-1.xml"
    # scenario_path = "scenarios/ZAM_Yield-1_1_T-1.xml"
    # scenario_path = "scenarios/USA_US101-6_1_T-1.xml"
    scenario_path = "scenarios/ZAM_Tutorial-1_2_T-1.xml"
    scenario, planning_problems = CommonRoadFileReader(scenario_path).open()
    scenario, planning_problems = resample_scenario(scenario, planning_problems, dt)
    planning_problem = list(planning_problems.planning_problem_dict.values())[0]

    # plan route and create clcs
    route = RoutePlanner(scenario, planning_problem).plan_routes().retrieve_first_route()
    splitter_params.route_lanelet_ids = set(route.lanelet_ids)
    reference_path = pycrccosy.Util.resample_polyline(route.reference_path, 2.0)
    clcs = pycrccosy.CurvilinearCoordinateSystem(reference_path)

    # create reach set executor
    cc = CollisionCheckerFactory(step_start, step_end, inflation_radius).create_curvilinear_collision_checker(
        scenario, clcs
    )
    # specs = ["G (!Behind_V8 -> LeftOf_V8)"]
    # specs = ["F G InFrontOf_V8"]
    # specs = ["G InLanelet_1"]
    # specs = ["F[10,10] G (LeftOf_V8 -> (Behind_V8 | InFrontOf_V8))"]
    # specs = [
    #     """
    #     G (OnMainCarriageway & Behind_V8 & OnAccessRamp_V8 & F OnMainCarriageway_V8 ->
    #         !(!OnRightLane & F OnRightLane))
    #     """
    # ]
    specs = ["G (InSameLane_V44 & Behind_V44 & !CutIn_V44 -> SafeDistance_V44)"]
    # specs = ["true"]
    automaton = core.model_checking.FiniteAutomaton(specs)
    init = core.initializers.base_set.CurvilinearUncertaintyInitializer(clcs, *([initial_uncertainty] * 4))
    layers = [
        core.layers.propagation.PointMassPropagator(dt, point_mass_params),
        core.layers.semantic.SemanticSplitter(automaton, scenario_path, dt, clcs, splitter_params),
        core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
        core.layers.collision.CollisionFilter(cc),
        core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
    ]
    post = [
        core.post_processors.pruning.SemanticFinalStatePruner(automaton),
        core.post_processors.pruning.DanglingNodePruner(),
    ]
    draw_with_regions(step_start, scenario, planning_problem, layers[1].lanelet_regions, clcs, plt.gca())
    plt.show()

    # rs = core.executors.DynamicReachExecutor(
    #     init, core.layers.meta.Sequential(layers), core.post_processors.meta.Sequential(post)
    # )
    rs = core.executors.DynamicOtfCorridorExtractor(
        init, core.layers.meta.Sequential(layers), core.post_processors.meta.Sequential(post)
    )

    # rs = core.executors.CollisionReachExecutor(dt, params, cc, initial_uncertainty, clcs)
    # rs = core.executors.CollisionOtfCorridorExtractor(dt, params, cc, initial_uncertainty, clcs)

    # rs = core.executors.SemanticReachExecutor(dt, params, cc, initial_uncertainty, specs, scenario_path, clcs)
    # rs = core.executors.SemanticOtfCorridorExtractor(dt, params, cc, initial_uncertainty, specs, scenario_path, clcs)

    tic = time.perf_counter()
    rs.initialize(*initialize_from_planning_problem(planning_problem))
    toc = time.perf_counter()
    print(f"Initialization took {toc - tic:3f} seconds")

    for _ in range(1):
        # compute reachable sets
        tic = time.perf_counter()
        rs.compute_next_corridor(step_start + 1, step_end)
        toc = time.perf_counter()
        print(f"Reachable set computation took {toc - tic:3f} seconds")

        # create corridors
        tic = time.perf_counter()
        driving_corridors = rs.extract_corridors()
        toc = time.perf_counter()
        print(f"Driving corridor extraction took {toc - tic:3f} seconds")

        for corridor in driving_corridors:
            draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)

    # # compute reachable sets
    # tic = time.perf_counter()
    # rs.compute(step_start + 1, step_end)
    # toc = time.perf_counter()
    # print(f"Reachable set computation took {toc - tic:3f} seconds")
    #
    # # create reachability graph
    # tic = time.perf_counter()
    # graph = rs.get_post_processed_reach_graph()
    # toc = time.perf_counter()
    # print(f"Graph creation took {toc - tic:3f} seconds")
    #
    # draw_with_slider(step_start, step_end, scenario, planning_problem, graph, clcs)
    #
    # # extract driving corridors
    # tic = time.perf_counter()
    # dc_extractor = core.driving_corridor.DynamicDrivingCorridorExtractor()
    # driving_corridors = dc_extractor.extract(graph)
    # toc = time.perf_counter()
    # print(f"Driving corridor extraction took {toc - tic:3f} seconds")
    # print(f"Found {len(driving_corridors)} driving corridors")
    #
    # for corridor in driving_corridors:
    #     draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)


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
        fig.add_axes([0.2, 0.1, 0.65, 0.03]),
        "Step",
        step_start,
        step_end,
        valinit=step_start,
        valstep=1,
        initcolor="none",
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


def draw_with_regions(
    step: int,
    scenario: Scenario,
    planning_problem: PlanningProblem,
    regions: List[core.regions.Region],
    clcs: CurvilinearCoordinateSystem,
    ax: Axes,
) -> None:
    """Draw the scenario with the lanelet regions."""
    # draw scenario
    draw_params = MPDrawParams()
    draw_params.time_begin = step
    rnd = MPRenderer(draw_params, ax=ax)
    scenario.draw(rnd)
    planning_problem.draw(rnd)

    # draw reions
    colors = sns.color_palette("deep")
    color_idx = 0
    for region in regions:
        region_params = ShapeParams(facecolor=colors[color_idx % len(colors)], edgecolor="black")
        vertices = [clcs.convert_to_cartesian_coords(*v) for v in region.polygon.vertices]
        polygon = Polygon(np.array(vertices))
        polygon.draw(rnd, region_params)
        color_idx += 1

    rnd.render()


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
