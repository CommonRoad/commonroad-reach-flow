import time
from typing import Iterator, Tuple

import commonroad_dc.pycrccosy as pycrccosy
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from commonroad_route_planner.route_planner import RoutePlanner

import cr_reach_flow.cr_reach_flow_core as core
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario
from cr_reach_flow.types import DrivabilityUtility
from cr_reach_flow.visualization.scenario import draw_with_slider


def main() -> None:
    # config values
    dt = 0.2
    planning_cycle_steps = 2  # planning happens every x-th step
    step_start = 0
    step_end = 15 - planning_cycle_steps
    initial_uncertainty = 0.01
    point_mass_params = core.layers.propagation.PointMassParameters()
    point_mass_params.a_lon_min = -9.5
    point_mass_params.a_lon_max = 11.5
    point_mass_params.a_lat_min = -2.0
    point_mass_params.a_lat_max = 2.0
    point_mass_params.v_lon_min = 0.0
    point_mass_params.v_lon_max = 50.8
    point_mass_params.v_lat_min = -4.0
    point_mass_params.v_lat_max = 4.0
    predicate_config = core.model_checking.PredicateConfiguration()
    inflation_radius = (
        predicate_config.ego_width / 2
        if predicate_config.ego_width < predicate_config.ego_length
        else predicate_config.ego_length / 2
    )
    splitter_params = core.layers.semantic.SemanticSplitterParameters()
    splitter_params.minimum_region_area = 0.01
    splitter_params.lanelet_inflation_radius = inflation_radius
    # read scenario
    scenario_path = "scenarios/ZAM_Merge-1_1_T-1.xml"
    # scenario_path = "scenarios/ZAM_Yield-1_1_T-1.xml"
    # scenario_path = "scenarios/USA_US101-6_1_T-1.xml"
    # scenario_path = "scenarios/ZAM_Tutorial-1_2_T-1.xml"
    scenario, planning_problems = CommonRoadFileReader(scenario_path).open()
    scenario, planning_problems = resample_scenario(scenario, planning_problems, dt)
    planning_problem = list(planning_problems.planning_problem_dict.values())[0]

    # plan route and create clcs
    route = RoutePlanner(scenario, planning_problem).plan_routes().retrieve_first_route()
    splitter_params.route_lanelet_ids = set(route.lanelet_ids)
    reference_path = pycrccosy.Util.resample_polyline(route.reference_path, 2.0)
    clcs = pycrccosy.CurvilinearCoordinateSystem(reference_path)

    # create reach set executor
    cc = CollisionCheckerFactory(
        step_start, step_end + planning_cycle_steps, inflation_radius
    ).create_curvilinear_collision_checker(scenario, clcs)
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
    specs = ["F[9, 9] (!InLanelet_1 | G InLanelet_1)"]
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

    print("Running regular reachability analysis for the previous planning cycle")
    graph_prev_cycle = run_reach(
        planning_problem,
        init,
        core.layers.meta.Sequential(layers),
        core.post_processors.meta.Sequential(post),
        step_start,
        step_end,
    )
    draw_with_slider(step_start, step_end, scenario, planning_problem, graph_prev_cycle, clcs)

    # update the planning problem to the next planning cycle
    planning_problem.initial_state.time_step += planning_cycle_steps
    planning_problem.initial_state.position[0] += planning_problem.initial_state.velocity * dt * planning_cycle_steps
    step_start += planning_cycle_steps
    step_end += planning_cycle_steps

    # print("Running sequential driving corridor extraction")
    # driving_corridors = run_sequential_dc(
    #     planning_problem,
    #     init,
    #     core.layers.meta.Sequential(layers),
    #     core.post_processors.meta.Sequential(post),
    #     step_start,
    #     step_end,
    # )

    # create predictive utility heuristic
    # time offset is always 0, because we do not reset the initial time step to 0 for the second cycle
    utility_factory = core.driving_corridor.utility_heuristic.DynamicUtilityFactory(graph_prev_cycle, 0)
    # ignoring the future development of a reach node by setting the future weight to 0.0
    # will cause a different corridor to be selected first
    drivability_heuristic = utility_factory.make_sum_utility(
        utility_factory.make_cached_utility(
            utility_factory.make_predictive_utility(utility_factory.make_area_utility(), 0.5)
        )
    )

    print("Running on-the-fly driving corridor extraction")
    driving_corridors = run_otf_dc(
        planning_problem,
        init,
        core.layers.meta.Sequential(layers),
        core.post_processors.meta.Sequential(post),
        drivability_heuristic,
        step_start,
        step_end,
    )

    for corridor in driving_corridors:
        draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)


def run_reach(
    planning_problem: PlanningProblem,
    initializer: core.initializers.NodeInitializer,
    reach_layer: core.layers.Layer,
    post_processor: core.post_processors.PostProcessor,
    step_start: int,
    step_end: int,
) -> core.reach_graph.DynamicReachGraph:
    # create executor
    rs = core.executors.DynamicReachExecutor(initializer, reach_layer, post_processor)

    # initialize executor
    tic = time.perf_counter()
    rs.initialize(*initialize_from_planning_problem(planning_problem))
    toc = time.perf_counter()
    print(f"Initialization took {toc - tic:3f} seconds")

    # compute reachable sets
    tic = time.perf_counter()
    rs.compute(step_start + 1, step_end)
    toc = time.perf_counter()
    print(f"Reachable set computation took {toc - tic:3f} seconds")

    # create reachability graph
    tic = time.perf_counter()
    graph = rs.get_post_processed_reach_graph()
    toc = time.perf_counter()
    print(f"Graph creation took {toc - tic:3f} seconds")

    return graph


def run_sequential_dc(
    planning_problem: PlanningProblem,
    initializer: core.initializers.NodeInitializer,
    reach_layer: core.layers.Layer,
    post_processor: core.post_processors.PostProcessor,
    step_start: int,
    step_end: int,
) -> Iterator[core.driving_corridor.DynamicDrivingCorridor]:
    graph = run_reach(planning_problem, initializer, reach_layer, post_processor, step_start, step_end)

    # extract driving corridors
    tic = time.perf_counter()
    dc_extractor = core.driving_corridor.DynamicDrivingCorridorExtractor()
    driving_corridors = dc_extractor.extract(graph)
    toc = time.perf_counter()
    print(f"Driving corridor extraction took {toc - tic:3f} seconds")
    print(f"Found {len(driving_corridors)} driving corridors")

    yield from driving_corridors


def run_otf_dc(
    planning_problem: PlanningProblem,
    initializer: core.initializers.NodeInitializer,
    reach_layer: core.layers.Layer,
    post_processor: core.post_processors.PostProcessor,
    drivability_heuristic: DrivabilityUtility,
    step_start: int,
    step_end: int,
) -> Iterator[core.driving_corridor.DynamicDrivingCorridor]:
    # create executor
    rs = core.executors.DynamicOtfCorridorExtractor(initializer, reach_layer, post_processor, drivability_heuristic)

    # initialize executor
    tic = time.perf_counter()
    rs.initialize(*initialize_from_planning_problem(planning_problem))
    toc = time.perf_counter()
    print(f"Initialization took {toc - tic:3f} seconds")

    while True:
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

        if not driving_corridors:
            break

        yield from driving_corridors


def initialize_from_planning_problem(
    planning_problem: PlanningProblem,
) -> Tuple[int, float, float, float, float, float]:
    """Create arguments to initialize an executor from a planning problem."""
    state = planning_problem.initial_state
    # the planning problem does not contain an acceleration, so we return 0
    return state.time_step, state.position[0], state.position[1], state.velocity, 0, state.orientation


if __name__ == "__main__":
    main()
