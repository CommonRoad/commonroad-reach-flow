import time
from typing import Tuple

import commonroad_dc.pycrccosy as pycrccosy
import commonroad_route_planner.fast_api.fast_api as route_planner
import cr_reach_flow.cr_reach_flow_core as core
import pandas as pd
import seaborn as sns
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario
from cr_reach_flow.visualization.scenario import draw_with_regions, draw_with_slider
from matplotlib import pyplot as plt


def main() -> None:
    # config values
    dt = 0.2
    step_start = 0
    step_end = 15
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
    route = route_planner.generate_reference_path_from_lanelet_network_and_planning_problem(
        scenario.lanelet_network, planning_problem
    )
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
    specs = ["F[10,10] G (LeftOf_V8 -> (Behind_V8 | InFrontOf_V8))"]
    # specs = [
    #     """
    #     G (OnMainCarriageway & Behind_V8 & OnAccessRamp_V8 & F OnMainCarriageway_V8 ->
    #         !(!OnMainCarriagewayRightLane & F OnMainCarriagewayRightLane))
    #     """
    # ]
    # specs = ["true"]
    automaton = core.model_checking.FiniteAutomaton(specs)
    init = core.initializers.base_set.CurvilinearUncertaintyInitializer(clcs, *([initial_uncertainty] * 4))
    layers = {
        "propagation": core.layers.propagation.PointMassPropagator(dt, point_mass_params),
        "splitting": core.layers.semantic.SemanticSplitter(automaton, scenario_path, dt, clcs, splitter_params),
        "repartitioning": core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
        "collision_checking": core.layers.collision.CollisionFilter(cc),
    }

    draw_with_regions(step_start, scenario, planning_problem, layers["splitting"].lanelet_regions, clcs, plt.gca())
    plt.show()

    layers = {key: core.layers.meta.Timed(value) for key, value in layers.items()}
    layer = core.layers.meta.Sequential(
        [
            layers["propagation"],
            layers["splitting"],
            layers["repartitioning"],
            layers["collision_checking"],
            layers["repartitioning"],
        ]
    )
    post = core.post_processors.meta.Sequential(
        [
            core.post_processors.pruning.SemanticFinalStatePruner(automaton),
            core.post_processors.pruning.DanglingNodePruner(),
        ]
    )

    rs = core.executors.DynamicReachExecutor(step_start, step_end, init, layer, post)
    # rs = core.executors.CollisionReachExecutor(dt, params, cc, initial_uncertainty, clcs)
    # rs = core.executors.SemanticReachExecutor(dt, params, cc, initial_uncertainty, specs, scenario_path, clcs)

    tic = time.perf_counter()
    rs.initialize(*initialize_from_planning_problem(planning_problem))
    toc = time.perf_counter()
    print(f"Initialization took {toc - tic:3f} seconds")

    # compute reachable sets
    tic = time.perf_counter()
    rs.compute()
    toc = time.perf_counter()
    print(f"Reachable set computation took {toc - tic:3f} seconds")
    for name in ("propagation", "splitting", "collision_checking", "repartitioning"):
        print(f"    Time spent for {name}: {layers[name].execution_time_s:.3f} seconds")

    # create reachability graph
    tic = time.perf_counter()
    graph = rs.get_post_processed_reach_graph()
    toc = time.perf_counter()
    print(f"Graph creation took {toc - tic:3f} seconds")

    draw_with_slider(step_start, step_end, scenario, planning_problem, graph, clcs)

    # InteractiveVisualization(scenario, planning_problem, clcs).draw_interactive_reach_graph(graph)

    # extract components
    tic = time.perf_counter()
    component_graph = core.graphs.DynamicComponentGraph(graph)
    toc = time.perf_counter()
    print(f"Component graph creation took {toc - tic:3f} seconds")

    # extract driving corridors
    tic = time.perf_counter()
    dc_extractor = core.driving_corridor.DynamicDrivingCorridorExtractor()
    driving_corridors = dc_extractor.extract(component_graph)
    toc = time.perf_counter()
    print(f"Driving corridor extraction took {toc - tic:3f} seconds")
    print(f"Found {len(driving_corridors)} driving corridors")

    # map from ids in the reachability graph to vertices in the component graph
    reach_graph_ids_to_comp_graph_vertex = {}
    for step in range(component_graph.initial_step, component_graph.final_step + 1):
        for vertex in component_graph.get_vertices_at_step(step):
            _, _, conn_comp = component_graph[vertex]
            for reach_vertex in conn_comp:
                identifier, time_step, node = component_graph.reach_graph[reach_vertex]
                assert time_step == step
                reach_graph_ids_to_comp_graph_vertex[identifier] = vertex

    reach_graph_dataframe = pd.DataFrame(
        reach_graph_ids_to_comp_graph_vertex.items(), columns=["ReachNode_id", "ConnComp_id"]
    )
    reach_graph_dataframe["Timestep"] = None

    for i, corridor in enumerate(driving_corridors):
        print(f"Driving corridor {i}")
        g = corridor.reach_graph
        for step in range(g.initial_step, g.final_step + 1):
            seen_vertices = set()
            for vertex in g.get_vertices_at_step(step):
                identifier, time_step, node = g[vertex]
                assert time_step == step
                comp_vertex = reach_graph_ids_to_comp_graph_vertex[identifier]
                seen_vertices.add(comp_vertex)
                assert component_graph[comp_vertex][1] == step
                s = node.set
                p_lon_min = s.p_lon_min  # minimal longitudinal position
                p_lat_min = s.p_lat_min  # minimal lateral position
                p_lon_max = s.p_lon_max  # ... (you get it)
                p_lat_max = s.p_lat_max
                v_lon_min = s.v_lon_min  # minimal longitudinal velocity
                v_lat_min = s.v_lat_min  # ... (and so on)
                v_lon_max = s.v_lon_max
                v_lat_max = s.v_lat_max
                print(
                    f"Reach node {identifier} at step {time_step} belongs to component graph vertex {comp_vertex} (position interval: [{p_lon_min=:.2f}, {p_lat_min=:.2f}] to [{p_lon_max=:.2f}, {p_lat_max=:.2f}], velocity interval: [{v_lon_min=:.2f}, {v_lat_min=:.2f}] to [{v_lon_max=:.2f}, {v_lat_max=:.2f}])"
                )

                mask = (reach_graph_dataframe["ReachNode_id"] == identifier) & (
                    reach_graph_dataframe["ConnComp_id"] == comp_vertex
                )
                reach_graph_dataframe.loc[mask, "Timestep"] = step
            assert (
                len(seen_vertices) == 1
            ), "All reach graph nodes at a step in a driving corridor belong to the same connected component"
        draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)
    sns.scatterplot(
        y=reach_graph_dataframe["ReachNode_id"],
        x=reach_graph_dataframe["Timestep"],
        hue=reach_graph_dataframe["ConnComp_id"],
    )
    # sns.scatterplot(
    #     y=reach_graph_dataframe["ConnComp_id"],
    #     x=reach_graph_dataframe["Timestep"],
    #     marker="X",
    # )
    plt.show()


def initialize_from_planning_problem(
    planning_problem: PlanningProblem,
) -> Tuple[int, float, float, float, float, float]:
    """Create arguments to initialize an executor from a planning problem."""
    state = planning_problem.initial_state
    # the planning problem does not contain an acceleration, so we return 0
    return state.time_step, state.position[0], state.position[1], state.velocity, 0, state.orientation


if __name__ == "__main__":
    main()
