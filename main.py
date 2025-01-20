import time
import xml.etree.ElementTree as ET
from typing import Tuple

import commonroad_dc.pycrccosy as pycrccosy
import yaml
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from commonroad_route_planner.route_planner import RoutePlanner
from matplotlib import pyplot as plt

import cr_reach_flow.cr_reach_flow_core as core
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario
from cr_reach_flow.scenario.visualization import draw_with_regions, draw_with_slider


def main() -> None:
    # config values
    dt = 0.2
    step_start = 0
    step_end = 20
    initial_uncertainty = 0.01
    point_mass_params = core.layers.propagation.PointMassParameters()
    point_mass_params.a_lon_min = -9.5
    point_mass_params.a_lon_max = 11.5
    point_mass_params.a_lat_min = -2.0
    point_mass_params.a_lat_max = 2.0
    point_mass_params.v_lon_min = 10.0
    point_mass_params.v_lon_max = 50.8
    point_mass_params.v_lat_min = -4.0
    point_mass_params.v_lat_max = 4.0
    iterations = 7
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
    # scenario_path = "scenarios/ZAM_Merge-1_1_T-1.xml"
    scenario_path = "scenarios/DEU_Test-1_1_T-1.xml"
    scenario, planning_problems = CommonRoadFileReader(scenario_path).open()
    scenario, planning_problems = resample_scenario(scenario, planning_problems, dt)
    planning_problem = list(planning_problems.planning_problem_dict.values())[0]

    # plan route and create clcs
    route = RoutePlanner(scenario, planning_problem).plan_routes().retrieve_first_route()
    splitter_params.route_lanelet_ids = set(route.lanelet_ids)
    reference_path = pycrccosy.Util.resample_polyline(route.reference_path, 2.0)
    clcs = pycrccosy.CurvilinearCoordinateSystem(reference_path)
    wrapped_clcs = core.collision_checker.CLCS(reference_path)

    # create reach set executor
    cc = CollisionCheckerFactory(step_start, step_end, inflation_radius).create_curvilinear_collision_checker(
        scenario, wrapped_clcs
    )
    # specs = ["G (!Behind_V8 -> LeftOf_V8)"]
    # specs = ["F G InFrontOf_V8"]
    # specs = ["F[10,10] G (LeftOf_V7 -> (InLanelet_3))"]
    specs = [" G !InLanelet_2 & G !InLanelet_4"]
    # specs = ["true"]
    automaton = core.model_checking.FiniteAutomaton(specs)
    init = core.initializers.base_set.CurvilinearUncertaintyInitializer(wrapped_clcs, *([initial_uncertainty] * 4))
    layers = [
        core.layers.propagation.PointMassPropagator(dt, point_mass_params),
        core.layers.semantic.SemanticSplitter(automaton, scenario_path, dt, wrapped_clcs, splitter_params),
        core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
        core.layers.collision.CollisionFilter(cc),
        core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
    ]
    post = [
        # core.post_processors.pruning.SemanticFinalStatePruner(automaton),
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

    scenario_name = scenario_path.replace("scenarios/", "").replace(".xml", "")
    eval_data = {
        "scenario": scenario_name,
        "scenario_path": scenario_path,
        "dt": dt,
        "step_start": step_start,
        "step_end": step_end,
        "initial_uncertainty": initial_uncertainty,
        "a_lon_min": point_mass_params.a_lon_min,
        "a_lon_max": point_mass_params.a_lon_max,
        "a_lat_min": point_mass_params.a_lat_min,
        "a_lat_max": point_mass_params.a_lat_max,
        "v_lon_min": point_mass_params.v_lon_min,
        "v_lon_max": point_mass_params.v_lon_max,
        "v_lat_min": point_mass_params.v_lat_min,
        "v_lat_max": point_mass_params.v_lat_max,
        "specs": specs,
        "iterations": iterations,
    }

    # Parse the XML file
    tree = ET.parse(scenario_path)
    root = tree.getroot()

    # Find the planningProblem element
    scenario_planning_problem = root.find(".//planningProblem")
    if scenario_planning_problem is not None:
        scenario_initial_state = scenario_planning_problem.find(".//initialState")
        if scenario_initial_state is not None:
            # Extract position
            scenario_position = scenario_initial_state.find(".//position/point")
            scenario_x = scenario_position.find("x").text if scenario_position is not None else None
            scenario_y = scenario_position.find("y").text if scenario_position is not None else None

            # Extract velocity
            scenario_velocity = scenario_initial_state.find(".//velocity/exact")
            scenario_velocity_value = scenario_velocity.text if scenario_velocity is not None else None
    else:
        print("No planning problem found in the XML file.")

    eval_data["initial_position"] = {"x": scenario_x, "y": scenario_y}
    eval_data["initial_velocity"] = scenario_velocity_value

    tic = time.perf_counter()
    rs.initialize(*initialize_from_planning_problem(planning_problem))
    toc = time.perf_counter()
    eval_data["init_time"] = round(toc - tic, 5)
    print(f"Initialization took {toc - tic:3f} seconds")

    first_dc = False
    second_dc = False
    third_dc = False
    for i in range(iterations):
        print("Iteration -->", i)
        eval_data[i] = {}
        # compute reachable sets
        tic = time.perf_counter()
        eval_data[i]["Reachable_set_heuristics_time"] = rs.compute_next_corridor(
            step_start + 1, step_end, dt, point_mass_params.a_lon_max, automaton
        )
        toc = time.perf_counter()

        eval_data[i].update({"reachable_set": round(toc - tic, 5)})
        print(f"Reachable set computation took {toc - tic:3f} seconds")

        # create corridors
        tic = time.perf_counter()
        driving_corridors, eval_data[i]["Driving_corridors_heuristics_time"] = rs.extract_corridors()
        toc = time.perf_counter()

        eval_data[i].update({"dc_count": len(driving_corridors)})
        if len(driving_corridors) > 0:
            if not first_dc:
                eval_data[i].update({"dc1": round(toc - tic, 5)})
                first_dc = True
            elif first_dc and not second_dc:
                eval_data[i].update({"dc2": round(toc - tic, 5)})
                second_dc = True
            elif first_dc and second_dc and not third_dc:
                eval_data[i].update({"dc3": round(toc - tic, 5)})
                third_dc = True
        print("Driving corridor extraction of ", len(driving_corridors), f"corridors took {toc - tic:3f} seconds")

        for corridor in driving_corridors:
            draw_with_slider(step_start, step_end, scenario, planning_problem, corridor.reach_graph, clcs)

    print(eval_data)
    with open("Evaluation_data/HBS/" + scenario_name + ".yaml", "w") as file:
        yaml.dump(eval_data, file, default_flow_style=False)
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


def initialize_from_planning_problem(
    planning_problem: PlanningProblem,
) -> Tuple[int, float, float, float, float, float]:
    """Create arguments to initialize an executor from a planning problem."""
    state = planning_problem.initial_state
    # the planning problem does not contain an acceleration, so we return 0
    return state.time_step, state.position[0], state.position[1], state.velocity, 0, state.orientation


if __name__ == "__main__":
    main()
