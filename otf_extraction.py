import os
import time
from typing import Iterator, List, Set, Tuple

import commonroad_dc.pycrccosy as pycrccosy
import commonroad_route_planner.fast_api.fast_api as route_planner
import cr_reach_flow.cr_reach_flow_core as core  # type: ignore
import numpy as np
import torch
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad_dc import pycrcc  # type: ignore
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario
from cr_reach_flow.visualization.scenario import draw_with_slider
from torch.utils.tensorboard import SummaryWriter

# JVH imports:
from IRL import expert_trajectories
from IRL.transformer_net import TransformerRewardNetwork
from utils import config, verbose_info, visualize_costs


class SizeCost(core.driving_corridor.cost_functions.DynamicDrivabilityCost):
    _scaling: float
    last_step: int

    def __init__(self, scaling: float = 1.0) -> None:
        # explicitly call the constructor of the C++ base class, note that super() should not be used here,
        # see https://pybind11.readthedocs.io/en/stable/advanced/classes.html#overriding-virtual-functions-in-python
        core.driving_corridor.cost_functions.DynamicDrivabilityCost.__init__(self)
        self._scaling = scaling
        self.verbose = config.verbose
        if self.verbose:
            self.cost_visualizer = visualize_costs.CostVisualizer()
        if config.USE_COST_NN:
            self.reward_net = TransformerRewardNetwork(  # TODO central storage of architecture
                n_features=8,
                d_model=64,  # Transformer hidden dimension
                nhead=4,  # Number of attention heads
                num_layers=2,  # Number of transformer layers
                dim_feedforward=128,  # FFN dimension
                dropout=0.1,
                use_positional_encoding=False,  # Not needed for single-token
            )
            # Load the model weights once during initialization
            try:
                # model_path = "data/networks/25.12.05:16:38:17_IRLagent_epoch20_FCN.pth"
                model_path = "data/networks/25.12.08:16:24:13_IRLagent_epoch20_transformer.pth"
                checkpoint = torch.load(model_path)
                if "model_state_dict" in checkpoint:
                    self.reward_net.load_state_dict(checkpoint["model_state_dict"])
                else:
                    self.reward_net.load_state_dict(checkpoint)
                self.reward_net.eval()
            except Exception as e:
                print(f"Error loading reward network: {e}")

    def compute_cost(self, conn_comp: Set[core.nodes.DynamicReachNode], time_step: int) -> float:
        """
        Method to compute cost
        JVH: This method is crucial, the cost computations by the IRL agent will be called from here

        The Commented-out code below is the original implementation of the cost function

        :param conn_comp: Set of ReachNodes, totalling one Connected Component
        :param time_step: The time step from which the ConnComp was computed
        :return:
        """
        if config.USE_COST_NN:
            input_features = self.compute_bb(conn_comp)

            reward = self.reward_net(input_features).item()
            cost = 1 / reward

        else:  # Simple cost computation using the area of reachnodes in a connected component
            conn_comp_area = 0  # currently area
            for node in conn_comp:
                lat_range = abs(node.set.position_rectangle.bounds[0] - node.set.position_rectangle.bounds[2])
                lon_range = abs(node.set.position_rectangle.bounds[1] - node.set.position_rectangle.bounds[3])
                node_area = lat_range * lon_range  # Compute area of a reachable set / rectangle
                conn_comp_area = (
                    conn_comp_area + node_area
                )  # sum up area of reachable sets for full Connected Component

            cost = np.exp(conn_comp_area) * self._scaling  # compute e^(sum(area reachnodes)
            if config.verbose:
                self.cost_visualizer.add_node(time_step, cost)
                verbose_info.print_cost_info(
                    conn_comp, time_step, cost, node_area, lat_range, lon_range, conn_comp_area
                )

        return cost

    def compute_bb(self, conn_comp):
        """
        Calculates the bounding box corners, identical to the method used when calculation BB for IRL training
        :param conn_comp:
        :return:
        """

        # Bounding boxes in lon / lat direction for p & v
        p_lon_min_bb = float("inf")  # minimal longitudinal position of all reachnodes
        p_lat_min_bb = float("inf")  # minimal lateral position of all reachnodes
        p_lon_max_bb = float("-inf")  # ... (you get it)
        p_lat_max_bb = float("-inf")
        v_lon_min_bb = float("inf")  # minimal longitudinal velocity of all reachnodes
        v_lat_min_bb = float("inf")  # ... (and so on)
        v_lon_max_bb = float("-inf")
        v_lat_max_bb = float("-inf")
        for node in conn_comp:
            s = node.set
            p_lon_min = s.p_lon_min  # minimal longitudinal position
            p_lat_min = s.p_lat_min  # minimal lateral position
            p_lon_max = s.p_lon_max  # ... (you get it)
            p_lat_max = s.p_lat_max
            v_lon_min = s.v_lon_min  # minimal longitudinal velocity
            v_lat_min = s.v_lat_min  # ... (and so on)
            v_lon_max = s.v_lon_max
            v_lat_max = s.v_lat_max

            p_lon_min_bb = min(p_lon_min, p_lon_min_bb)
            p_lat_min_bb = min(p_lat_min, p_lat_min_bb)
            p_lon_max_bb = max(p_lon_max, p_lon_max_bb)
            p_lat_max_bb = max(p_lat_max, p_lat_max_bb)
            v_lon_min_bb = min(v_lon_min, v_lon_min_bb)
            v_lat_min_bb = min(v_lat_min, v_lat_min_bb)
            v_lon_max_bb = max(v_lon_max, v_lon_max_bb)
            v_lat_max_bb = max(v_lat_max, v_lat_max_bb)

        training_features = [
            p_lon_max_bb,
            p_lon_min_bb,
            p_lat_max_bb,
            p_lat_min_bb,
            v_lon_max_bb,
            v_lon_min_bb,
            v_lat_max_bb,
            v_lat_min_bb,
        ]

        return torch.tensor(training_features)


class Runner:
    dt: float
    planning_cycle_steps: int  # planning happens every x-th step
    step_start: int
    step_end: int
    initial_uncertainty: float
    point_mass_params: core.layers.propagation.PointMassParameters
    predicate_config: core.model_checking.PredicateConfiguration
    splitter_params: core.layers.semantic.SemanticSplitterParameters
    scenario_path: str
    scenario: Scenario
    planning_problem: PlanningProblem
    ccs: pycrccosy.CurvilinearCoordinateSystem
    collision_checker: pycrcc.CollisionChecker
    specs: List[str]

    @property
    def inflation_radius(self) -> float:
        return (
            self.predicate_config.ego_width / 2
            if self.predicate_config.ego_width < self.predicate_config.ego_length
            else self.predicate_config.ego_length / 2
        )

    def __init__(self, scenario_path=None) -> None:
        # Verbose settings
        self.verbose = config.verbose
        self.verbose_timings = self.verbose or False  # Option to manually only print timing information
        # config values
        self.dt = 0.2
        self.planning_cycle_steps = 2
        self.step_start = 0
        self.step_end = 15 - self.planning_cycle_steps
        self.initial_uncertainty = 0.01
        self.point_mass_params = core.layers.propagation.PointMassParameters()
        self.point_mass_params.a_lon_min = -9.5
        self.point_mass_params.a_lon_max = 11.5
        self.point_mass_params.a_lat_min = -2.0
        self.point_mass_params.a_lat_max = 2.0
        self.point_mass_params.v_lon_min = 0.0
        # self.point_mass_params.v_lon_min = 10.0
        self.point_mass_params.v_lon_max = 50.8
        self.point_mass_params.v_lat_min = -4.0
        self.point_mass_params.v_lat_max = 4.0
        self.predicate_config = core.model_checking.PredicateConfiguration()
        self.splitter_params = core.layers.semantic.SemanticSplitterParameters()
        self.splitter_params.minimum_region_area = 0.01
        self.splitter_params.lanelet_inflation_radius = self.inflation_radius
        if scenario_path is None:
            self.scenario_path = "scenarios/highD_converted/train/DEU_LocationEUpper18-1_185251_T-5400.xml"  # NB highD
            # self.scenario_path = "scenarios/original/ZAM_Merge-1_1_T-1.xml"  # NB note the updated path
            # self.scenario_path = "scenarios/DEU_Test-1_1_T-1.xml"
            # self.scenario_path = "scenarios/ZAM_Yield-1_1_T-1.xml"
            # self.scenario_path = "scenarios/USA_US101-6_1_T-1.xml"
            # self.scenario_path = "scenarios/ZAM_Tutorial-1_2_T-1.xml"
        else:
            self.scenario_path = scenario_path
        self.scenario, planning_problems = CommonRoadFileReader(self.scenario_path).open()
        if self.verbose:
            print(f"\tdt: {self.dt}, scenario:{self.scenario.dt}, mod: {self.dt % self.scenario.dt}")
        self.scenario, planning_problems = resample_scenario(self.scenario, planning_problems, self.dt)
        self.planning_problem = list(planning_problems.planning_problem_dict.values())[0]

        # plan route and create CCS
        route = route_planner.generate_reference_path_from_lanelet_network_and_planning_problem(
            self.scenario.lanelet_network, self.planning_problem
        )
        self.splitter_params.route_lanelet_ids = set(route.lanelet_ids)
        reference_path = pycrccosy.Util.resample_polyline(route.reference_path, 2.0)
        self.ccs = pycrccosy.CurvilinearCoordinateSystem(reference_path)

        # create collision checker
        self.collision_checker = CollisionCheckerFactory(
            self.step_start, self.step_end + self.planning_cycle_steps, self.inflation_radius
        ).create_curvilinear_collision_checker(self.scenario, self.ccs)

        # create specification automaton
        # route.lanelet_ids {I think this is the initial lanelet}
        lanelets_list = []
        for lanelet in self.scenario.lanelet_network.lanelets:
            lanelets_list.append(lanelet.lanelet_id)
            # lanelet.lanelet_id {I think these are all the possible lanelets}
        random_lanelet = np.random.choice(lanelets_list)
        random_step = np.random.randint(self.step_start + 2, self.step_end)
        self.specs = [f"F[{random_step}, {random_step}] (!InLanelet_{random_lanelet} | G InLanelet_{random_lanelet})"]
        # self.specs = ["F[10,10] G (LeftOf_V8 -> (Behind_V8 | InFrontOf_V8))"]
        # self.specs = [
        #     """
        #     G (OnMainCarriageway & Behind_V8 & OnAccessRamp_V8 & F OnMainCarriageway_V8 ->
        #         !(!OnRightLane & F OnRightLane))
        #     """
        # ]
        # self.specs = ["F[9, 9] (!InLanelet_1 | G InLanelet_1)"]
        # self.specs = ["G (!InLanelet_2 & !InLanelet_4)"]
        # self.specs = ["true"]

    def run_reach(
        self,
    ) -> core.graphs.DynamicReachGraph:
        # create executor
        rs = core.executors.DynamicReachabilityAnalysis(self.step_start, self.step_end, *self._create_layers())
        # rs = core.executors.DynamicReachExecutor(self.step_start, self.step_end, *self._create_layers())

        # initialize executor
        tic = time.perf_counter()
        rs.initialize(*self._initialize())
        toc = time.perf_counter()
        if self.verbose_timings:
            print(f"\tInitialization took               {toc - tic:3f} seconds")

        # compute reachable sets
        tic = time.perf_counter()
        rs.run_to_next_goal()
        # rs.compute()
        toc = time.perf_counter()
        if self.verbose_timings:
            print(f"\tReachable set computation took    {toc - tic:3f} seconds")

        # create reachability graph
        tic = time.perf_counter()
        graph = rs.get_post_processed_reach_graph()
        toc = time.perf_counter()
        if self.verbose_timings:
            print(f"\tGraph creation took               {toc - tic:3f} seconds")

        return graph

    def run_sequential_dc(
        self,
    ) -> Iterator[core.driving_corridor.DynamicDrivingCorridor]:
        self._next_cycle()

        print("Running sequential driving corridor extraction")
        graph = self.run_reach()

        # extract driving corridors
        tic = time.perf_counter()
        component_graph = core.graphs.DynamicComponentGraph(graph)
        drivability_cost = self._create_drivability_cost(overlap_free=True)
        dc_extractor = core.driving_corridor.DynamicDrivingCorridorExtractor(drivability_cost)
        driving_corridors = dc_extractor.extract(component_graph)
        toc = time.perf_counter()
        print(f"\tDriving corridor extraction took  {toc - tic:3f} seconds")

        yield from driving_corridors

    def run_otf_dc(
        self,
        min_violation: bool = False,
    ) -> Iterator[core.driving_corridor.DynamicDrivingCorridor]:
        print("Running regular reachability analysis for the previous planning cycle")
        graph_prev_cycle = self.run_reach()
        # self.draw_with_slider(graph_prev_cycle)
        comp_graph_prev_cycle = core.graphs.DynamicComponentGraph(graph_prev_cycle)

        self._next_cycle()

        print("Running on-the-fly driving corridor extraction")
        # create predictive cost function
        drivability_cost = self._create_drivability_cost(overlap_free=True)  # JVH: CostFunc initialized here
        cost_factory = core.driving_corridor.cost_functions.DynamicCostFactory
        # time offset is always 0, because we do not reset the initial time step to 0 for the second cycle
        heuristic = cost_factory.make_predictive_cost(drivability_cost, comp_graph_prev_cycle, 0)
        # ignoring the future development of a reach node by setting the heuristic weight to 0
        # will cause a different corridor to be selected first
        sum_cost = cost_factory.make_weighted_sum_cost([(1, drivability_cost), (1, heuristic)])

        # create executor
        automaton = core.model_checking.FiniteAutomaton(self.specs, complete=min_violation)
        if min_violation:
            frontier = core.executors.frontiers.DynamicFrontierFactory.make_min_violation_speedy_search_frontier(
                sum_cost, automaton, self.step_end
            )
        else:
            frontier = core.executors.frontiers.DynamicFrontierFactory.make_speedy_search_frontier(sum_cost)
            # frontier = core.executors.frontiers.DynamicFrontierFactory.make_uniform_cost_search_frontier(drivability_cost)
            # frontier = core.executors.frontiers.DynamicFrontierFactory.make_a_star_search_frontier(drivability_cost, heuristic)
        rs = core.executors.DynamicReachabilityAnalysis(
            self.step_start, self.step_end, *self._create_layers(min_violation, automaton), frontier
        )

        # create driving corridor extractor
        # We need to store the cost in a variable to extend its lifetime, in case we override it from Python
        # see https://github.com/pybind/pybind11/issues/1145, https://github.com/pybind/pybind11/issues/1333
        drivability_cost_dc_extractor = self._create_drivability_cost(
            overlap_free=False
        )  # JVH: CostFunc initialized here
        dc_extractor = core.driving_corridor.DynamicFilteringDrivingCorridorExtractor(drivability_cost_dc_extractor)

        # initialize executor
        tic = time.perf_counter()
        rs.initialize(*self._initialize())
        toc = time.perf_counter()
        if self.verbose_timings:
            print(f"\tInitialization took               {toc - tic:3f} seconds")

        driving_corridor_list = []

        while True:  # JVH: This iterates over all driving corridors until all are found
            # compute reachable sets
            tic = time.perf_counter()
            goal_reached = rs.run_to_next_goal()  # JVH: Cost calculated here (small graph)
            if config.verbose:
                test_graph = rs.get_post_processed_reach_graph()
                print(f"\t {test_graph}, {type(test_graph)}")

            toc = time.perf_counter()
            if self.verbose_timings:
                print(f"\tReachable set computation took    {toc - tic:3f} seconds")

            # break if no more goals are reached
            if not goal_reached:
                break

            # create corridors
            tic = time.perf_counter()
            graph = rs.get_post_processed_reach_graph()
            component_graph = core.graphs.DynamicComponentGraph(
                graph
            )  # JVH: This combines the reachnodes into ConnComps therefore fewer nodes (objects in graph)
            driving_corridors = dc_extractor.extract(component_graph)  # JVH: Cost calculated here (once per DrivingCor)
            toc = time.perf_counter()
            if self.verbose_timings:
                print(f"\tDriving corridor extraction took  {toc - tic:3f} seconds")

            if config.verbose:  # currently multiple verbose methods have been left, might be
                verbose_info.print_graph_info(graph)
                verbose_info.print_graph_info(component_graph)
                verbose_info.print_map_reachgraph_componentgraph(component_graph, driving_corridors)

            yield from driving_corridors

            for corridor in driving_corridors:  # left as an iterator in case of multiple corridor
                driving_corridor_list.append(corridor)
        try:
            if (
                config.GENERATE_CSV and len(driving_corridor_list) > 1
            ):  # Removed in Git due to pipeline failing {25.11.04 still failing}
                expert_trajectories.save_conncomp_graph_as_dataframe(
                    component_graph, driving_corridor_list, scenario_name=self.scenario.scenario_id
                )
        except Exception as e:
            print(f"Error saving expert trajectories: {e}")

    def draw_with_slider(
        self,
        graph: core.graphs.DynamicReachGraph,
    ) -> None:
        draw_with_slider(self.step_start, self.step_end, self.scenario, self.planning_problem, graph, self.ccs)

    def _next_cycle(self) -> None:
        # update the planning problem to the next planning cycle
        init_state = self.planning_problem.initial_state
        init_state.time_step += self.planning_cycle_steps
        dt = self.dt * self.planning_cycle_steps
        init_state.position[0] += np.cos(init_state.orientation) * init_state.velocity * dt
        init_state.position[1] += np.sin(init_state.orientation) * init_state.velocity * dt
        self.step_start += self.planning_cycle_steps
        self.step_end += self.planning_cycle_steps

    def _create_layers(
        self,
        min_violation: bool = False,
        automaton: core.model_checking.FiniteAutomaton = None,
    ) -> Tuple[core.initializers.NodeInitializer, core.layers.Layer, core.post_processors.PostProcessor]:
        if automaton is None:
            automaton = core.model_checking.FiniteAutomaton(self.specs, complete=min_violation)

        init = core.initializers.base_set.CurvilinearUncertaintyInitializer(self.ccs, *([self.initial_uncertainty] * 4))
        layers = [
            core.layers.propagation.PointMassPropagator(self.dt, self.point_mass_params),
            core.layers.semantic.SemanticSplitter(
                automaton, self.scenario_path, self.dt, self.ccs, self.splitter_params
            ),
            core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
            core.layers.collision.CollisionFilter(self.collision_checker),
            core.layers.meta.GroupedByAutomatonStates(core.layers.repartition.PositionRepartitioner()),
        ]
        post = [core.post_processors.pruning.SemanticFinalStatePruner(automaton)] if not min_violation else []
        post += [core.post_processors.pruning.DanglingNodePruner()]
        return init, core.layers.meta.Sequential(layers), core.post_processors.meta.Sequential(post)

    def _initialize(
        self,
    ) -> Tuple[int, float, float, float, float, float]:
        """Create arguments to initialize an executor from a planning problem."""
        state = self.planning_problem.initial_state
        # the planning problem does not contain an acceleration, so we return 0
        return state.time_step, state.position[0], state.position[1], state.velocity, 0, state.orientation  # type: ignore

    @staticmethod
    def _create_drivability_cost(
        overlap_free: bool = True,
    ) -> core.driving_corridor.cost_functions.DynamicDrivabilityCost:
        # cost_factory = core.driving_corridor.cost_functions.DynamicCostFactory
        # return cost_factory.make_area_cost(0.001, overlap_free)
        return SizeCost(0.001)

    def _print_corridor_info(self, corridor):
        """
        Simple reusable method used to gain insight into the driving corridor class and it's usage
        :param corridor: Driving corridor
        """
        print(corridor)
        print("=====" * 20)
        print("dir(corridor): ")
        print("\t\t", dir(corridor))

        print("\ndir(corridor.reach_graph)):")
        print("\t\t", dir(corridor.reach_graph))


def main() -> None:
    # print("\n=====Sequential Driving Corridor Extraction=====\n")
    # runner_sequential = Runner()
    # driving_corridors = list(runner_sequential.run_sequential_dc())
    # print(f"Found {len(driving_corridors)} driving corridors")
    # for corridor in driving_corridors:
    # runner_sequential.draw_with_slider(corridor.reach_graph)
    # pass

    # graphVis = visualize_costs.GraphVisualizer

    convert_all_files_at_location = True
    writer = SummaryWriter(f"runs/CSV_generation/{config.time_at_computation}")
    max_retries = 10

    if convert_all_files_at_location and True:
        i = 0
        highD_scenario_folder = "scenarios/highD_converted/"
        with os.scandir(highD_scenario_folder) as file_iterator:
            for file in file_iterator:
                scenario_name = file.name
                retries_generation = max_retries
                n_corridors = 0
                i += 1
                try:
                    while n_corridors <= 1 and retries_generation >= 0:
                        highD_scenario_path = f"{highD_scenario_folder}{scenario_name}"
                        print("\n=====On-the-Fly Driving Corridor Extraction=====")
                        print(
                            f"\t {i} Scenario: {scenario_name}. Try {max_retries-retries_generation} of {max_retries}"
                        )

                        runner_otf = Runner(scenario_path=highD_scenario_path)
                        driving_corridors = list(
                            runner_otf.run_otf_dc(min_violation=False)
                        )  # JVH: Cost calculated here
                        n_corridors = len(driving_corridors)
                        print(f"Found {n_corridors} driving corridors")
                        retries_generation -= 1
                    writer.add_scalar("Corridors", n_corridors, i)
                    writer.add_scalar("Retries", 4 - retries_generation, i)

                except Exception as e:
                    print(f"Error in scenario {scenario_name}: {e}")
                    writer.add_scalar("Corridors", 0, i)
                    writer.add_scalar("Error", 1, i)

            writer.flush()

    else:
        highD_scenario_folder = "scenarios/highD_converted/"
        highD_scenario_names = [
            "DEU_LocationALower11-1_119001_T-9150.xml",
            "DEU_LocationAUpper28-1_287351_T-7500.xml",
            "DEU_LocationCLower5-1_512601_T-12750.xml",
            "DEU_LocationELower21-1_2115301_T-15450.xml",
            "DEU_LocationEUpper18-1_185251_T-5400.xml",
        ]
        i = 0

        for scenario_name in highD_scenario_names:
            i += 1
            retries_generation = max_retries
            n_corridors = 0
            try:
                while n_corridors <= 1 and retries_generation >= 0:
                    highD_scenario_path = f"{highD_scenario_folder}{scenario_name}"
                    print("\n=====On-the-Fly Driving Corridor Extraction=====")
                    print(
                        f"\t {i}/{len(highD_scenario_names)} Scenario: {scenario_name}. Try {max_retries-retries_generation} of {max_retries}"
                    )

                    runner_otf = Runner(scenario_path=highD_scenario_path)
                    driving_corridors = list(runner_otf.run_otf_dc(min_violation=False))  # JVH: Cost calculated here
                    n_corridors = len(driving_corridors)
                    print(f"Found {n_corridors} driving corridors")
                    retries_generation -= 1

                    # for corridor in driving_corridors:
                    #     runner_otf._print_corridor_info(corridor)
                    #     graphVis.draw_driving_corridors(graphVis, corridor.reach_graph)
                    #     runner_otf.draw_with_slider(
                    #         corridor.reach_graph
                    #     )  # uncomment to draw the scenario {not interactive in pycharm...}
                    #
                    #     # Save corridors
                    #     pass
                    #     if config.verbose or 0:
                    #         verbose_info.print_corridor_info(corridor)

                    # print("\n=====On-the-Fly Driving Corridor Extraction with Minimum Violation=====\n")
                    # runner_otf = Runner()
                    # driving_corridors = list(runner_otf.run_otf_dc(min_violation=True))
                    # print(f"Found {len(driving_corridors)} driving corridors")
                    # for corridor in driving_corridors:
                    #      runner_otf.draw_with_slider(corridor.reach_graph)
                writer.add_scalar("Corridors", n_corridors, i)
                writer.add_scalar("Retries", 4 - retries_generation, i)

            except Exception as e:
                print(f"Error in scenario {scenario_name}: {e}")
                writer.add_scalar("Corridors", 0, i)
                writer.add_scalar("Error", 1, i)
        writer.flush()


if __name__ == "__main__":
    main()
