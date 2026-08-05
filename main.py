import time
from typing import List, Tuple

import commonroad_clcs.pycrccosy as pycrccosy
import commonroad_route_planner.fast_api.fast_api as route_planner
import cr_reach_flow.cr_reach_flow_core as core
import pandas as pd
import seaborn as sns
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.planning.planning_problem import PlanningProblem
from commonroad.scenario.scenario import Scenario
from commonroad_clcs.clcs import CurvilinearCoordinateSystem
from commonroad_clcs.config import CLCSParams
from commonroad_dc import pycrcc
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario
from cr_reach_flow.visualization.interactive import InteractiveVisualization
from cr_reach_flow.visualization.scenario import draw_with_regions, draw_with_slider
from crcpp import World
from matplotlib import pyplot as plt


class Runner:
    dt: float
    step_start: int
    step_end: int
    initial_uncertainty: float
    point_mass_params: core.layers.propagation.PointMassParameters
    predicate_config: core.model_checking.PredicateConfiguration
    splitter_params: core.layers.semantic.SemanticSplitterParameters
    scenario: Scenario
    world: World
    planning_problem: PlanningProblem
    ccs: pycrccosy.CurvilinearCoordinateSystem
    collision_checker: pycrcc.CollisionChecker
    automaton: core.model_checking.FiniteAutomaton

    @property
    def inflation_radius(self) -> float:
        return (
            self.predicate_config.ego_width / 2
            if self.predicate_config.ego_width < self.predicate_config.ego_length
            else self.predicate_config.ego_length / 2
        )

    def __init__(self) -> None:
        # config values
        self.dt = 0.2
        self.step_start = 0
        self.step_end = 15
        self.initial_uncertainty = 0.01
        self.point_mass_params = core.layers.propagation.PointMassParameters()
        self.point_mass_params.a_lon_min = -9.5
        self.point_mass_params.a_lon_max = 11.5
        self.point_mass_params.a_lat_min = -2.0
        self.point_mass_params.a_lat_max = 2.0
        self.point_mass_params.v_lon_min = 0.0
        self.point_mass_params.v_lon_max = 50.8
        self.point_mass_params.v_lat_min = -4.0
        self.point_mass_params.v_lat_max = 4.0
        self.predicate_config = core.model_checking.PredicateConfiguration()
        self.splitter_params = core.layers.semantic.SemanticSplitterParameters()
        self.splitter_params.minimum_region_area = 0.01
        self.splitter_params.lanelet_inflation_radius = self.inflation_radius
        # read scenario
        scenario_path = "scenarios/original/ZAM_Merge-1_1_T-1.xml"
        # scenario_path = "scenarios/ZAM_Yield-1_1_T-1.xml"
        # scenario_path = "scenarios/USA_US101-6_1_T-1.xml"
        # scenario_path = "scenarios/ZAM_Tutorial-1_2_T-1.xml"
        self.scenario, planning_problems = CommonRoadFileReader(scenario_path).open()
        self.scenario, planning_problems = resample_scenario(self.scenario, planning_problems, self.dt)
        self.planning_problem = list(planning_problems.planning_problem_dict.values())[0]

        # # remove ego vehicle
        # ego_vehicle_id = self.planning_problem.planning_problem_id - 90000
        # ego_obstacle = self.scenario.obstacle_by_id(ego_vehicle_id)
        # self.scenario.remove_obstacle(ego_obstacle)

        self.world = World(self.scenario)

        # plan route and create CCS
        route = route_planner.generate_reference_path_from_lanelet_network_and_planning_problem(
            self.scenario.lanelet_network, self.planning_problem
        )

        self.predicate_config.route_lanelet_ids = route.lanelet_ids
        self.splitter_params.predicate_config = self.predicate_config
        self.ccs = CurvilinearCoordinateSystem(route.reference_path, CLCSParams())

        # create collision checker
        self.collision_checker = CollisionCheckerFactory(
            self.step_start, self.step_end, self.inflation_radius
        ).create_curvilinear_collision_checker(self.scenario, self.ccs)

        # create specification automaton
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
        self.automaton = core.model_checking.FiniteAutomaton(specs)

    def run_reach(self) -> core.graphs.DynamicReachGraph:
        init = core.initializers.base_set.CurvilinearUncertaintyInitializer(self.ccs, *([self.initial_uncertainty] * 4))
        layers = {
            "propagation": core.layers.propagation.PointMassPropagator(self.dt, self.point_mass_params),
            "splitting": core.layers.semantic.SemanticSplitter(
                self.automaton, self.world, self.ccs, self.splitter_params
            ),
            "repartitioning": core.layers.meta.GroupedByAutomatonStates(
                core.layers.repartition.PositionRepartitioner()
            ),
            "collision_checking": core.layers.collision.CollisionFilter(self.collision_checker),
        }

        draw_with_regions(
            self.step_start,
            self.scenario,
            self.planning_problem,
            layers["splitting"].lanelet_regions,
            self.ccs,
            plt.gca(),
        )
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
                core.post_processors.pruning.SemanticFinalStatePruner(self.automaton),
                core.post_processors.pruning.DanglingNodePruner(),
            ]
        )

        rs = core.executors.DynamicReachExecutor(self.step_start, self.step_end, init, layer, post)
        # rs = core.executors.CollisionReachExecutor(
        #     self.step_start, self.step_end, self.dt, self.point_mass_params, self.collision_checker, self.initial_uncertainty, self.ccs
        # )
        # rs = core.executors.SemanticReachExecutor(
        #     self.step_start,
        #     self.step_end,
        #     self.dt,
        #     self.point_mass_params,
        #     self.splitter_params,
        #     self.collision_checker,
        #     self.initial_uncertainty,
        #     self.automaton,
        #     self.world,
        #     self.ccs,
        # )

        tic = time.perf_counter()
        rs.initialize(*self._initialize())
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

        return graph

    def extract_corridors(
        self,
        reach_graph: core.graphs.DynamicReachGraph,
    ) -> List[core.driving_corridor.DynamicDrivingCorridor]:
        tic = time.perf_counter()
        component_graph = core.graphs.DynamicComponentGraph(reach_graph)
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
            self.draw_with_slider(corridor.reach_graph)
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
        return driving_corridors

    def draw_with_slider(
        self,
        graph: core.graphs.DynamicReachGraph,
    ) -> None:
        draw_with_slider(self.step_start, self.step_end, self.scenario, self.planning_problem, graph, self.ccs)

    def interactive_visualization(
        self,
        graph: core.graphs.DynamicReachGraph,
    ) -> None:
        InteractiveVisualization(self.scenario, self.planning_problem, self.ccs).draw_interactive_reach_graph(graph)

    def _initialize(
        self,
    ) -> Tuple[int, float, float, float, float, float]:
        """Create arguments to initialize an executor from a planning problem."""
        state = self.planning_problem.initial_state
        # the planning problem does not contain an acceleration, so we return 0
        return (
            state.time_step,
            state.position[0],
            state.position[1],
            state.velocity,
            state.acceleration,
            state.orientation,
        )


def main() -> None:
    runner = Runner()

    graph = runner.run_reach()
    runner.draw_with_slider(graph)
    # runner.interactive_visualization(graph)

    driving_corridors = runner.extract_corridors(graph)
    for corridor in driving_corridors:
        runner.draw_with_slider(corridor.reach_graph)

    # There is a really strange bug here where nanobind reports a memory leak of a CCS instance, whose address does not
    # match that of the CCS stored in runner (so there must be some other instance somewhere).
    # However, this only happens after we instantiate a (completely unrelated) matplotlib slider widget while the
    # C++ instance is alive.
    # Somehow, explicitly deleting the world instance of the runner fixes this.
    # Thus, I assume that some internal CCSs of the environment model are not properly deleted.
    del runner.world


if __name__ == "__main__":
    main()
