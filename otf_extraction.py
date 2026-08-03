# IRL Relevant imports:
import copy
import json
import os
import signal
import time
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator, List, Set, Tuple

import commonroad_clcs.pycrccosy as pycrccosy
import commonroad_route_planner.fast_api.fast_api as route_planner
import cr_reach_flow.cr_reach_flow_core as core  # type: ignore
import numpy as np
import pandas as pd
import torch
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.util import AngleInterval, Interval
from commonroad.geometry.shape import Rectangle
from commonroad.planning.goal import GoalRegion
from commonroad.planning.planning_problem import PlanningProblem, PlanningProblemSet
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import InitialState
from commonroad.scenario.trajectory import Trajectory
from commonroad_clcs.clcs import CurvilinearCoordinateSystem
from commonroad_clcs.config import CLCSParams
from commonroad_dc import pycrcc  # type: ignore
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario
from cr_reach_flow.visualization.scenario import draw_with_slider
from crcpp import World
from irl import expert_trajectories
from irl.utils import config, verbose_info, visualize_costs
from torch.utils.tensorboard import SummaryWriter


def _set_deterministic_seeds(seed: int = config.RANDOM_SEED):
    """Set seeds for numpy, torch, and other random sources for reproducibility.

    Only executes if config.DETERMINISTIC flag is True.

    :param seed: The seed value to use for all random number generators
    """
    if not config.DETERMINISTIC:
        return

    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed(seed)
        torch.cuda.manual_seed_all(seed)
    # Enable deterministic algorithms in PyTorch
    torch.use_deterministic_algorithms(True)
    torch.backends.cudnn.deterministic = True
    torch.backends.cudnn.benchmark = False


def _generate_next_seed(current_seed: int) -> int:
    """Generate next deterministic seed using RNG seeded with current seed.

    Only returns a new seed if config.DETERMINISTIC flag is True, otherwise returns the same seed.

    :param current_seed: The current seed value
    :return: A new deterministic seed derived from the current seed, or the same seed if not deterministic
    """
    if not config.DETERMINISTIC:
        return current_seed

    np.random.seed(current_seed)
    return int(np.random.randint(0, 2**31 - 1))


def _convert_final_state_to_goal_region(final_state):
    """
    Convert a final state from a trajectory to a GoalRegion.

    GoalRegion requires:
    - time_step as Interval
    - position as Shape (Rectangle)
    - velocity as optional Interval
    - orientation as optional AngleInterval

    :param final_state: The final state from a trajectory
    :return: GoalRegion with the final state
    """
    # Create a Rectangle around the final position with vehicle dimensions
    width = 4.0  # vehicle width (meters)
    length = 5.0  # vehicle length (meters)
    center = np.array(final_state.position)
    goal_shape = Rectangle(length=length, width=width, center=center, orientation=0)

    # Create a copy of the final state and convert to goal format
    goal_state = copy.copy(final_state)

    # Convert time_step to Interval
    goal_state.time_step = Interval(final_state.time_step, final_state.time_step)

    # Convert position to Shape
    goal_state.position = goal_shape

    # Convert velocity to Interval if present
    if hasattr(goal_state, "velocity") and goal_state.velocity is not None:
        goal_state.velocity = Interval(final_state.velocity, final_state.velocity)

    # Convert orientation to AngleInterval if present
    if hasattr(goal_state, "orientation") and goal_state.orientation is not None:
        goal_state.orientation = AngleInterval(final_state.orientation, final_state.orientation)

    # Remove non-goal fields (GoalRegion only allows time_step, position, velocity, orientation)
    for attr in ["acceleration", "yaw_rate", "slip_angle", "center_lanelet", "lon_position", "lat_position"]:
        if hasattr(goal_state, attr):
            setattr(goal_state, attr, None)

    # Create and return GoalRegion
    return GoalRegion(state_list=[goal_state])


def _find_replacement_ego_obstacle(
    scenario: Scenario, planning_problem_length: int
) -> Tuple[object, Trajectory, PlanningProblem]:
    """Return the first obstacle with a prediction trajectory long enough to serve as ego."""
    for obstacle in scenario.obstacles:
        if obstacle.prediction and len(obstacle.prediction.trajectory.state_list) >= planning_problem_length:
            ego_trajectory_cartesian = obstacle.prediction.trajectory
            final_state = obstacle.prediction.trajectory.final_state
            goal_region = _convert_final_state_to_goal_region(final_state)
            planning_problem = PlanningProblem(
                planning_problem_id=obstacle.obstacle_id + 90000,
                initial_state=obstacle.initial_state,
                goal_region=goal_region,
                ego_id=obstacle.obstacle_id,
            )
            return obstacle, ego_trajectory_cartesian, planning_problem

    raise ValueError(
        f"No obstacle with trajectory of at least {planning_problem_length} timesteps found. "
        f"Scenario {scenario.scenario_id} cannot be used for trajectory extraction."
    )


class StaticCost(core.driving_corridor.cost_functions.DynamicDrivabilityCost):
    static_cost: float

    def __init__(self, static_cost: float = 1.0) -> None:
        core.driving_corridor.cost_functions.DynamicDrivabilityCost.__init__(self)
        self.static_cost = static_cost

    def compute_cost(self, conn_comp: Set[core.nodes.DynamicReachNode], time_step: int) -> float:
        """
        Return a static value in order to sort all components independent of any outside factors.

        :param conn_comp: Set of ReachNodes, totaling one Connected Component
        :param time_step: The time step from which the ConnComp was computed
        :return: Computed cost as a float
        """
        return self.static_cost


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
            # Set up the cost visualization by initializing the CostVisualizer
            self.cost_visualizer = visualize_costs.CostVisualizer()

    def compute_cost(self, conn_comp: Set[core.nodes.DynamicReachNode], time_step: int) -> float:
        """
        Method to compute cost
        JVH: This method is crucial, the cost computations by the IRL trained NN will be called from here

        :param conn_comp: Set of ReachNodes, totaling one Connected Component
        :param time_step: The time step from which the ConnComp was computed
        :return:
        """
        # Simple cost computation using the area of reachnodes in a connected component
        conn_comp_area = 0  # currently area
        for node in conn_comp:
            lat_range = abs(node.set.position_rectangle.bounds[0] - node.set.position_rectangle.bounds[2])
            lon_range = abs(node.set.position_rectangle.bounds[1] - node.set.position_rectangle.bounds[3])
            node_area = lat_range * lon_range  # Compute the area of a reachable set / rectangle
            conn_comp_area = (
                conn_comp_area + node_area
            )  # sum up the area of reachable sets for full Connected Component

        cost = np.exp(-conn_comp_area) * self._scaling  # compute e^(sum(area reachnodes)

        if config.verbose:
            self.cost_visualizer.add_node(time_step, cost)
            verbose_info.print_cost_info(conn_comp, time_step, cost, node_area, lat_range, lon_range, conn_comp_area)

        return cost

    def compute_bb(self, conn_comp):
        """
        Calculates the bounding box corners, identical to the method used when calculation BB for IRL training
        The corners of the BB is currently used as NN input during training, and therefore also during inference
        :param conn_comp: The connected component for which the bounding box corners are computed
        :return: 8D Tensor (4 position corners + 4 velocity corners)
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


def cut_scenario_and_planning_problems(
    scenario: Scenario, planning_problems: PlanningProblemSet
) -> tuple[Scenario, PlanningProblemSet]:
    # currently we only take the first planning problem
    # identify for first planning problem the ego vehicle
    planning_problem: PlanningProblem = list(planning_problems.planning_problem_dict.values())[0]
    ego_vehicle_id = planning_problem.planning_problem_id - 90000
    ego_obstacle = scenario.obstacle_by_id(ego_vehicle_id)

    # get starting timestep of ego_vehicle
    ego_ts = ego_obstacle.initial_state.time_step

    # cut the scenario so that we only start at the starting point of the ego vehicle
    for obstacle in scenario.obstacles:
        starts_before_ego = obstacle.initial_state.time_step < ego_ts
        # cut the trajectory of the obstacle so that it only starts at ego_ts
        if starts_before_ego:
            # in this case the new initial state is in the state_list
            states_to_remove = [
                state for state in obstacle.prediction.trajectory.state_list if state.time_step < ego_ts
            ]
            # remove the cut-out states
            for s in states_to_remove:
                obstacle.prediction.trajectory.state_list.remove(s)

            # when state_list is empty, remove the obstacle from the scenario
            if len(obstacle.prediction.trajectory.state_list) == 0:
                scenario.remove_obstacle(obstacle)
                continue

        # Shift all remaining trajectory timesteps
        for s in obstacle.prediction.trajectory.state_list:
            s.time_step -= ego_ts

        if starts_before_ego:
            # Initial state was cut away -> promote first trajectory state
            new_initial_state = obstacle.prediction.trajectory.state_list.pop(0)
            obstacle.initial_state = new_initial_state.convert_state_to_state(InitialState())
            if len(obstacle.prediction.trajectory.state_list) == 0:
                # when no trajectory is left anymore, set the prediction to None
                obstacle.prediction = None
        else:
            # just update the timestep of the initial state as the initial state stays the initial state
            obstacle.initial_state.time_step -= ego_ts

        if obstacle.prediction:
            # set initial timestep of trajectories to be consistent again
            obstacle.prediction.trajectory.initial_time_step = obstacle.prediction.trajectory.state_list[0].time_step

    # update the planning problem
    planning_problem.initial_state.time_step = 0
    assert planning_problem.initial_state.time_step == scenario.obstacle_by_id(ego_vehicle_id).initial_state.time_step
    assert np.array_equal(
        planning_problem.initial_state.position,
        scenario.obstacle_by_id(ego_vehicle_id).initial_state.position,
    )

    return scenario, PlanningProblemSet([planning_problem])


class Runner:
    dt: float
    planning_cycle_steps: int  # planning happens every x-th step
    step_start: int
    step_end: int
    initial_uncertainty: float
    point_mass_params: core.layers.propagation.PointMassParameters
    predicate_config: core.model_checking.PredicateConfiguration
    splitter_params: core.layers.semantic.SemanticSplitterParameters
    scenario: Scenario
    world: World
    planning_problem: PlanningProblem
    ego_vehicle_trajectory_groundtruth: Trajectory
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
        # Ensure deterministic behavior
        _set_deterministic_seeds()

        # Verbose settings
        self.verbose = config.verbose
        self.verbose_timings = self.verbose or False  # Option to manually print timing information
        # config values
        self.dt = 0.2
        self.planning_cycle_steps = 2
        self.min_planning_problem_length = (
            12  # option for cutting the planning problem if expert trajectory is not long enough
        )
        self.planning_problem_length = 15
        self.step_start = 0
        self.step_end = self.planning_problem_length - self.planning_cycle_steps
        self.initial_uncertainty = 0.01
        self.point_mass_params = core.layers.propagation.PointMassParameters()
        self.point_mass_params.a_lon_min = -9.5
        self.point_mass_params.a_lon_max = 11.5
        self.point_mass_params.a_lat_min = -2.0
        self.point_mass_params.a_lat_max = 2.0
        self.point_mass_params.v_lon_min = 0.0
        # self.point_mass_params.v_lon_min = 10.0
        # self.point_mass_params.v_lon_max = 50.8
        self.point_mass_params.v_lon_max = 63.9  # increase as we are with highD on a highway
        self.point_mass_params.v_lat_min = -10.0
        self.point_mass_params.v_lat_max = 10.0
        self.predicate_config = core.model_checking.PredicateConfiguration()
        # self.predicate_config.ego_reaction_time = 0.2  # shorten reactiontime of ego vehicle
        self.splitter_params = core.layers.semantic.SemanticSplitterParameters()
        self.splitter_params.minimum_region_area = 0.01
        self.splitter_params.lanelet_inflation_radius = self.inflation_radius
        if (
            scenario_path is None
        ):  # The method "identify_driving_corridors" uses this parameter to iterate over multiple scenarios, if left empty use hard-coded path
            self.scenario_path = "scenarios/highD_converted_ego/DEU_LocationBLower2-1_21_T-150.xml"  # highD
        else:
            self.scenario_path = scenario_path  # Set scenario path to the path provided when calling the "Runner"
        self.scenario, planning_problems = CommonRoadFileReader(self.scenario_path).open()
        if self.verbose:
            print(f"\tdt: {self.dt}, scenario:{self.scenario.dt}, mod: {self.dt % self.scenario.dt}")
        if list(planning_problems.planning_problem_dict.values())[0].initial_state.time_step != 0:
            self.scenario, planning_problems = cut_scenario_and_planning_problems(self.scenario, planning_problems)
        self.scenario, planning_problems = resample_scenario(self.scenario, planning_problems, self.dt)
        self.planning_problem = list(planning_problems.planning_problem_dict.values())[0]

        # load simplified rules, if there are any for this specific scenario
        rules_path = None
        if isinstance(self.scenario_path, str):
            rules_path = self.scenario_path.replace(".xml", "_rules.json")
        elif isinstance(self.scenario_path, Path):
            rules_path = self.scenario_path.stem + "_rules.json"
        self.simplified_rules = None

        if rules_path is not None and os.path.isfile(rules_path):
            with open(rules_path, "r", encoding="utf-8") as f:
                self.simplified_rules = json.load(f)

        # dynamic obstacle id of ego vehicle = planning_problem_id - 90,000
        # reason: converter code planning_problem.py line 126: id = ego_vehicle_id + 100,000 and job_consumer.py line 172 dynamic obstacle id = obstacle_id + 10,000
        # prediction: trajectory contains the ground-truth trajectory of the obstacle
        max_reassignments = 5  # when we did not find an ego vehicle after trying out 5, we will skip
        reassignment_ct = 0
        while True:
            ego_vehicle_id = self.planning_problem.planning_problem_id - 90000
            ego_obstacle = self.scenario.obstacle_by_id(ego_vehicle_id)

            ego_trajectory_cartesian = None
            if ego_obstacle is not None and ego_obstacle.prediction:
                ego_trajectory_cartesian = ego_obstacle.prediction.trajectory

            # Case 1: trajectory exists but is shorter than desired — cut planning problem length and stop
            if (
                ego_obstacle is not None
                and ego_trajectory_cartesian
                and len(ego_trajectory_cartesian.state_list) >= self.min_planning_problem_length
                and len(ego_trajectory_cartesian.state_list) < self.planning_problem_length
            ):
                if self.verbose:
                    print(
                        f"Ego Vehicle trajectory too short. Planning Problem will be cut to "
                        f"{len(ego_trajectory_cartesian.state_list)} timesteps."
                    )
                self.planning_problem_length = len(ego_trajectory_cartesian.state_list)
                self.step_end = self.planning_problem_length - self.planning_cycle_steps
                break  # planning_problem_length was cut — stop

            # Case 2: missing ego, no trajectory, or below minimum — search for a replacement obstacle
            elif (
                ego_obstacle is None
                or (not ego_trajectory_cartesian)
                or (len(ego_trajectory_cartesian.state_list) < self.min_planning_problem_length)
            ):
                if self.verbose:
                    if ego_obstacle is None:
                        print(
                            "Ego vehicle not found in scenario (e.g. removed during resampling). "
                            "Ego vehicle will be exchanged to first obstacle with long enough trajectory."
                        )
                    else:
                        print(
                            "Ego Vehicle trajectory too short or does not exist. "
                            "Ego vehicle will be exchanged to first obstacle with long enough trajectory."
                        )
                ego_obstacle, ego_trajectory_cartesian, self.planning_problem = _find_replacement_ego_obstacle(
                    self.scenario, self.planning_problem_length
                )
                planning_problems = PlanningProblemSet([self.planning_problem])
                reassignment_ct += 1

            # Case 3: trajectory is long enough — nothing to do
            else:
                pass  # ego_obstacle and ego_trajectory_cartesian are valid as-is

            if ego_obstacle.initial_state.time_step != self.planning_problem.initial_state.time_step:
                raise Exception(
                    f"Ego Vehicle initial state {ego_obstacle.initial_state} is not fitting the "
                    f"planning problem initial state {self.planning_problem.initial_state}"
                )

            # If the new ego's initial time_step is non-zero, re-cut and loop again to re-evaluate
            if ego_obstacle.initial_state.time_step != 0 and reassignment_ct < max_reassignments:
                self.scenario, planning_problems = cut_scenario_and_planning_problems(self.scenario, planning_problems)
                self.planning_problem = list(planning_problems.planning_problem_dict.values())[0]
                # continue loop to re-check the new ego vehicle
            else:
                break  # valid ego vehicle found with time_step == 0 — done

        # we found a fitting ego vehicle, now we have to remove it from the scenario, so the ReachabilityAnalysis will not recognize it as an obstacle
        self.scenario.remove_obstacle(ego_obstacle)

        self.world = World(self.scenario)

        # plan route and create CCS
        route = route_planner.generate_reference_path_from_lanelet_network_and_planning_problem(
            self.scenario.lanelet_network, self.planning_problem
        )
        self.predicate_config.route_lanelet_ids = route.lanelet_ids
        self.splitter_params.predicate_config = self.predicate_config
        self.ccs = CurvilinearCoordinateSystem(route.reference_path, CLCSParams())

        # Convert ego vehicle trajectory from cartesian to curvilinear coordinates
        self.ego_vehicle_trajectory_groundtruth = self._convert_trajectory_to_curvilinear(
            ego_trajectory_cartesian, self.ccs
        )

        # create collision checker
        self.collision_checker = CollisionCheckerFactory(
            self.step_start, self.step_end + self.planning_cycle_steps, self.inflation_radius
        ).create_curvilinear_collision_checker(self.scenario, self.ccs)

        self.specs = []

        # create specification automaton
        self.specs = []
        # close the lane next to the ego vehicle trajectory - only needed for highD scenarios
        # adjacent_lanelet_id = self._get_adjacent_lanelet(self.ego_vehicle_trajectory_groundtruth)
        #
        # if adjacent_lanelet_id is not None:
        #     random_step = np.random.randint(self.step_start + 2, self.step_end)
        #     # lanelet is closed except you are already on it
        #     self.specs = [
        #         f"F[{random_step}, {random_step}] (!InLanelet_{adjacent_lanelet_id} | G InLanelet_{adjacent_lanelet_id})"  # only used for highD scenarios
        #     ]
        #     if self.verbose:
        #         print(f"\tClosing adjacent lanelet {adjacent_lanelet_id}")
        # else:
        #     # Fallback: use random lanelet if no adjacent lane found
        #     lanelets_list = [lanelet.lanelet_id for lanelet in self.scenario.lanelet_network.lanelets]
        #     random_lanelet = np.random.choice(lanelets_list)
        #     random_step = np.random.randint(self.step_start + 2, self.step_end)
        #     self.specs = [
        #         f"F[{random_step}, {random_step}] (!InLanelet_{random_lanelet} | G InLanelet_{random_lanelet})"
        #     ]
        #     if self.verbose:
        #         print(f"\tNo adjacent lanelet found. Using random lanelet {random_lanelet}")

        # add simplified rules to the specs from above
        if self.simplified_rules:
            # combine both rulesets
            self.specs = self.specs + self.simplified_rules

    def run_reach(
        self,
    ) -> core.graphs.DynamicReachGraph:
        # create executor
        rs = core.executors.DynamicReachabilityAnalysis(self.step_start, self.step_end, *self._create_layers())  #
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

        driving_corridor_list = []  # List used when creating the DataFrame, which stores the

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

            if config.verbose:  # Multiple methods to print information in the terminal
                verbose_info.print_graph_info(graph)
                verbose_info.print_graph_info(component_graph)
                verbose_info.print_map_reachgraph_componentgraph(component_graph, driving_corridors)

            yield from driving_corridors

            for corridor in driving_corridors:  # left as an iterator in case of multiple corridors
                driving_corridor_list.append(corridor)

        # if len(driving_corridor_list) == 0:
        #     import shutil
        #     plot_limits = compute_plot_limits(self.planning_problem, margin=50)
        #     rnd = MPRenderer(figsize=(15, 10), plot_limits=plot_limits)
        #     self.scenario.draw(rnd)
        #     self.planning_problem.draw(rnd)
        #     rnd.render()
        #
        #     output_dir = Path("data/plots")
        #     output_dir.mkdir(parents=True, exist_ok=True)
        #
        #     scenario_path = Path(self.scenario_path)
        #     stem = scenario_path.stem  # filename without extension
        #
        #     plt.savefig(output_dir / f"{stem}.png", dpi=150, bbox_inches="tight")
        #     plt.close(rnd.f)
        #
        #     # copy the source XML
        #     xml_src = scenario_path.with_suffix(".xml")
        #     if xml_src.exists():
        #         shutil.copy2(xml_src, output_dir / xml_src.name)
        #
        #     # copy the matching JSON, if it exists
        #     json_src = scenario_path.with_suffix(".json")
        #     if json_src.exists():
        #         shutil.copy2(json_src, output_dir / json_src.name)
        try:  # Save CVS of ConnCompGraph, only when more than 1 driving corridor was found
            if config.GENERATE_DATA and len(driving_corridor_list) > 1:
                expert_trajectories.save_conncomp_graph_as_dataframe(
                    component_graph,
                    driving_corridor_list,
                    scenario_name=self.scenario.scenario_id,
                    expert_trajectory_ground_truth=self.ego_vehicle_trajectory_groundtruth,
                    scenario=self.scenario,
                    ccs=self.ccs,
                )
        except Exception as e:
            print(f"Error saving expert trajectories: {e}")

    def draw_with_slider(
        self,
        graph: core.graphs.DynamicReachGraph,
    ) -> None:
        draw_with_slider(self.step_start, self.step_end, self.scenario, self.planning_problem, graph, self.ccs)

    def _get_adjacent_lanelet(self, trajectory: Trajectory) -> int:
        """
        Determine the lanelet ID adjacent to the ego vehicle trajectory.

        Analyzes the trajectory to find which lanelet it's on and returns an adjacent lanelet.
        In curvilinear coordinates, p_lat indicates the lateral position relative to the reference path.

        :param trajectory: The ego vehicle trajectory in curvilinear coordinates
        :return: The ID of an adjacent lanelet, or None if no adjacent lanelet exists
        """
        if not trajectory.state_list or not self.predicate_config.route_lanelet_ids:
            return None

        # Get the average lateral position from the trajectory
        avg_p_lat = np.mean([state.position[1] for state in trajectory.state_list])

        # Get the lanelet that the ego vehicle is on (from the route)
        # knows where the ego vehicle is as the route knew the initial state of the planning problem
        ego_lanelets = self.predicate_config.route_lanelet_ids

        if not ego_lanelets:
            return None

        # Start with the first lanelet on the route (ego is likely on one of these)
        current_lanelet_id = ego_lanelets[0]
        current_lanelet = self.scenario.lanelet_network.find_lanelet_by_id(current_lanelet_id)

        if current_lanelet is None:
            return None

        # Determine if we should look for left or right adjacent lanelet based on lateral position
        # Positive p_lat typically means the ego is shifted to the right, so we look for a left adjacent
        # Negative p_lat typically means the ego is shifted to the left, so we look for a right adjacent

        adjacent_lanelet_id = None

        if avg_p_lat > 0:  # Ego is on the right side, try to get left adjacent
            if current_lanelet.adj_left is not None:
                adjacent_lanelet_id = current_lanelet.adj_left
        else:  # Ego is on the left side, try to get right adjacent
            if current_lanelet.adj_right is not None:
                adjacent_lanelet_id = current_lanelet.adj_right

        # If no adjacent found on the preferred side, try the other side
        if adjacent_lanelet_id is None:
            if current_lanelet.adj_right is not None:
                adjacent_lanelet_id = current_lanelet.adj_right
            elif current_lanelet.adj_left is not None:
                adjacent_lanelet_id = current_lanelet.adj_left

        return adjacent_lanelet_id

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
            automaton = core.model_checking.FiniteAutomaton(
                self.specs, complete=min_violation
            )  # self.specs contains rules

        init = core.initializers.base_set.CurvilinearUncertaintyInitializer(self.ccs, *([self.initial_uncertainty] * 4))
        layers = [
            core.layers.propagation.PointMassPropagator(self.dt, self.point_mass_params),
            core.layers.semantic.SemanticSplitter(automaton, self.world, self.ccs, self.splitter_params),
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
        return (  # type: ignore
            state.time_step,
            state.position[0],
            state.position[1],
            state.velocity,
            state.acceleration,
            state.orientation,
        )

    @staticmethod
    def _create_drivability_cost(
        overlap_free: bool = True,
    ) -> core.driving_corridor.cost_functions.DynamicDrivabilityCost:
        return StaticCost(1.0)
        # cost_factory = core.driving_corridor.cost_functions.DynamicCostFactory
        # return cost_factory.make_area_cost(0.001, overlap_free)
        # return SizeCost(0.001)

    @staticmethod
    def _convert_trajectory_to_curvilinear(
        trajectory_cartesian: Trajectory, ccs: CurvilinearCoordinateSystem
    ) -> Trajectory:
        """
        Convert a trajectory from cartesian coordinates to curvilinear coordinates.

        :param trajectory_cartesian: Trajectory in cartesian coordinates (x, y)
        :param ccs: CurvilinearCoordinateSystem for coordinate conversion
        :return: Trajectory with positions converted to curvilinear coordinates (p_lon, p_lat)
        """
        new_state_list = []

        for state in trajectory_cartesian.state_list:
            try:
                # Convert position from cartesian (x, y) to curvilinear (p_lon, p_lat)
                x_cart = state.position[0]
                y_cart = state.position[1]
                curv_coords = ccs.convert_to_curvilinear_coords(x_cart, y_cart)
                p_lon = curv_coords[0]
                p_lat = curv_coords[1]

                # Create a new state with curvilinear position
                new_state = state.__class__()
                new_state.time_step = state.time_step
                new_state.position = np.array([p_lon, p_lat])
                new_state.velocity = state.velocity
                if hasattr(state, "acceleration"):
                    new_state.acceleration = state.acceleration
                if hasattr(state, "orientation"):
                    new_state.orientation = state.orientation
                if hasattr(state, "yaw_rate"):
                    new_state.yaw_rate = state.yaw_rate

                new_state_list.append(new_state)

            except Exception as e:
                print(f"Warning: Could not convert state at time step {state.time_step}: {e}")
                # Skip this state if conversion fails
                continue

        # Create new trajectory with converted states
        trajectory_curvilinear = Trajectory(
            initial_time_step=trajectory_cartesian.initial_time_step, state_list=new_state_list
        )

        return trajectory_curvilinear


def compute_plot_limits(planning_problem, margin=50):
    points = []

    # initial state position
    points.append(np.array(planning_problem.initial_state.position))

    # goal region: each state's position may be a Shape (Rectangle, Circle, Polygon...)
    # or, less commonly, just a lanelet id list -> no coordinates directly
    for goal_state in planning_problem.goal.state_list:
        if hasattr(goal_state, "position") and goal_state.position is not None:
            shape = goal_state.position
            # Shape objects expose .center; for more precision use .vertices if available (Polygon/Rectangle)
            if hasattr(shape, "vertices"):
                points.extend(shape.vertices)
            elif hasattr(shape, "center"):
                points.append(np.array(shape.center))

    points = np.array(points)
    x_min, y_min = points.min(axis=0) - margin
    x_max, y_max = points.max(axis=0) + margin
    return [x_min, x_max, y_min, y_max]


class ScenarioTimeoutError(Exception):
    pass


@contextmanager
def time_limit(seconds):
    """Raises ScenarioTimeoutError if the block doesn't finish within `seconds`.
    Unix-only (uses SIGALRM). Runs sequentially — no threads/processes spawned."""

    def _handler(signum, frame):
        raise ScenarioTimeoutError(f"Timed out after {seconds}s")

    if seconds is not None:
        old_handler = signal.signal(signal.SIGALRM, _handler)
        signal.alarm(seconds)
    try:
        yield
    finally:
        if seconds is not None:
            signal.alarm(0)
            signal.signal(signal.SIGALRM, old_handler)


def identify_driving_corridors():
    # Ensure deterministic behavior
    _set_deterministic_seeds()

    convert_all_files_at_location = True
    convert_previously_unconverted_files = False

    writer = SummaryWriter(f"runs/dataset_generation/{config.time_at_computation}_{config.HEURISTIC}")
    error_log: list[str] = []  # accumulates "scenario_name: exception message" entries
    hparam_dict = {
        "heuristic": config.HEURISTIC,
        "deterministic": config.DETERMINISTIC,
    }
    if config.DETERMINISTIC:
        hparam_dict["seed"] = config.RANDOM_SEED
    writer.add_hparams(hparam_dict, {})  # Add hyperparameters to TensorBoard

    max_retries = 0

    scenario_folder = config.xml_scenario_folder

    if convert_all_files_at_location and not convert_previously_unconverted_files:
        i = 0
        # target_scenario = "DEU_LocationBUpper2-1_212151_T-12300.xml"  # Target scenario for draw_with_slider
        with os.scandir(scenario_folder) as file_iterator:
            files_list = list(file_iterator)
            print(f"Found {len(files_list)} files in {scenario_folder}")
            for file in files_list:
                scenario_name = file.name
                if not scenario_name.endswith(".xml"):
                    # if scenario is not an xml file, skip
                    continue
                retries_generation = max_retries
                n_corridors = 0
                i += 1
                if i == 1:
                    continue  # skip first scenario
                try:
                    current_seed = config.RANDOM_SEED
                    while n_corridors <= 1 and retries_generation >= 0:
                        highD_scenario_path = f"{scenario_folder}{scenario_name}"
                        if "DEU_CologneFortiib-1_384950_T-5099.xml" in scenario_name:
                            pass
                        print("\n=====On-the-Fly Driving Corridor Extraction=====")
                        print(
                            f"\t {i} Scenario: {scenario_name}. Try {max_retries-retries_generation} of {max_retries}"
                        )

                        # Set new seed for each retry attempt
                        _set_deterministic_seeds(current_seed)

                        try:
                            with time_limit(config.SCENARIO_TIMEOUT_SECONDS):
                                runner_otf = Runner(scenario_path=highD_scenario_path)

                                # Call draw_with_slider if this is the target scenario
                                # if scenario_name == target_scenario:
                                #     print(f"\t Drawing slider visualization for target scenario: {target_scenario}")
                                #     graph_for_draw = runner_otf.run_reach()
                                #     runner_otf.draw_with_slider(graph_for_draw)
                                #     runner_otf._next_cycle()

                                driving_corridors = list(
                                    runner_otf.run_otf_dc(min_violation=False)
                                )  # JVH: Cost calculated here
                                n_corridors = len(driving_corridors)
                                print(f"Found {n_corridors} driving corridors")
                        except ScenarioTimeoutError:
                            print(
                                f"\t Scenario {scenario_name} exceeded {config.SCENARIO_TIMEOUT_SECONDS}s — skipping."
                            )
                            error_log.append(f"**{scenario_name}**: TIMEOUT after {config.SCENARIO_TIMEOUT_SECONDS}s")
                            n_corridors = 0
                            break  # exit the retry while-loop, move to next scenario

                        # Generate next seed for next retry (deterministically derived from current seed)
                        current_seed = _generate_next_seed(current_seed)
                        retries_generation -= 1
                    writer.add_scalar("Corridors", n_corridors, i)
                    writer.add_scalar(
                        "Szenario_Length", len(runner_otf.ego_vehicle_trajectory_groundtruth.state_list), i
                    )
                    if n_corridors > 1:
                        writer.add_scalar("Valid_Corridors", n_corridors, i)
                    writer.add_scalar("Retries", 4 - retries_generation, i)

                except Exception as e:
                    print(f"Error in scenario {scenario_name}: {e}")
                    writer.add_scalar("Corridors", 0, i)
                    writer.add_scalar("Error", 1, i)
                    error_log.append(f"**{scenario_name}**: {e}")
                    writer.add_text(
                        "Errors",
                        "\n\n".join(error_log),
                        global_step=i,
                    )

            if error_log:
                writer.add_text("Errors/Summary", f"Total errors: {len(error_log)}\n\n" + "\n\n".join(error_log))
            writer.flush()

    else:
        highD_scenario_names = pd.read_csv("data/trajectories/dataframes/unconverted_files.csv")
        print(highD_scenario_names)
        highD_scenario_names = highD_scenario_names["0"].tolist()
        print(f"Found {len(highD_scenario_names)} scenarios to convert")
        i = 0
        # target_scenario = "DEU_LocationBUpper2-1_212151_T-12300.xml"  # Target scenario for draw_with_slider

        for scenario_name in highD_scenario_names:
            i += 1
            retries_generation = max_retries
            n_corridors = 0
            try:
                current_seed = config.RANDOM_SEED
                while n_corridors <= 1 and retries_generation >= 0:
                    highD_scenario_path = f"{scenario_folder}{scenario_name}"
                    print("\n=====On-the-Fly Driving Corridor Extraction=====")
                    print(
                        f"\t {i}/{len(highD_scenario_names)} Scenario: {scenario_name}. Try {max_retries-retries_generation} of {max_retries}"
                    )

                    # Set new seed for each retry attempt
                    _set_deterministic_seeds(current_seed)

                    try:
                        with time_limit(config.SCENARIO_TIMEOUT_SECONDS):
                            runner_otf = Runner(scenario_path=highD_scenario_path)

                            # Call draw_with_slider if this is the target scenario
                            # if scenario_name == target_scenario:
                            #     print(f"\t Drawing slider visualization for target scenario: {target_scenario}")
                            #     graph_for_draw = runner_otf.run_reach()
                            #     runner_otf.draw_with_slider(graph_for_draw)
                            #     runner_otf._next_cycle()

                            driving_corridors = list(
                                runner_otf.run_otf_dc(min_violation=False)
                            )  # JVH: Cost calculated here
                            n_corridors = len(driving_corridors)
                            print(f"Found {n_corridors} driving corridors")
                    except ScenarioTimeoutError:
                        print(f"\t Scenario {scenario_name} exceeded {config.SCENARIO_TIMEOUT_SECONDS}s — skipping.")
                        error_log.append(f"**{scenario_name}**: TIMEOUT after {config.SCENARIO_TIMEOUT_SECONDS}s")
                        n_corridors = 0
                        break  # exit the retry while-loop, move to next scenario

                    # Generate next seed for next retry (deterministically derived from current seed)
                    current_seed = _generate_next_seed(current_seed)
                    retries_generation -= 1

                writer.add_scalar("Corridors", n_corridors, i)
                writer.add_scalar("Retries", 4 - retries_generation, i)

            except Exception as e:
                print(f"Error in scenario {scenario_name}: {e}")
                writer.add_scalar("Corridors", 0, i)
                writer.add_scalar("Error", 1, i)
                error_log.append(f"**{scenario_name}**: {e}")
                writer.add_text(
                    "Errors",
                    "\n\n".join(error_log),
                    global_step=i,
                )

        if error_log:
            writer.add_text("Errors/Summary", f"Total errors: {len(error_log)}\n\n" + "\n\n".join(error_log))
        writer.flush()


def main() -> None:
    # Ensure deterministic behavior from the start
    _set_deterministic_seeds()
    identify_driving_corridors()


if __name__ == "__main__":
    main()
