import os
import re

from irl.expert_trajectories import create_and_save_scenario_tensors

os.environ["SKBUILD_EDITABLE_SKIP"] = "cr_reach_flow;irl"

# IRL Relevant imports:
import copy
import json
import multiprocessing as mp
import shutil
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator, List, Optional, Set, Tuple

import commonroad_clcs.pycrccosy as pycrccosy
import commonroad_route_planner.fast_api.fast_api as route_planner
import cr_reach_flow.cr_reach_flow_core as core  # type: ignore
import numpy as np
import pandas as pd
import torch
from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.common.util import AngleInterval, Interval
from commonroad.geometry.shape import Polygon
from commonroad.planning.goal import GoalRegion
from commonroad.planning.planning_problem import PlanningProblem, PlanningProblemSet
from commonroad.scenario.scenario import Scenario
from commonroad.scenario.state import ExtendedPMState, InitialState
from commonroad.scenario.trajectory import Trajectory
from commonroad_clcs.clcs import CurvilinearCoordinateSystem
from commonroad_clcs.config import CLCSParams
from commonroad_dc import pycrcc  # type: ignore
from cr_reach_flow.collision_checker.collision_checker_factory import CollisionCheckerFactory
from cr_reach_flow.scenario.resampling import resample_scenario
from cr_reach_flow.visualization.scenario import draw_with_slider, draw_with_slider_and_ego
from crcpp import World
from irl import expert_trajectories
from irl.utils import config, verbose_info, visualize_costs
from torch.utils.tensorboard import SummaryWriter

mp.set_start_method("forkserver", force=True)
mp.set_forkserver_preload(["cr_reach_flow", "cr_reach_flow.cr_reach_flow_core", "irl"])


@dataclass(eq=False)
class ExtendedPMStateCurvilinear(ExtendedPMState):
    """
    Extension of ExtendedPMState for states expressed in a curvilinear
    (Frenet) coordinate system, where position is (p_lon, p_lat) rather
    than a global Cartesian (s_x, s_y), and orientation/velocity are
    expressed relative to the reference path.

    :param _velocity_y_override: Explicitly set lateral velocity (v_lat),
        used instead of the Cartesian sin(orientation) * velocity formula,
        which does not hold once velocity/orientation are path-relative.
    """

    _velocity_y_override: Optional[float] = field(default=None, repr=False, compare=False)

    @property
    def velocity_y(self) -> Optional[float]:
        """
        Velocity_y: :math:`v_y` in lateral direction.
        Returns the explicitly-set override (e.g. v_lat from a curvilinear
        conversion) if present, otherwise None. Does NOT fall back to the
        Cartesian sin(orientation)*velocity formula, since that does not
        apply once orientation/position are path-relative.
        """
        return self._velocity_y_override

    @velocity_y.setter
    def velocity_y(self, value: Optional[float]) -> None:
        self._velocity_y_override = value


def load_and_preprocess_scenario(scenario_path, new_dt: float) -> Tuple[Scenario, PlanningProblemSet]:
    """
    Load a scenario from disk, cut it so it starts at the file's original
    planning-problem ego (if that ego doesn't already start at time_step 0),
    and resample it to new_dt. Independent of which obstacle will later be
    used as ego, so it's shared/deterministic across all ego candidates.
    """
    scenario, planning_problems = CommonRoadFileReader(str(scenario_path)).open()
    if list(planning_problems.planning_problem_dict.values())[0].initial_state.time_step != 0:
        scenario, planning_problems = cut_scenario_and_planning_problems(scenario, planning_problems)
    for obstacle in scenario.obstacles:
        for state in obstacle.prediction.trajectory.state_list:
            val = getattr(state, "acceleration", None)
            # Checks both if the attribute exists AND if it has a value set (not None)
            # acceleration has to be set, as the World initializer requires it
            if val is None:
                state.add_attribute("acceleration")
                state.set_value("acceleration", 0.0)

        # all states should have the same attributes
        # adjust if necessary
        # 1. Gather the union of all attributes used across every state
        all_attributes = set().union(*(state.used_attributes for state in obstacle.prediction.trajectory.state_list))

        # 2. Ensure every state has all attributes present in the union
        for state in obstacle.prediction.trajectory.state_list:
            missing_attributes = all_attributes - set(state.used_attributes)
            for attr in missing_attributes:
                state.add_attribute(attr)
                state.set_value(attr, 0.0)

        # check initial state that it has acceleration
        if not getattr(obstacle.initial_state, "acceleration", None):
            obstacle.initial_state.acceleration = 0.0
    scenario, planning_problems = resample_scenario(scenario, planning_problems, new_dt)
    return scenario, planning_problems


def get_candidate_ego_obstacle_ids(scenario: Scenario, min_planning_problem_length: int) -> List[int]:
    """Obstacle ids whose prediction trajectory is long enough to serve as ego."""
    return [
        obstacle.obstacle_id
        for obstacle in scenario.obstacles
        if obstacle.prediction and len(obstacle.prediction.trajectory.state_list) >= min_planning_problem_length
    ]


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


def _convert_final_state_to_goal_region(final_state, width=4.0, length=5.0):
    """
    Convert a final state from a trajectory to a GoalRegion using an
    explicit Polygon (vehicle footprint at the final heading), instead
    of a Rectangle shape.
    """
    center = np.array(final_state.position)
    theta = final_state.orientation  # use the ACTUAL heading, not 0

    # Corners of the vehicle footprint in the local (vehicle) frame
    local_corners = np.array(
        [
            [length / 2, width / 2],
            [length / 2, -width / 2],
            [-length / 2, -width / 2],
            [-length / 2, width / 2],
            [length / 2, width / 2],  # close the polygon
        ]
    )

    # Rotate by heading, translate to world position
    rot = np.array(
        [
            [np.cos(theta), -np.sin(theta)],
            [np.sin(theta), np.cos(theta)],
        ]
    )
    world_corners = (rot @ local_corners.T).T + center

    goal_shape = Polygon(vertices=world_corners)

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


def find_bad_states(scenario, around_ts, window=3):
    for obstacle in scenario.obstacles:
        if not obstacle.prediction:
            continue
        for s in obstacle.prediction.trajectory.state_list:
            if abs(s.time_step - around_ts) <= window:
                pos = getattr(s, "position", "MISSING")
                if pos is None or (hasattr(pos, "__len__") and len(pos) == 0):
                    print(f"BAD STATE: obstacle {obstacle.obstacle_id}, ts={s.time_step}, position={pos}")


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

        # Static obstacles (or any obstacle without a prediction) have no trajectory
        # to cut — they either stay as-is (their single initial_state isn't affected
        # by the ego time shift beyond re-basing time_step) or, if their single state
        # is before ego_ts, they simply don't exist yet at the new t=0 and should be
        # dropped like a fully-cut-away dynamic obstacle.
        if obstacle.prediction is None:
            if starts_before_ego:
                scenario.remove_obstacle(obstacle)
                continue
            obstacle.initial_state.time_step -= ego_ts
            continue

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
            if new_initial_state.position is None:
                raise ValueError(
                    f"Obstacle {obstacle.obstacle_id}: state at cut boundary (ts={new_initial_state.time_step}) "
                    f"has position=None — likely a resampling artifact. Skipping/fixing needed before cutting."
                )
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


def _refresh_lanelet_network_spatial_index(scenario: Scenario) -> None:
    """
    Rebuild the lanelet network's cached shapely polygons and STRtree in place.

    Needed after any operation that changes lanelet geometry (e.g. translate_rotate)
    or that may not carry over cached/derived state cleanly (e.g. copy.deepcopy of
    the scenario), since find_lanelet_by_position / find_most_likely_lanelet_by_state
    rely on this cache being in sync with the actual lanelet polygons.
    """
    lanelet_network = scenario.lanelet_network
    for lanelet_id, lanelet in lanelet_network._lanelets.items():
        lanelet_network._buffered_polygons[lanelet_id] = lanelet.polygon.shapely_object
    lanelet_network._create_strtree()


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
    ego_vehicle_trajectory_groundtruth_curvilinear: Trajectory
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

    def __init__(self, scenario_path, ego_obstacle_id: int, base_scenario: Optional[Scenario] = None) -> None:
        # Ensure deterministic behavior
        _set_deterministic_seeds()

        # Verbose settings
        self.verbose = config.verbose
        self.verbose_timings = self.verbose or False
        # config values
        self.dt = 0.2
        self.planning_cycle_steps = 2
        self.min_planning_problem_length = 12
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
        self.point_mass_params.v_lon_max = 63.9
        self.point_mass_params.v_lat_min = -10.0
        self.point_mass_params.v_lat_max = 10.0
        self.predicate_config = core.model_checking.PredicateConfiguration()
        self.splitter_params = core.layers.semantic.SemanticSplitterParameters()
        self.splitter_params.minimum_region_area = 0.01
        self.splitter_params.lanelet_inflation_radius = self.inflation_radius
        self.scenario_path = (
            scenario_path
            if scenario_path is not None
            else "scenarios/highD_converted_ego/DEU_LocationBLower2-1_21_T-150.xml"
        )

        # Get a scenario to work on. If a preprocessed base_scenario is supplied (the
        # common case: the caller already ran load_and_preprocess_scenario once and is
        # looping over several ego candidates), deep-copy it so per-ego mutations below
        # never leak into other ego candidates. Otherwise load + preprocess from disk.
        if base_scenario is not None:
            self.scenario = copy.deepcopy(base_scenario)
            _refresh_lanelet_network_spatial_index(self.scenario)
        else:
            self.scenario, _ = load_and_preprocess_scenario(self.scenario_path, self.dt)

        if self.verbose:
            print(f"\tdt: {self.dt}, scenario:{self.scenario.dt}, mod: {self.dt % self.scenario.dt}")

        # load simplified rules for this specific (scenario, ego) pair, if any exist
        # (naming matches the rule-simplification script's output_stem: "<stem>_<ego_id>_rules.json")
        if isinstance(self.scenario_path, str):
            rules_path = self.scenario_path.replace(".xml", f"_{ego_obstacle_id}_rules.json")
        else:
            rules_path = str(
                Path(self.scenario_path).with_name(f"{Path(self.scenario_path).stem}_{ego_obstacle_id}_rules.json")
            )
        self.simplified_rules = None
        if rules_path is not None and os.path.isfile(rules_path):
            with open(rules_path, "r", encoding="utf-8") as f:
                self.simplified_rules = json.load(f)

        if "highD" not in config.xml_scenario_folder and "mona" not in config.xml_scenario_folder:
            assert os.path.isfile(
                rules_path
            ), "Only HighD scenarios are allowed without rules. Please first create simplified rules for your scenario with the commonroad-rule-simplification module."

        # --- Build ego from the explicitly given obstacle id. No fallback search:
        # the caller is expected to have enumerated valid candidates up front (see
        # get_candidate_ego_obstacle_ids) and to skip/try-the-next-one on failure. ---
        ego_obstacle = self.scenario.obstacle_by_id(ego_obstacle_id)
        if ego_obstacle is None or not ego_obstacle.prediction:
            raise ValueError(f"Obstacle {ego_obstacle_id} not found or has no trajectory in {self.scenario_path}.")

        if ego_obstacle.initial_state.yaw_rate is None:
            ego_obstacle.initial_state.yaw_rate = 0.0
        if ego_obstacle.initial_state.slip_angle is None:
            ego_obstacle.initial_state.slip_angle = 0.0

        ego_trajectory_cartesian = ego_obstacle.prediction.trajectory
        # add initial state of the ego vehicle to ego vehicle trajectory
        ego_trajectory_cartesian.state_list.insert(
            0, ego_obstacle.initial_state.convert_state_to_state(ExtendedPMState())
        )
        # set yaw rate for the initial state if it is missing
        # yaw rate is needed as it is set with all other states
        if not getattr(ego_trajectory_cartesian.state_list[0], "yaw_rate", None):
            ego_trajectory_cartesian.state_list[0].yaw_rate = 0.0

        ego_trajectory_cartesian.initial_time_step = 0
        if len(ego_trajectory_cartesian.state_list) < self.min_planning_problem_length:
            raise ValueError(
                f"Obstacle {ego_obstacle_id} trajectory too short "
                f"({len(ego_trajectory_cartesian.state_list)} < {self.min_planning_problem_length})."
            )
        if len(ego_trajectory_cartesian.state_list) < self.planning_problem_length:
            if self.verbose:
                print(
                    f"Ego {ego_obstacle_id} trajectory too short. Planning Problem cut to "
                    f"{len(ego_trajectory_cartesian.state_list)} timesteps."
                )
            self.planning_problem_length = len(ego_trajectory_cartesian.state_list)
            self.step_end = self.planning_problem_length - self.planning_cycle_steps
        if len(ego_trajectory_cartesian.state_list) > (
            self.step_end - self.step_start + 1
        ):  # we go from step start to step end, including both
            # cut the state list
            for state in ego_trajectory_cartesian.state_list[self.step_end + 1 :]:
                ego_trajectory_cartesian.state_list.remove(state)

        final_state = ego_trajectory_cartesian.state_list[-1]
        goal_region = _convert_final_state_to_goal_region(final_state)

        self.planning_problem = PlanningProblem(
            planning_problem_id=ego_obstacle_id + 90000,
            initial_state=ego_obstacle.initial_state,
            goal_region=goal_region,
            ego_id=ego_obstacle_id,
        )
        planning_problems = PlanningProblemSet([self.planning_problem])

        # Align this ego's start to time_step 0, if it isn't already there
        if ego_obstacle.initial_state.time_step != 0:
            self.scenario, planning_problems = cut_scenario_and_planning_problems(self.scenario, planning_problems)
            self.planning_problem = list(planning_problems.planning_problem_dict.values())[0]
            ego_obstacle = self.scenario.obstacle_by_id(ego_obstacle_id)
            if ego_obstacle is None:
                raise ValueError(f"Obstacle {ego_obstacle_id} vanished after cutting scenario {self.scenario_path}.")

        assert ego_obstacle.initial_state.time_step == self.planning_problem.initial_state.time_step == 0

        # remove the chosen ego from the scenario so it isn't treated as an obstacle
        self.scenario.remove_obstacle(ego_obstacle)

        self.ego_vehicle = ego_obstacle

        self.world = World(self.scenario)

        # plan route and create CCS
        route = route_planner.generate_reference_path_from_lanelet_network_and_planning_problem(
            self.scenario.lanelet_network, self.planning_problem
        )
        self.ego_reference_path = route.reference_path
        self.predicate_config.route_lanelet_ids = route.lanelet_ids
        self.splitter_params.predicate_config = self.predicate_config
        self.ccs = CurvilinearCoordinateSystem(route.reference_path, CLCSParams())

        # Convert ego vehicle trajectory from cartesian to curvilinear coordinates
        self.ego_vehicle_trajectory_groundtruth_cartesian = ego_trajectory_cartesian
        # TODO: don't use curvilinear trajectory anymore - only stay in cartesian
        self.ego_vehicle_trajectory_groundtruth_curvilinear = self._convert_trajectory_to_curvilinear(
            ego_trajectory_cartesian, self.ccs, route.reference_path
        )

        # create collision checker
        self.collision_checker = CollisionCheckerFactory(
            self.step_start, self.step_end + self.planning_cycle_steps, self.inflation_radius
        ).create_curvilinear_collision_checker(self.scenario, self.ccs)

        # create specification automaton
        self.specs = []
        # close the lane next to the ego vehicle trajectory - only needed for highD scenarios
        if "highd" in config.xml_scenario_folder.lower():
            adjacent_lanelet_id = self._get_adjacent_lanelet(self.ego_vehicle_trajectory_groundtruth_curvilinear)

            if adjacent_lanelet_id is not None:
                random_step = np.random.randint(self.step_start + 2, self.step_end)
                # lanelet is closed except you are already on it
                self.specs = [
                    f"F[{random_step}, {random_step}] (!InLanelet_{adjacent_lanelet_id} | G InLanelet_{adjacent_lanelet_id})"  # only used for highD scenarios
                ]
                if self.verbose:
                    print(f"\tClosing adjacent lanelet {adjacent_lanelet_id}")
            else:
                # Fallback: use random lanelet if no adjacent lane found
                lanelets_list = [lanelet.lanelet_id for lanelet in self.scenario.lanelet_network.lanelets]
                random_lanelet = np.random.choice(lanelets_list)
                random_step = np.random.randint(self.step_start + 2, self.step_end)
                self.specs = [
                    f"F[{random_step}, {random_step}] (!InLanelet_{random_lanelet} | G InLanelet_{random_lanelet})"
                ]
                if self.verbose:
                    print(f"\tNo adjacent lanelet found. Using random lanelet {random_lanelet}")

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
        # create predictive cost function
        drivability_cost = self._create_drivability_cost(overlap_free=True)  # JVH: CostFunc initialized here
        sum_cost = drivability_cost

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

        # if len(driving_corridor_list) > 1:
        #     draw_with_slider_and_ego(
        #         self.step_start, self.step_end, self.scenario, self.planning_problem, self.ego_vehicle, graph,
        #         self.ccs
        #     )

        try:  # Save CVS of ConnCompGraph, only when more than 1 driving corridor was found
            if config.GENERATE_DATA and 1 < len(driving_corridor_list) <= config.MAX_CORRIDORS_PER_SCENARIO:
                expert_trajectories.save_conncomp_graph_as_dataframe(
                    component_graph,
                    driving_corridor_list,
                    scenario_name=self.scenario.scenario_id,
                    expert_trajectory_ground_truth_curvilinear=self.ego_vehicle_trajectory_groundtruth_curvilinear,
                    expert_trajectory_ground_truth_cartesian=self.ego_vehicle_trajectory_groundtruth_cartesian,
                    scenario=self.scenario,
                    planning_problem=self.planning_problem,
                    reference_path=self.ego_reference_path,
                    ccs=self.ccs,
                )
        except Exception as e:
            print(f"Error saving expert trajectories: {e}")

    def draw_with_slider(
        self,
        graph: core.graphs.DynamicReachGraph,
    ) -> None:
        draw_with_slider(self.step_start, self.step_end, self.scenario, self.planning_problem, graph, self.ccs)

    def draw_with_slider_and_ego(
        self,
        graph: core.graphs.DynamicReachGraph,
    ) -> None:
        draw_with_slider_and_ego(
            self.step_start, self.step_end, self.scenario, self.planning_problem, self.ego_vehicle, graph, self.ccs
        )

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
        trajectory_cartesian: Trajectory,
        ccs: CurvilinearCoordinateSystem,
        reference_path: Optional[np.ndarray] = None,
    ) -> Trajectory:
        """
        Convert a trajectory from cartesian coordinates to curvilinear coordinates.

        :param trajectory_cartesian: Trajectory in cartesian coordinates (x, y)
        :param ccs: CurvilinearCoordinateSystem for coordinate conversion
        :param reference_path: The polyline used to build `ccs` (Nx2 array). Used as a
            source of known-valid anchor points for the out-of-domain fallback. If not
            provided, out-of-domain states are dropped as before (no fallback possible).
        :return: Trajectory with positions converted to curvilinear coordinates (p_lon, p_lat)
        """

        def _normalize_angle(angle: float) -> float:
            return float(np.arctan2(np.sin(angle), np.cos(angle)))

        def _extract_xy(vec) -> tuple[float, float]:
            if hasattr(vec, "x") and hasattr(vec, "y"):
                x_val = vec.x() if callable(vec.x) else vec.x
                y_val = vec.y() if callable(vec.y) else vec.y
                return float(x_val), float(y_val)
            return float(vec[0]), float(vec[1])

        def _reference_orientation(p_lon: float) -> float:
            try:
                tangent = ccs.tangent(p_lon)
                t_x, t_y = _extract_xy(tangent)
                return float(np.arctan2(t_y, t_x))
            except Exception:
                p_plus = ccs.convert_to_cartesian_coords(p_lon + 0.1, 0.0)
                p_minus = ccs.convert_to_cartesian_coords(p_lon - 0.1, 0.0)
                d_x = float(p_plus[0] - p_minus[0])
                d_y = float(p_plus[1] - p_minus[1])
                return float(np.arctan2(d_y, d_x))

        def _reference_curvature(p_lon: float, ds: float = 0.1) -> float | None:
            try:
                psi_plus = _reference_orientation(p_lon + ds)
                psi_minus = _reference_orientation(p_lon - ds)
                return _normalize_angle(psi_plus - psi_minus) / (2.0 * ds)
            except Exception:
                return None

        def _nearest_valid_point(
            x_cart: float, y_cart: float, max_iter: int = 30, tol: float = 1e-3
        ) -> Optional[tuple[float, float, np.ndarray]]:
            """
            Bisect from the nearest reference-path point (p_lat=0, known valid) toward
            (x_cart, y_cart) to find the point closest to the target that still lies
            inside the CCS projection domain.

            :return: (clamped_x, clamped_y, curv_coords) of the closest valid point, or
                None if no reference path was provided or even the anchor is invalid.
            """
            if reference_path is None or len(reference_path) == 0:
                return None

            ref_points = np.asarray(reference_path)
            dists = np.hypot(ref_points[:, 0] - x_cart, ref_points[:, 1] - y_cart)
            anchor_x, anchor_y = ref_points[int(np.argmin(dists))]

            try:
                ccs.convert_to_curvilinear_coords(float(anchor_x), float(anchor_y))
            except Exception:
                # Even the on-path anchor is invalid -- can't help via this method.
                return None

            # Bisect t in [0, 1]: t=0 -> anchor (valid), t=1 -> target (invalid).
            # Find the largest t that's still valid.
            lo, hi = 0.0, 1.0
            best_t = 0.0
            for _ in range(max_iter):
                mid = (lo + hi) / 2.0
                mx = anchor_x + mid * (x_cart - anchor_x)
                my = anchor_y + mid * (y_cart - anchor_y)
                try:
                    ccs.convert_to_curvilinear_coords(float(mx), float(my))
                    best_t = mid
                    lo = mid
                except Exception:
                    hi = mid
                if hi - lo < tol:
                    break

            clamped_x = anchor_x + best_t * (x_cart - anchor_x)
            clamped_y = anchor_y + best_t * (y_cart - anchor_y)
            curv_coords = ccs.convert_to_curvilinear_coords(float(clamped_x), float(clamped_y))
            return float(clamped_x), float(clamped_y), curv_coords

        new_state_list = []

        for state in trajectory_cartesian.state_list:
            x_cart, y_cart = state.position[0], state.position[1]
            used_fallback = False

            try:
                curv_coords = ccs.convert_to_curvilinear_coords(x_cart, y_cart)
            except Exception as e:
                fallback = _nearest_valid_point(x_cart, y_cart)
                if fallback is None:
                    print(f"Warning: Could not convert state at time step {state.time_step}: {e}")
                    continue
                clamped_x, clamped_y, curv_coords = fallback
                offset = float(np.hypot(clamped_x - x_cart, clamped_y - y_cart))
                print(
                    f"Warning: state at time step {state.time_step} outside projection domain "
                    f"({e}); clamped to nearest valid point, {offset:.3f} m away."
                )
                used_fallback = True

            try:
                p_lon = curv_coords[0]
                p_lat = curv_coords[1]
                psi_ref = _reference_orientation(p_lon)

                new_state = ExtendedPMStateCurvilinear()
                new_state.time_step = state.time_step
                new_state.position = np.array([p_lon, p_lat])

                velocity_x = getattr(state, "velocity", None)
                velocity_y = getattr(state, "velocity_y", None)
                orientation = getattr(state, "orientation", None)

                theta = None
                v_lon = 0.0
                v_lat = 0.0

                if velocity_x is not None and velocity_y is not None:
                    velocity_x = float(velocity_x)
                    velocity_y = float(velocity_y)
                    v_lon = velocity_x * np.cos(psi_ref) + velocity_y * np.sin(psi_ref)
                    v_lat = -velocity_x * np.sin(psi_ref) + velocity_y * np.cos(psi_ref)
                    if orientation is not None:
                        theta = _normalize_angle(float(orientation) - psi_ref)
                elif velocity_x is not None and orientation is not None:
                    speed = float(velocity_x)
                    theta = _normalize_angle(float(orientation) - psi_ref)
                    v_lon = speed * np.cos(theta)
                    v_lat = speed * np.sin(theta)
                elif velocity_x is not None:
                    v_lon = float(velocity_x)

                if hasattr(new_state, "velocity"):
                    new_state.velocity = float(v_lon)
                if hasattr(new_state, "velocity_y"):
                    new_state.velocity_y = float(v_lat)

                if hasattr(state, "acceleration"):
                    new_state.acceleration = state.acceleration
                if hasattr(state, "orientation"):
                    new_state.orientation = float(theta) if theta is not None else state.orientation
                if hasattr(state, "yaw_rate"):
                    yaw_rate = state.yaw_rate
                    if yaw_rate is not None:
                        curvature = _reference_curvature(p_lon)
                        new_state.yaw_rate = (
                            float(yaw_rate) - curvature * float(v_lon) if curvature is not None else float(yaw_rate)
                        )
                    else:
                        new_state.yaw_rate = yaw_rate

                new_state_list.append(new_state)

            except Exception as e:
                label = " (after domain clamp)" if used_fallback else ""
                print(f"Warning: Could not convert state at time step {state.time_step}{label}: {e}")
                continue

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


def _worker_run_otf_dc(scenario_path, seed, result_queue):
    """Runs in a separate process. Loads + preprocesses the scenario once, then runs
    on-the-fly driving-corridor extraction once per candidate ego obstacle (instead of
    falling back to a single replacement ego when the file's original ego is missing or
    too short). Only picklable, minimal data goes through the queue.
    """
    try:
        _set_deterministic_seeds(seed)

        dt = 0.2
        min_planning_problem_length = 12

        base_scenario, planning_problems = load_and_preprocess_scenario(scenario_path, dt)
        if config.MULTIPLY_SCENARIOS:
            candidate_ego_ids = get_candidate_ego_obstacle_ids(base_scenario, min_planning_problem_length)
        else:
            first_problem = next(iter(planning_problems.planning_problem_dict.values()))
            ego_vehicle_id = first_problem.planning_problem_id - 90000
            candidate_ego_ids = [ego_vehicle_id]

        results = []  # list of (ego_obstacle_id, n_corridors, traj_len) or (ego_obstacle_id, None, None) on failure
        valid_scenarios = 0
        for ego_obstacle_id in candidate_ego_ids:
            try:
                runner_otf = Runner(
                    scenario_path=scenario_path,
                    ego_obstacle_id=ego_obstacle_id,
                    base_scenario=base_scenario,
                )
                runner_otf.scenario.scenario_id = f"{base_scenario.scenario_id}_ego{ego_obstacle_id}"
                if config.ONLY_UPDATE_SCENARIO_TENSORS:
                    # Check if parquet files use the new naming convention.
                    # If not, copy the files from the old naming convention.
                    folder = Path(config.folder_path_DF[0])

                    new_scenario_id = runner_otf.scenario.scenario_id
                    old_scenario_id = new_scenario_id.replace(f"_ego{ego_obstacle_id}", "")

                    new_parquet_files = list(
                        folder.glob(f"{new_scenario_id}_*.parquet")
                    )  # _* is needed for ConnComp and ReachGraph sub-fix

                    if not new_parquet_files:
                        old_parquet_files = [
                            f for f in folder.glob(f"{old_scenario_id}_*.parquet") if not re.search(r"_ego\d+", f.name)
                        ]

                        if old_parquet_files:
                            for old_file in old_parquet_files:
                                new_file = folder / old_file.name.replace(
                                    old_scenario_id,
                                    new_scenario_id,
                                    1,
                                )

                                shutil.copy2(old_file, new_file)

                                print(f"Copied: {old_file.name} -> {new_file.name}")
                        else:
                            print(
                                f"WARNING: No parquet files found for either "
                                f"'{new_scenario_id}_*.parquet' or "
                                f"'{old_scenario_id}_*.parquet'"
                            )
                            results.append((ego_obstacle_id, None, None))
                            continue

                    create_and_save_scenario_tensors(
                        scenario_name=runner_otf.scenario.scenario_id,
                        expert_trajectory_ground_truth_curvilinear=runner_otf.ego_vehicle_trajectory_groundtruth_curvilinear,
                        expert_initial_state=runner_otf.ego_vehicle.initial_state,
                        scenario=runner_otf.scenario,
                        planning_problem=runner_otf.planning_problem,
                        reference_path=runner_otf.ego_reference_path,
                        ccs=runner_otf.ccs,
                        should_save=True,
                    )
                    results.append((ego_obstacle_id, 9999, 9999))
                    continue
                driving_corridors = list(runner_otf.run_otf_dc(min_violation=False))
                n_corridors = len(driving_corridors)
                if n_corridors > 1:
                    valid_scenarios += 1
                traj_len = len(runner_otf.ego_vehicle_trajectory_groundtruth_curvilinear.state_list)
                results.append((ego_obstacle_id, n_corridors, traj_len))
                if valid_scenarios == config.MAX_NUMBERS_OF_SAMPLES_PER_SCENARIO:
                    # we have enough samples for this scenario - continue
                    break
            except Exception as e:
                results.append((ego_obstacle_id, None, None))
                print(f"    Ego {ego_obstacle_id} failed: {e}")

        result_queue.put(("ok", results))
    except Exception as e:
        result_queue.put(("error", repr(e)))


def run_scenario_with_hard_timeout(scenario_path, seed, timeout_seconds):
    ctx = mp.get_context("forkserver")
    result_queue = ctx.Queue()
    p = ctx.Process(target=_worker_run_otf_dc, args=(scenario_path, seed, result_queue))
    p.start()
    p.join(timeout=timeout_seconds)

    if p.is_alive():
        p.terminate()  # SIGTERM
        p.join(5)
        if p.is_alive():
            p.kill()  # SIGKILL, hard stop — works no matter what it's stuck in
            p.join()
        return ("timeout", None)

    if not result_queue.empty():
        status, payload = result_queue.get()
        return (status, payload)
    return ("error", "process exited without a result (crash?)")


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

    scenario_folder = Path(config.xml_scenario_folder)

    if convert_all_files_at_location and not convert_previously_unconverted_files:
        i = 0
        file_ct = 0
        xml_files = list(scenario_folder.glob("*.xml"))
        print(f"Found {len(xml_files)} XML files in {scenario_folder}")
        for file in scenario_folder.glob("*.xml"):
            scenario_name = file.name
            retries_generation = max_retries
            one_corridor = []
            file_ct += 1
            try:
                current_seed = config.RANDOM_SEED
                n_corridors = 0
                while n_corridors <= 1 and retries_generation >= 0:
                    highD_scenario_path = f"{scenario_folder}/{scenario_name}"
                    print("\n=====On-the-Fly Driving Corridor Extraction=====")
                    print(
                        f"\t {file_ct} Scenario: {scenario_name}. Try {max_retries-retries_generation} of {max_retries}"
                    )

                    status, payload = run_scenario_with_hard_timeout(
                        highD_scenario_path, current_seed, config.SCENARIO_TIMEOUT_SECONDS
                    )
                    if status == "ok":
                        if config.ONLY_UPDATE_SCENARIO_TENSORS:
                            print(
                                "In mode to only save tensors, no reach analysis was done and no connected components were created"
                            )
                            results = payload
                            for r in results:
                                if r[1] == 9999 and r[2] == 9999:
                                    print(f"Updated Scenario Encoder Input tensors for scenario {r[0]}")
                        else:
                            results = payload  # list of (ego_id, n_corridors, traj_len)
                            for r in results:
                                i += 1
                                writer.add_scalar("Corridors", r[1], i)
                                writer.add_scalar("Szenario_Length", r[2], i)
                                if r[1] > 1:
                                    print(
                                        f"Found {r[1]} driving corridors for ego {r[0]} with trajectory length {r[2]}"
                                    )
                                    writer.add_scalar("Valid_Corridors", r[1], i)
                                else:
                                    one_corridor.append(r[0])
                            for ego_id, ego_corridors, _ in results:
                                if ego_corridors is None:
                                    error_log.append(f"**{scenario_name}** (ego {ego_id}): failed")
                    elif status == "timeout":
                        print(
                            f"\t Scenario {scenario_name} exceeded {config.SCENARIO_TIMEOUT_SECONDS}s — killed, skipping."
                        )
                        error_log.append(f"**{scenario_name}**: TIMEOUT after {config.SCENARIO_TIMEOUT_SECONDS}s")
                        break  # give up on this scenario, don't retry
                    else:
                        raise RuntimeError(payload)  # let your existing except-block log it normally

                    # Generate next seed for next retry (deterministically derived from current seed)
                    current_seed = _generate_next_seed(current_seed)
                    retries_generation -= 1
                if not config.ONLY_UPDATE_SCENARIO_TENSORS:
                    print(f"Found 0 or 1 corridors for ego vehicles {one_corridor}")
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
            one_corridor = []
            try:
                current_seed = config.RANDOM_SEED
                n_corridors = 0
                while n_corridors <= 1 and retries_generation >= 0:
                    highD_scenario_path = f"{scenario_folder}/{scenario_name}"
                    print("\n=====On-the-Fly Driving Corridor Extraction=====")
                    print(
                        f"\t {i}/{len(highD_scenario_names)} Scenario: {scenario_name}. Try {max_retries-retries_generation} of {max_retries}"
                    )

                    status, payload = run_scenario_with_hard_timeout(
                        highD_scenario_path, current_seed, config.SCENARIO_TIMEOUT_SECONDS
                    )
                    if status == "ok":
                        if config.ONLY_UPDATE_SCENARIO_TENSORS:
                            print(
                                "In mode to only save tensors, no reach analysis was done and no connected components were created"
                            )
                            results = payload
                            for r in results:
                                if r[1] == 9999 and r[2] == 9999:
                                    print(f"Updated Scenario Encoder Input tensors for scenario {r[0]}")
                        else:
                            results = payload  # list of (ego_id, n_corridors, traj_len)
                            for r in results:
                                i += 1
                                writer.add_scalar("Corridors", r[1], i)
                                writer.add_scalar("Szenario_Length", r[2], i)
                                if r[1] > 1:
                                    print(
                                        f"Found {r[1]} driving corridors for ego {r[0]} with trajectory length {r[2]}"
                                    )
                                    writer.add_scalar("Valid_Corridors", r[1], i)
                                else:
                                    one_corridor.append(r[0])
                        for ego_id, ego_corridors, _ in results:
                            if ego_corridors is None:
                                error_log.append(f"**{scenario_name}** (ego {ego_id}): failed")
                    elif status == "timeout":
                        print(
                            f"\t Scenario {scenario_name} exceeded {config.SCENARIO_TIMEOUT_SECONDS}s — killed, skipping."
                        )
                        error_log.append(f"**{scenario_name}**: TIMEOUT after {config.SCENARIO_TIMEOUT_SECONDS}s")
                        break  # give up on this scenario, don't retry
                    else:
                        raise RuntimeError(payload)  # let your existing except-block log it normally

                    # Generate next seed for next retry (deterministically derived from current seed)
                    current_seed = _generate_next_seed(current_seed)
                    retries_generation -= 1

                if not config.ONLY_UPDATE_SCENARIO_TENSORS:
                    print(f"Found 0 or 1 corridors for ego vehicles {one_corridor}")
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


def _noop():
    pass


def main() -> None:
    # Ensure deterministic behavior from the start
    _set_deterministic_seeds()
    ctx = mp.get_context("forkserver")
    p = ctx.Process(target=_noop)
    p.start()
    p.join()  # forces forkserver spawn + preload to happen right here, once
    identify_driving_corridors()


if __name__ == "__main__":
    main()
