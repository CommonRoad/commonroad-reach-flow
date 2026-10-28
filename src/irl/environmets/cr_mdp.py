"""
A Environment script for handling the adaption of CR ConnCompGraphs into Gymnasium envs
    https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9
Expanded from maxent_deep_irl.environments.toy_mdp.py
by: Joakim Vik Haukedal
"""

import typing
from ast import literal_eval
from pathlib import Path

import gymnasium
import numpy as np
import pandas as pd
import torch

from irl.environmets.base_mdp import BaseMDP
from irl.utils import config
from irl.utils.normalization import VEL_SCALE_LAT, VEL_SCALE_LON, compute_pos_scale


class ReachGraphMDP(gymnasium.Env, BaseMDP):
    """
    This class is a gym environment, which handles the environment interactions of an agent
    """

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 200}
    _action_mask_violation_scenarios: set[str] = set()
    road_network = None  # Class variable to store the road network
    nearest_obstacles = None  # Class variable to store the nearest obstacle tensor
    planning_problem = None  # Class variable to store the planning problem tensor

    @classmethod
    def clear_action_mask_violations(cls) -> None:
        cls._action_mask_violation_scenarios.clear()

    @classmethod
    def get_action_mask_violation_scenarios(cls) -> list[str]:
        return sorted(cls._action_mask_violation_scenarios)

    @classmethod
    def format_action_mask_violations_report(cls) -> str:
        scenarios = cls.get_action_mask_violation_scenarios()
        if not scenarios:
            return "No action mask violations detected."

        lines = [f"{len(scenarios)} scenario(s) with masked-action violations:", ""]
        lines.extend(f"- {Path(scenario).name}" for scenario in scenarios)
        return "\n".join(lines)

    @classmethod
    def _record_action_mask_violation(cls, scenario: str) -> None:
        cls._action_mask_violation_scenarios.add(scenario)

    def __init__(
        self,
        initial_state_distribution: typing.Union[int, torch.Tensor] = None,
        render_mode=None,
        parquet_filepath=None,
    ):
        if parquet_filepath is None:
            comp_graph_filename = "2025.11.07:17:07:57_ConnCompGraph.parquet"
            self.parquet_file = comp_graph_filename
            comp_graph_path = Path(f"../.{config.folder_path_DF}{comp_graph_filename}")
        else:
            self.parquet_file = parquet_filepath
            comp_graph_path = Path(parquet_filepath)

        self.connCompGraph_as_dataframe = pd.read_parquet(comp_graph_path)

        road_network_path = comp_graph_path.with_name(
            comp_graph_path.name.replace("_ConnCompGraph.parquet", "_RoadNetwork.pt")
        )
        if road_network_path.exists():
            road_network = torch.load(road_network_path, weights_only=True)
            self.road_network = {
                "coordinates": road_network["coordinates"].to(torch.float32),
                "markings": road_network["markings"].to(torch.float32),
            }
            self.pos_scale = (
                compute_pos_scale(self.road_network["coordinates"]) if self.road_network is not None else 1.0
            )
            # do not normalize roadnetwork, obstacles and planning problem yet, only in MaximumEntropyDeepIRL
            #  so we have the raw data still in the env

        obstacles_path = comp_graph_path.with_name(
            comp_graph_path.name.replace("_ConnCompGraph.parquet", "_Obstacles.pt")
        )
        if obstacles_path.exists():
            nearest_obstacles = torch.load(obstacles_path, weights_only=True)

            k = 15  # load max 10 trajectories for each obstacle

            trajectories = nearest_obstacles["trajectories"].to(torch.float32)
            trajectory_lengths = nearest_obstacles["trajectory_lengths"].to(torch.int64)

            if k < trajectories.shape[1]:
                trajectories = trajectories[:, :k, :]
                trajectory_lengths = trajectory_lengths.clamp(max=k)

            self.nearest_obstacles = {
                "types": nearest_obstacles["types"].to(torch.float32),
                "shapes": nearest_obstacles["shapes"].to(torch.float32),
                "initial_states": nearest_obstacles["initial_states"].to(torch.float32),
                "trajectories": trajectories,
                "trajectory_lengths": trajectory_lengths,
                "distances": nearest_obstacles["distances"].to(torch.float32),
                "valid": nearest_obstacles["valid"].to(torch.bool),
            }
        else:
            self.nearest_obstacles = None

        planning_problem_path = comp_graph_path.with_name(
            comp_graph_path.name.replace("_ConnCompGraph.parquet", "_PlanningProblem.pt")
        )
        if planning_problem_path.exists():
            planning_problem_tensor = torch.load(planning_problem_path, weights_only=True)
            self.planning_problem = {
                "initial_state": planning_problem_tensor["initial_state"].to(torch.float32),
                "goal_position": planning_problem_tensor["goal_position"].to(torch.float32),
                "goal_extent": planning_problem_tensor["goal_extent"].to(torch.float32),
                "goal_shape_orientation": planning_problem_tensor["goal_shape_orientation"].to(torch.float32),
                "goal_orientation": planning_problem_tensor["goal_orientation"].to(torch.float32),
                "goal_orientation_present": planning_problem_tensor["goal_orientation_present"].to(torch.bool),
                "goal_time": planning_problem_tensor["goal_time"].to(torch.float32),
                "goal_velocity": planning_problem_tensor["goal_velocity"].to(torch.float32),
                "goal_velocity_present": planning_problem_tensor["goal_velocity_present"].to(torch.bool),
                "reference_path": planning_problem_tensor["reference_path"].to(torch.float32),
                "reference_path_mask": planning_problem_tensor["reference_path_mask"].to(torch.bool),
            }

        if initial_state_distribution is None:
            self._initial_state_distribution = torch.distributions.Categorical(
                torch.ones(self.n_states) / self.n_states
            )
        elif isinstance(initial_state_distribution, int):  # A certain state is selected as the initial state
            # The initial reachgraph state has index 0 in the parquet, only problematic if multiple initial states are possible
            self._initial_state_distribution = torch.distributions.Categorical(
                torch.eye(self.n_states)[initial_state_distribution]
            )
        else:
            self._initial_state_distribution = torch.distributions.Categorical(initial_state_distribution)

        self.current_state = None
        self.next_state = None

        self.verbose = config.verbose

        self.training_features = None

        # Initilize the action mask (Gets set when building transition probablilities
        self.action_mask = None

        # Build transition probablilities
        self._transition_probabilities = self.__build_transition_probabilities()

        # Gymnasium setup
        self.window_size = 512

        self.observation_space = gymnasium.spaces.Box(low=-10, high=100, dtype=np.float32)
        self.action_space = gymnasium.spaces.Discrete(
            self.n_actions
        )  # NB: passive action masking (impossible actions has a transition probability of 0)
        # "passive action masking" is not a technical term I invented it just now.

        self.truncation_limit = 30
        self.number_of_steps = 0

        if render_mode is None or render_mode in self.metadata["render_modes"]:
            self.render_mode = render_mode

        self.window = None
        self.clock = None

        super().__init__()
        if self.verbose:
            print(f"Created Evnironment with n_states: {self.n_states} n_actions: {self.n_actions}")

    @property
    def n_states(self) -> int:
        return len(self.connCompGraph_as_dataframe["ConnComp_id"].unique())

    @property
    def n_actions(self) -> int:
        return 6  # Currently a random number (probably larger than needed) combined with simple action masking

    @property
    def n_features(self) -> int:
        """
        Here the Columns in self. connCompGraph_as_dataframe which contain the input features is defined
        The feature columns to use can be changed by modifying the list self.training_features
        To enable iterating over multiple scenarios, the number of features has been set to 8 in config.py
            Edit config.py if these features change. oft_extraction.py also needs to be changed manually
        """
        self.training_features = [
            "p_lon_max_bb_cartesian",
            "p_lon_min_bb_cartesian",
            "p_lat_max_bb_cartesian",
            "p_lat_min_bb_cartesian",
            "v_lon_max_bb_cartesian",
            "v_lon_min_bb_cartesian",
            "v_lat_max_bb_cartesian",
            "v_lat_min_bb_cartesian",
        ]
        return len(self.training_features)

    @property
    def reward(self) -> torch.Tensor:
        """
        Sets the reward to "1" if a state is part of the Expert trajectory otherwise "-1"
        :return: Tensor with reward per state
        """
        reward_vector = []
        for state in self.connCompGraph_as_dataframe["ConnComp_id"]:
            if self.connCompGraph_as_dataframe.loc[
                self.connCompGraph_as_dataframe["ConnComp_id"] == state, "Expert_trajectory"
            ].item():
                reward_vector.append(1)
            else:
                reward_vector.append(-1)
        return torch.tensor(reward_vector)

    @property
    def transition_probabilities(self) -> torch.Tensor:
        return self._transition_probabilities

    @property
    def feature_matrix(self) -> torch.Tensor:
        return self._build_feature_matrix()

    @property
    def initial_state_distribution(self) -> torch.distributions.Categorical:
        return self._initial_state_distribution

    def _get_observation(self):
        return self.current_state

    def _get_reward(self, state):
        return self.reward[state]

    def _get_info(self):
        info = {
            "action_mask": self.action_mask.copy(),
            "action_mask_current": self.action_mask[self.current_state].copy,
        }
        return info

    def _is_terminated(self):
        """
        If in state with no successors, then terminate
        :return:
        """
        if len(literal_eval(self.connCompGraph_as_dataframe.iloc[self.current_state]["Successor"])) < 1:
            return True
        else:
            return False

    def _is_truncated(self):
        return self.number_of_steps >= self.truncation_limit

    def reset(self, seed=None, options=None):
        super().reset(seed=seed, options=options)

        self.number_of_steps = 0
        self.current_state = self.initial_state_distribution.sample().item()

        obersevation = self._get_observation()
        info = self._get_info()

        if self.render_mode == "human":
            self._render_frame()

        return obersevation, info

    def step(self, action, deterministic=True, validate_action=True):
        """
        NB: changed to deterministic for now, might be changed later for better training
        NB: this is only called when generating demonstrations
        :param action:
        :param deterministic:
        :return:
        """
        if self.render_mode == "human":
            self._render_frame(action)

        self.number_of_steps += 1

        if validate_action and self.action_mask[self.current_state, action] == 0:
            import warnings

            self._record_action_mask_violation(scenario=self.parquet_file)
            warnings.warn(
                f"Scenario {self.parquet_file}: "
                f"Action {action} is masked in state {self.current_state}. "
                f"This may indicate a problem with your expert demonstrations."
            )

        if deterministic:
            next_state = torch.argmax(self.transition_probabilities[:, self.current_state, action]).item()
        else:
            probability_distribution = torch.distributions.Categorical(
                self.transition_probabilities[:, self.current_state, action]
            )
            next_state = probability_distribution.sample().item()

        if self.verbose:
            print(f"P(s'={next_state} | s={self.current_state}, a={action}) -> s'={next_state}")

        self.current_state = next_state

        observation = self._get_observation()
        reward = self._get_reward(self.current_state)
        terminated = self._is_terminated()
        truncated = self._is_truncated()
        info = self._get_info()

        return observation, reward, terminated, truncated, info

    def __build_transition_probabilities(self):
        """
        Requires the columns "ConnComp_id", "Successor",
        :param step:
        :return: Transition probabilities P(s' | s, a),
                    action_masks: np.array of shape [n_states, n_actions]
                     action_masks[s, a] = 1 if action a is valid in state s
        """
        transition_matrix = np.zeros((self.n_states, self.n_states, self.n_actions), dtype=np.float32)
        action_masks = np.zeros((self.n_states, self.n_actions))

        if self.verbose:
            print("=====Creating Transition Matrix=====")

        for state_index in range(self.n_states):
            state_id = self.connCompGraph_as_dataframe.iloc[state_index]["ConnComp_id"]

            successors = literal_eval(self.connCompGraph_as_dataframe.iloc[state_index]["Successor"])

            if len(successors) == 0:
                # Self-loop on action 0
                transition_matrix[state_index, state_index, 0] = 1.0
                action_masks[state_index, 0] = 1
                continue

            # Map successors to actions
            # deterministic dynamics: each action leads to exactly one successor, so P(s' | s, a) = 1.0
            # (previously 1 / n_valid, which made P(. | s, a) sum to 1 / n_valid instead of 1)
            prob = 1.0

            for action_index, successor in enumerate(successors[: self.n_actions]):
                successor_index = self.connCompGraph_as_dataframe.index[
                    self.connCompGraph_as_dataframe["ConnComp_id"] == successor
                ][0]

                if self.verbose:
                    print(
                        f"\tsuccessor: {successor} idx: {successor_index}, State: {state_id} idx: {state_index}, Action: {action_index}"
                    )
                transition_matrix[successor_index, state_index, action_index] = prob  # P(s' | s, a)
                action_masks[state_index, action_index] = 1
        self.action_mask = action_masks

        return torch.tensor(transition_matrix)

    def _feature_scale_vector(self) -> np.ndarray:
        """Per-column normalization divisor, aligned with self.training_features order."""
        scale = np.ones(self.n_features, dtype=np.float32)
        pos_scale = getattr(self, "pos_scale", 1.0)
        for idx, name in enumerate(self.training_features):
            if name.startswith("p_lon") or name.startswith("p_lat"):
                scale[idx] = pos_scale
            elif name.startswith("v_lon"):
                scale[idx] = VEL_SCALE_LON
            elif name.startswith("v_lat"):
                scale[idx] = VEL_SCALE_LAT
        return scale

    def _build_feature_matrix(self):
        """
        Build a feature matrix of size n_features x n_states
        :return: torch tensor of the feature matrix (n_states x n_features)
        """
        if self.verbose:
            print("=====Building Feature Matrix=====")
        feature_matrix = np.zeros((self.n_states, self.n_features), dtype=np.float32)
        for state in range(self.n_states):
            for feature_idx in range(self.n_features):
                feature_matrix[state][feature_idx] = self.connCompGraph_as_dataframe.iloc[state][
                    self.training_features[feature_idx]
                ]

        feature_matrix /= self._feature_scale_vector()  # normalize position/velocity columns in place

        feature_matrix = torch.tensor(feature_matrix)

        if self.verbose:
            print(feature_matrix)

        return feature_matrix


if __name__ == "__main__":
    env = ReachGraphMDP(render_mode="human")
    env.reset()

    done = False
    while not done:
        action = env.action_space.sample()
        _, _, terminated, truncated, _ = env.step(action)

        done = terminated or truncated

        env.render()

    env.close()
