"""
This Enviroment script is for handling the adaption of CR reachgraphs into Gymnasioun envs
    https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9
Expanded from maxent_deep_irl.environments.toy_mdp.py
by: Joakim Vik Haukedal
"""

import typing
from ast import literal_eval

import gymnasium
import numpy as np
import pandas as pd
import pygame
import torch

from IRL.environmets.base_mdp import BaseMDP
from utils import config


class ReachGraphMDP(gymnasium.Env, BaseMDP):
    """
    This class is a gym environment, which handles the environment interactions of an agent
    """

    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 200}

    def __init__(
        self,
        initial_state_distribution: typing.Union[int, torch.Tensor] = None,
        render_mode=None,
        csv_filepath=None,
    ):
        if csv_filepath is None:
            csv_filename = "2025.11.07:17:07:57_ConnCompGraph.csv"
            self.reachgraph_as_dataframe = pd.read_csv(f"../.{config.folder_path_DF_csv}{csv_filename}")
        else:
            self.reachgraph_as_dataframe = pd.read_csv(csv_filepath)

        if initial_state_distribution is None:  # TODO: infer initial state distribution from pd.Dataframe?
            self._initial_state_distribution = torch.distributions.Categorical(
                torch.ones(self.n_states) / self.n_states
            )
        elif isinstance(initial_state_distribution, int):  # A certain state is selected as the initial state
            # The initial reachgraph state has index 0 in the csv, only problematic if multiple initial states are possible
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
        return len(self.reachgraph_as_dataframe["ConnComp_id"].unique())

    @property
    def n_actions(self) -> int:
        return 6  # Currently a random number (probably larger than needed) combined with simple action masking

    @property
    def n_features(self) -> int:
        """
        Here the Columns in self.reachgraph_as_dataframe which contain the features is defined
        The feature columns to use can be changed by modifying the list self.training_features
        To enable iterating over multiple scenarios, the number of features has been set to 8 in config.py
            Edit config.py if these features change. oft_extraction.py also needs to be changed manually
        """
        self.training_features = [
            "p_lon_max_bb",
            "p_lon_min_bb",
            "p_lat_max_bb",
            "p_lat_min_bb",
            "v_lon_max_bb",
            "v_lon_min_bb",
            "v_lat_max_bb",
            "v_lat_min_bb",
        ]
        return len(self.training_features)

    @property
    def reward(self) -> torch.Tensor:
        """
        Sets the reward to "1" if a state is part of the Expert trajectory otherwise "-1"
        :return: Tensor with reward per state
        """
        reward_vector = []
        for state in self.reachgraph_as_dataframe["ConnComp_id"]:
            if self.reachgraph_as_dataframe.loc[
                self.reachgraph_as_dataframe["ConnComp_id"] == state, "Expert_trajectory"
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
        if len(literal_eval(self.reachgraph_as_dataframe.iloc[self.current_state]["Successor"])) < 1:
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
        # NB: this is only called when generating demonstrations
        :param action:
        :param deterministic:
        :return:
        """
        if self.render_mode == "human":
            self._render_frame(action)

        self.number_of_steps += 1

        if validate_action and self.action_mask[self.current_state, action] == 0:
            import warnings

            warnings.warn(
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

        if self.render_mode == "human":
            self._render_frame()

        return observation, reward, terminated, truncated, info

    def render(self):
        if self.render_mode == "rgb_array":
            self._render_frame()

    def _render_frame(self, action=None):
        # NB: unsused, might not work anymore
        if self.window is None:
            pygame.init()
            pygame.display.init()
            self.window = pygame.display.set_mode((self.window_size, self.window_size // 2))

        if self.clock is None:
            self.clock = pygame.time.Clock()

        canvas = pygame.Surface((self.window_size, self.window_size // 2))
        canvas.fill((255, 255, 255))
        square_size = self.window_size // 2

        # Draw the intended action
        if action is not None:
            target_state = torch.argmax(self.transition_probabilities[:, self.current_state, action]).item()
            pygame.draw.rect(
                canvas, (255, 0, 0), (target_state * square_size, 0, square_size, square_size), 8, border_radius=1
            )

        # Draw state text overlay
        font = pygame.font.Font(None, 36)
        for state in range(self.n_states):
            text = font.render(f"State {state}", True, (0, 0, 0))
            canvas.blit(text, (state * square_size, 0))

        # Draw the grid line
        for i in range(1, self.n_states):
            pygame.draw.line(canvas, (0, 0, 0), (i * square_size, 0), (i * square_size, self.window_size), 2)

        # Draw the agent
        pygame.draw.circle(
            canvas,
            (0, 0, 255),
            (self.current_state * square_size + square_size // 2, square_size // 2),
            square_size // 3,
        )

        if self.render_mode == "human":
            self.window.blit(canvas, canvas.get_rect())
            pygame.event.pump()
            pygame.display.update()

            self.clock.tick(self.metadata["render_fps"])
        else:
            return pygame.surfarray.array3d(canvas).transpose(1, 0, 2)

    def close(self):
        if self.window is not None:
            pygame.display.quit()
            pygame.quit()
            self.window = None
            self.clock = None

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
            state_id = self.reachgraph_as_dataframe.iloc[state_index]["ConnComp_id"]

            successors = literal_eval(self.reachgraph_as_dataframe.iloc[state_index]["Successor"])

            if len(successors) == 0:
                # Self-loop on action 0
                transition_matrix[state_index, state_index, 0] = 1.0
                action_masks[state_index, 0] = 1
                continue

            # Map successors to actions
            n_valid = min(len(successors), self.n_actions)
            prob = 1.0 / n_valid

            for action_index, successor in enumerate(successors[: self.n_actions]):
                successor_index = self.reachgraph_as_dataframe.index[
                    self.reachgraph_as_dataframe["ConnComp_id"] == successor
                ][0]

                if self.verbose:
                    print(
                        f"\tsuccessor: {successor} idx: {successor_index}, State: {state_id} idx: {state_index}, Action: {action_index}"
                    )
                transition_matrix[successor_index, state_index, action_index] = prob  # P(s' | s, a)
                action_masks[state_index, action_index] = 1
        self.action_mask = action_masks

        return torch.tensor(transition_matrix)

    def _build_feature_matrix(self):
        """
        Build a feature matrix of size n_features x n_states
        :return: torch tensor of the feature matrix (n_features x n_states)
        """
        if self.verbose:
            print("=====Building Feature Matrix=====")
        feature_matrix = np.zeros((self.n_states, self.n_features), dtype=np.float32)
        for state in range(self.n_states):
            for feature_idx in range(self.n_features):
                feature_matrix[state][feature_idx] = self.reachgraph_as_dataframe.iloc[state][
                    self.training_features[feature_idx]
                ]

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
