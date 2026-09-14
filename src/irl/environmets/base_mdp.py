"""
A simple Markov Decision Process (MDP) environment. Used as the base for the cr_mdp environment used in learning
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
"""

import abc

import torch

import irl.utils.config as config
from irl.environmets.geometry_utils import _build_goal_polygon, _component_bbox
from irl.expections import ScenarioValidationError


class BaseMDP(abc.ABC):
    _n_states: int
    _n_actions: int
    reward: torch.Tensor
    _transition_probabilities: torch.Tensor
    initial_state_distribution: torch.distributions.Categorical

    def __init__(self):
        assert self.reward.shape == (self.n_states,), f"Reward shape must be (n_states,) but got {self.reward.shape}"
        assert (
            self.transition_probabilities.shape == (self.n_states, self.n_states, self.n_actions)
        ), f"Transition probabilities P(s' | s, a) shape must be (n_states: {self.n_states}, n_states: {self.n_states}, n_actions: {self.n_actions}) but got {self.transition_probabilities.shape}. (successor | state, action)"

    @property
    @abc.abstractmethod
    def n_states(self) -> int:
        raise NotImplementedError

    @property
    @abc.abstractmethod
    def n_actions(self) -> int:
        raise NotImplementedError

    @property
    @abc.abstractmethod
    def n_features(self) -> int:
        raise NotImplementedError

    @property
    @abc.abstractmethod
    def reward(self) -> torch.Tensor:
        raise NotImplementedError

    @property
    @abc.abstractmethod
    def transition_probabilities(self) -> torch.Tensor:
        raise NotImplementedError

    @property
    @abc.abstractmethod
    def feature_matrix(self) -> torch.Tensor:
        raise NotImplementedError

    def validate_goal_reach(self):
        """
        Lenient metric: does the agent's greedy rollout ever enter the goal region,
        regardless of whether it followed the expert's exact path?
        Falls back to distance-based diagnostics if the goal is never reached.
        """
        base_env = self.env
        while hasattr(base_env, "base_mdp"):
            base_env = base_env.base_mdp

        df = base_env.connCompGraph_as_dataframe
        planning_problem = getattr(base_env, "planning_problem", None)
        if planning_problem is None:
            return {"status": "no_planning_problem"}

        goal_polygon = _build_goal_polygon(planning_problem)

        seed = config.SEED
        self.env.action_space.seed(seed)
        self.env.observation_space.seed(seed)
        state, _ = self.env.reset(seed=seed)

        visited_states = [state]
        while True:
            try:
                rewards_at_step, terminal_state = self._score_successor_actions(state)
            except ScenarioValidationError as e:
                print(f"Skipping scenario during validation: {e}")
                return {"status": "unscoreable"}
            if terminal_state:
                break
            action = rewards_at_step.index(max(rewards_at_step))
            next_state, reward, terminated, truncated, info = self.env.step(action)
            visited_states.append(next_state)
            state = next_state
            if terminated or truncated:
                break

        # 1. Did the agent's rollout ever enter the goal region?
        reach_step = None
        for step_idx, s in enumerate(visited_states):
            idx = self._resolve_state_index(s)
            if _component_bbox(df.iloc[idx]).intersects(goal_polygon):
                reach_step = step_idx
                break

        if reach_step is not None:
            return {
                "status": "reached",
                "reach_step": reach_step,
                "reached_on_first_state": reach_step == 0,
            }

        # 2. Sanity check: does ANY component in the whole graph overlap the goal?
        any_component_reaches = False
        for idx in range(len(df)):
            if _component_bbox(df.iloc[idx]).intersects(goal_polygon):
                any_component_reaches = True
                break

        if any_component_reaches:
            # Goal is reachable in principle, agent just didn't get there.
            return {"status": "not_reached_but_reachable"}

        # 3. Goal doesn't overlap any component at all (data/geometry mismatch) ->
        #    fall back to a distance-based partial-credit metric.
        agent_last_idx = self._resolve_state_index(visited_states[-1])
        agent_dist = _component_bbox(df.iloc[agent_last_idx]).distance(goal_polygon)

        closest_idx, closest_dist = None, float("inf")
        for idx in range(len(df)):
            d = _component_bbox(df.iloc[idx]).distance(goal_polygon)
            if d < closest_dist:
                closest_dist, closest_idx = d, idx

        return {
            "status": "goal_unreachable_in_graph",
            "agent_is_closest": closest_idx == agent_last_idx,
            "agent_distance": agent_dist,
            "closest_distance": closest_dist,
            "closest_component_idx": closest_idx,
        }

    @staticmethod
    def goal_reach_diagnostics(df, goal_polygon, visited_state_indices, tol=1e-6):
        goal_overlapping_indices = [
            idx for idx in range(len(df)) if _component_bbox(df.iloc[idx]).intersects(goal_polygon)
        ]

        if not goal_overlapping_indices:
            return {
                "goal_in_graph": False,
                "goal_reached": False,
                "agent_was_first_to_reach": False,
                "earlier_component_reached_goal": False,
            }

        earliest_goal_timestamp = min(df.iloc[idx]["Timestep"] for idx in goal_overlapping_indices)

        agent_goal_indices = [idx for idx in visited_state_indices if idx in goal_overlapping_indices]
        agent_reached_goal = len(agent_goal_indices) > 0

        if agent_reached_goal:
            agent_first_goal_index = min(agent_goal_indices, key=lambda idx: df.iloc[idx]["Timestep"])
            agent_first_goal_timestamp = df.iloc[agent_first_goal_index]["Timestep"]
            # compare TIMES, not component identity - ties at the same timestamp both count as "first"
            agent_was_first = abs(agent_first_goal_timestamp - earliest_goal_timestamp) <= tol
        else:
            agent_first_goal_index = None
            agent_first_goal_timestamp = None
            agent_was_first = False

        return {
            "goal_in_graph": True,
            "goal_reached": agent_reached_goal,
            "agent_goal_component_idx": agent_first_goal_index,
            "agent_goal_timestamp": agent_first_goal_timestamp,
            "earliest_goal_timestamp": earliest_goal_timestamp,
            "agent_was_first_to_reach": agent_was_first,
            "earlier_component_reached_goal": agent_reached_goal and not agent_was_first,
        }

    @staticmethod
    def goal_unreached_diagnostics(df, goal_polygon, visited_state_indices):
        """
        :param visited_state_indices: df row indices of ALL states visited by the agent, in order
        """
        # Closest the agent ever got, across its whole visited trajectory - not just the final state
        agent_dist, agent_closest_idx = float("inf"), None
        for idx in visited_state_indices:
            d = _component_bbox(df.iloc[idx]).distance(goal_polygon)
            if d < agent_dist:
                agent_dist, agent_closest_idx = d, idx

        # Closest any component in the whole graph could theoretically get
        closest_idx, closest_dist = None, float("inf")
        for idx in range(len(df)):
            d = _component_bbox(df.iloc[idx]).distance(goal_polygon)
            if d < closest_dist:
                closest_dist, closest_idx = d, idx

        return {
            "goal_in_graph": closest_dist == 0.0,
            "agent_distance_to_goal": agent_dist,
            "agent_closest_component_idx": agent_closest_idx,
            "closest_possible_distance": closest_dist,
            "agent_is_closest_component": closest_idx == agent_closest_idx,
            "distance_ratio": (closest_dist / agent_dist) if agent_dist > 0 else 1.0,
        }
