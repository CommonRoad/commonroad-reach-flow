"""
Maximum Entropy Deep Inverse Reinforcement Learning (MaxEnt Deep IRL) implementation.
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Since then modified by Joakim Vik Haukedal

Based on the paper:
 - M. Wulfmeier, P. Ondruska, et I. Posner, "Maximum Entropy Deep Inverse Reinforcement Learning". arXiv, 11 mars 2016. doi: 10.48550/arXiv.1507.04888.
"""

import statistics
import time
from ast import literal_eval

import torch
import torch.nn.functional as F

from irl.environmets.cr_mdp import ReachGraphMDP
from irl.environmets.geometry_utils import _build_goal_polygon, _component_bbox
from irl.expections import ScenarioValidationError
from irl.transformer_net import TransformerRewardNetwork
from irl.utils import config
from irl.utils.normalization import VEL_SCALE_LON
from irl.value_iteration import deterministic_value_iteration


def _uses_history_augmented_mdp(env) -> bool:
    return hasattr(env, "get_augmented_successor") and hasattr(env, "get_base_state")


def _is_history_param(name: str) -> bool:
    return "history" in name or "pos_embedding" in name


def _road_network_tensors(env, device="cpu"):
    base_env = env
    while hasattr(base_env, "base_mdp"):
        base_env = base_env.base_mdp

    # Skip if scenario and history encoding is disabled
    if not getattr(config, "USE_SCENARIO_AND_HISTORY_ENCODING", True):
        return None

    road_network = getattr(base_env, "road_network", None)
    if road_network is None:
        return None

    # get position scale for normalizing the road network tensor
    pos_scale = getattr(base_env, "pos_scale", 1.0)

    return {
        "coordinates": (road_network["coordinates"] / pos_scale).unsqueeze(0).to(device),  # scaled normalized
        "markings": road_network["markings"].unsqueeze(0).to(device),  # one-hot
    }


def _fix_trajectory_length(trajectories, lengths, t_fixed=config.OTL):
    """
    Cut to t_fixed steps or zero-pad at the end.
    :param trajectories: (on, T, D)
    :param lengths: (on,) number of valid steps
    :return: (on, t_fixed, D), (on,) with lengths clamped to t_fixed
    """
    t = trajectories.shape[1]
    if t >= t_fixed:
        trajectories = trajectories[:, :t_fixed]
    else:
        trajectories = F.pad(trajectories, (0, 0, 0, t_fixed - t))  # pad the time dim
    return trajectories, lengths.clamp(max=t_fixed)


def _neighbors_tensors(env, device="cpu"):
    base_env = env
    while hasattr(base_env, "base_mdp"):
        base_env = base_env.base_mdp

    # Skip if scenario and history encoding is disabled
    if not getattr(config, "USE_SCENARIO_AND_HISTORY_ENCODING", True):
        return None

    neighbors = getattr(base_env, "nearest_obstacles", None)
    if neighbors is None:
        return None

    # get position scale of the road network - to normalize the neighbor obstacles on the normalized scale
    pos_scale = getattr(base_env, "pos_scale", 1.0)

    initial_states = neighbors["initial_states"].clone()
    initial_states[..., 1:3] /= pos_scale
    initial_states[..., 3] /= VEL_SCALE_LON  # velocity of initial states is the x velocity (longitudinal)

    trajectories = neighbors["trajectories"].clone()
    trajectories[..., 1:3] /= pos_scale
    trajectories[..., 3] /= VEL_SCALE_LON  # velocity of initial states is the x velocity (longitudinal)

    trajectories, trajectory_lengths = _fix_trajectory_length(trajectories, neighbors["trajectory_lengths"])

    return {
        "types": neighbors["types"].unsqueeze(0).to(device),  # one-hot
        "shapes": (neighbors["shapes"] / pos_scale).unsqueeze(0).to(device),  # [width, length] / pos_scale
        "initial_states": initial_states.unsqueeze(0).to(device),  # initial states normalized
        "trajectories": trajectories.unsqueeze(0).to(device),  # (1, on, 13, 5)
        "trajectory_lengths": neighbors["trajectory_lengths"].unsqueeze(0).to(device),  # count
        "valid": neighbors["valid"].unsqueeze(0).to(device),  # bool
    }


def _planning_problem_tensors(env, device="cpu"):
    base_env = env
    while hasattr(base_env, "base_mdp"):
        base_env = base_env.base_mdp

    # Skip if scenario and history encoding is disabled
    if not getattr(config, "USE_SCENARIO_AND_HISTORY_ENCODING", True):
        return None

    pp = getattr(base_env, "planning_problem", None)
    if pp is None:
        return None

    # get position scale of the road network - to normalize the planning problem initial and goal states on the normalized scale
    pos_scale = getattr(base_env, "pos_scale", 1.0)

    # initial_state saved as [time_step, x, y, velocity, acceleration, orientation, yaw_rate]
    initial_state = pp["initial_state"].clone()
    initial_state[..., 1:3] /= pos_scale
    initial_state[..., 3] /= VEL_SCALE_LON  # velocity of initial states is the x velocity (longitudinal)

    return {
        "initial_state": initial_state.unsqueeze(0).to(
            device
        ),  # [time_step, x, y, velocity, acceleration, orientation, yaw_rate]
        "goal_position": (pp["goal_position"] / pos_scale).unsqueeze(0).to(device),
        "reference_path": (pp["reference_path"] / pos_scale).unsqueeze(0).to(device),
        "reference_path_mask": pp["reference_path_mask"].unsqueeze(0).to(device),
    }


class MaximumEntropyDeepIRL:
    def __init__(
        self,
        env: ReachGraphMDP,
        trajectories,
        reward_net: torch.nn.Module,
        optimizer: torch.optim.Optimizer,
        scheduler: torch.optim.lr_scheduler,
        iterations: int,
        current_epoch: int,
        gamma: float,
        device="cpu",
        verbose: bool = config.verbose,
        prev_estimated_V=None,
        norm_momentum: float = 0.05,  # EMA update rate for running mean/std
        norm_k: float = 3.0,  # clamp range in std-devs either side of mean
        grad_clip_norm: float = 1.0,
    ):
        """
        Initialize the Maximum Entropy Deep Inverse Reinforcement Learning (MaxEnt Deep IRL) algorithm.

        :param env: The environment as a subclass of BaseMDP. #changed due to annoying function not implemented warnings
        :param trajectories: The trajectories of the expert of shape (n_trajectories, variable number of step, 2) where
            the last dimension is the state-action pair.
        :param reward_net: The reward network as a torch.nn.Module that return a tensor of shape (n_states,).
        :param optimizer: The optimizer to use for training the reward network.
        :param scheduler: The learning rate scheduler
        :param iterations: The number of iterations to train the reward network on a certain scenario, usually is equal to the number of trajectories.
        :param gamma: The discount factor gamma in [0, 1].
        :param device: The device to use.
        :param verbose: Whether to display the training progress.
        :param prev_estimated_V: Previously estimated Value function of the previous MEDIRL model, used to initialize the Value Interation in order to speed up training. ((source: Levine, S., Popovic, Z., & Koltun, V. (2010). Feature Construction for Inverse Reinforcement Learning. Advances in Neural Information Processing Systems, 23. https://proceedings.neurips.cc/paper/2010/hash/a8f15eda80c50adb0e71943adc8015cf-Abstract.html))
        :param norm_momentum: EMA update rate in [0, 1] for the running mean/std used to normalize rewards before value iteration; low values (e.g. 0.01-0.05) smooth out iteration-to-iteration reward scale drift, values near 1.0 approach plain per-iteration min-max normalization.
        :param norm_k: Half-width, in running standard deviations, of the clamp window [running_mean - norm_k*running_std, running_mean + norm_k*running_std] applied to rewards before rescaling to [0, 1] for value iteration; smaller values clamp outliers more aggressively, larger values widen the window.
        """
        self.prev_estimated_V = prev_estimated_V
        self.env = env
        self.trajectories = trajectories
        if reward_net is None:
            reward_net = torch.nn.Sequential(
                torch.nn.Linear(self.env.n_features, 8),
                torch.nn.ReLU(),
                torch.nn.Linear(8, 16),
                torch.nn.ReLU(),
                torch.nn.Linear(16, 1),
                # torch.nn.Tanh()
            )
        self.reward_net = reward_net
        self.optimizer = optimizer
        self.scheduler = scheduler
        self.iterations = iterations
        self.current_epoch = current_epoch
        self.gamma = gamma
        self.device = device
        self.verbose = verbose

        self._road_network = _road_network_tensors(self.env, device=self.device)
        self._obstacles = _neighbors_tensors(self.env, device=self.device)
        self._planning_problem = _planning_problem_tensors(self.env, device=self.device)

        self.grad_clip_norm = grad_clip_norm

        self.norm_momentum = norm_momentum
        self.norm_k = norm_k
        self.running_mean = None  # initialized on first iteration
        self.running_std = None

    def _resolve_state_index(self, state: int) -> int:
        if _uses_history_augmented_mdp(self.env):
            return self.env.get_base_state(state)
        return state

    def _score_successor_actions(self, state: int) -> tuple[list[float], bool]:
        rewards_at_step = []
        terminal_state = True
        base_state = self._resolve_state_index(state)

        n_successors = len(literal_eval(self.env.connCompGraph_as_dataframe.iloc[base_state]["Successor"]))
        if n_successors > self.env.n_actions:
            raise ScenarioValidationError(
                f"State {state} in {self.env.parquet_file} has {n_successors} successors, "
                f"exceeding env n_actions={self.env.n_actions}"
            )

        for action_index, successor in enumerate(
            literal_eval(self.env.connCompGraph_as_dataframe.iloc[base_state]["Successor"])
        ):
            if _uses_history_augmented_mdp(self.env):
                try:
                    feature_index = self.env.get_augmented_successor(state, action_index)
                except Exception as e:
                    raise RuntimeError(
                        f"Found error during augmented state handling in scenario {self.env.parquet_file}: {e}"
                    )
            else:
                feature_index = self.env.connCompGraph_as_dataframe.index[
                    self.env.connCompGraph_as_dataframe["ConnComp_id"] == successor
                ][0]

            features_at_step = self.env.feature_matrix[feature_index]
            rewards_at_step.append(
                self.reward_net(
                    features_at_step.unsqueeze(0),
                    road_network=self._road_network,
                    obstacles=self._obstacles,
                    planning_problem=self._planning_problem,
                )
                .flatten()
                .detach()
                .numpy()[0]
            )
            terminal_state = False

        return rewards_at_step, terminal_state

    def state_action_frequency(self):
        """
        Compute the state-action frequency from the given trajectory as shown in the section 3.1. Training Procedure of (Wulfmeir & al, 2016).
        """

        state_action_counts = torch.zeros(self.env.n_states, self.env.n_actions)
        for trajectory in self.trajectories:
            # trajectory is (T, 2)
            traj_tensor = torch.as_tensor(trajectory, device=self.device)
            states = traj_tensor[:, 0].long()
            actions = traj_tensor[:, 1].long()
            state_action_counts.index_put_((states, actions), torch.tensor(1.0, device=self.device), accumulate=True)

        state_action_freq = state_action_counts.float() / len(self.trajectories)

        return state_action_freq

    def approximate_value_iteration(self, reward, epsilon=1e-5, max_iteration=1000):
        """
        Approximate the value iteration with soft-max value iteration as shown in the algorithm 2 of (Wulfmeir & al, 2016).

        :param reward: A tensor of shape (n_states,) representing the reward of the MDP.
        :param epsilon: A small threshold epsilon > 0 determining the accuracy of the estimation.
        :param max_iteration: The maximum number of iterations to perform.

        :return: The policy of shape (n_states, n_actions) and the value function of shape (n_states,).
        """
        # warm initialization in order to speed up convergence (source: Levine, S., Popovic, Z., & Koltun, V. (2010). Feature Construction for Inverse Reinforcement Learning. Advances in Neural Information Processing Systems, 23. https://proceedings.neurips.cc/paper/2010/hash/a8f15eda80c50adb0e71943adc8015cf-Abstract.html)
        V = (
            self.prev_estimated_V.clone()
            if self.prev_estimated_V is not None
            else torch.full((self.env.n_states,), -1e6)
        )

        # Pre-reshape reward for broadcasting: (n_states, 1)
        reward_vec = reward.view(-1, 1)

        taken_iterations = max_iteration

        for iteration in range(max_iteration):
            Vt = V.clone()
            Vt[-1] = 0  # terminal state

            # Vectorized Q calculation:
            # self.env.transition_probabilities: (S_next, S, A)
            # Vt: (S_next,)
            # We want Q(s, a) = R(s) + gamma * sum_{s'} P(s'|s,a) * V(s')
            # Using torch.tensordot or einstein summation (einsum) is much faster:

            # Sum over the first dimension (s') of transition_probabilities
            expectation_ai = torch.einsum("isa,i->sa", self.env.transition_probabilities, Vt)
            Q = reward_vec + self.gamma * expectation_ai

            V = torch.logsumexp(Q, dim=1)  # soft-max over actions

            if torch.max(torch.abs(V - Vt)) < epsilon:
                taken_iterations = iteration
                break

        value_difference = torch.max(torch.abs(V - Vt))
        policy = torch.exp(Q - V.reshape(-1, 1))

        return policy, V, taken_iterations, value_difference

    def propagate_policy(self, policy, epsilon=1e-6, max_iteration=1000):
        """
        Propagate the policy through the environment dynamics as shown in the algorithm 3 of (Wulfmeir & al, 2016).

        :param policy: The policy of shape (n_states, n_actions).
        :param epsilon: The early stopping threshold.
        :param max_iteration: The maximum number of iteration for the policy propagation

        :return: The expected states visitation frequency of shape (n_states,) according to the given policy
        """
        state_visitation_frequency = torch.zeros((len(self.trajectories[0]), self.env.n_states))

        initial_state_distribution = torch.zeros(self.env.n_states)
        for traj in self.trajectories:
            initial_state_distribution[int(traj[0][0])] += 1.0
        state_visitation_frequency[0] = initial_state_distribution / len(self.trajectories)

        for t in range(1, len(self.trajectories[0])):
            # Vectorized version of: sum(sum(P * policy * svf_prev, dim=1), dim=1)
            # P: (S_next, S, A), policy: (S, A), svf_prev: (S,)
            state_visitation_frequency[t] = torch.einsum(
                "isa,sa,s->i", self.env.transition_probabilities, policy, state_visitation_frequency[t - 1]
            )

        return state_visitation_frequency.sum(dim=0)

    def train(self):
        """
        Train the reward network using the Maximum Entropy Deep Inverse Reinforcement Learning (MaxEnt Deep IRL) algorithm
        as shown in the algorithm 1 of (Wulfmeir & al, 2016).

        :return: The reward of shape (n_states,), & adictionary of metrics accumulated during training
        """
        optimal_value_function, _, _ = deterministic_value_iteration(
            self.env.transition_probabilities, self.env.reward, self.gamma, epsilon=1e-5
        )

        # Visitation and expert visitation Freqs?
        state_action_freq = self.state_action_frequency()
        feature_expectation = state_action_freq.sum(dim=1)

        features = self.env.feature_matrix

        expected_value_differences = []
        losses = []
        policies = []
        rewards = []
        grad_norms = []
        grad_norms_clipped = []
        history_grad_norms = []
        history_grad_norms_clipped = []
        backbone_grad_norms = []
        backbone_grad_norms_clipped = []
        loss_gradient_norms = []
        weight_update_norms = []
        if self.verbose:
            print("\tTraining IRL Reward Network")
            print("\tScenario iteration: ", end="")
        for iteration in range(self.iterations):
            if self.verbose:
                print(f"{iteration + 1}/{self.iterations}", end=", ")

            reward_estimation = self.reward_net(
                features,
                road_network=self._road_network,
                obstacles=self._obstacles,
                planning_problem=self._planning_problem,
            ).flatten()

            # we have a problem in the reward estimation, as we might have a inf value or NaN
            if not torch.isfinite(reward_estimation).all():
                bad = (~torch.isfinite(reward_estimation)).sum().item()
                raise RuntimeError(
                    f"[iter={iteration}] reward_net produced {bad}/{reward_estimation.numel()} "
                    "non-finite outputs — check `features` for this scenario (likely a 0/0 or inf "
                    f"from a degenerate road geometry) - scenario {self.env.parquet_file}"
                )

            # --- Running statistics: this part should stay detached, it's just bookkeeping ---
            with torch.no_grad():
                batch_mean = reward_estimation.mean()
                # if state space is size 1 after masking/filtering, .std() will produce NaN, therefore we need to check the number of elements in the tensor before computing std
                if reward_estimation.numel() > 1:
                    batch_std = reward_estimation.std(unbiased=False)
                else:
                    batch_std = torch.tensor(0.0)

                batch_stats_valid = torch.isfinite(batch_mean) and torch.isfinite(batch_std)

                if self.running_mean is None:
                    if not batch_stats_valid:
                        raise RuntimeError(
                            f"First-iteration batch stats are NaN/Inf (mean={batch_mean}, std={batch_std}); "
                            "cannot initialize running stats. Check reward_estimation/features for this scenario."
                        )
                    # first iteration: initialize directly from the batch
                    self.running_mean = batch_mean.clone()
                    self.running_std = batch_std.clone()
                elif batch_stats_valid:
                    self.running_mean = (1 - self.norm_momentum) * self.running_mean + self.norm_momentum * batch_mean
                    self.running_std = (1 - self.norm_momentum) * self.running_std + self.norm_momentum * batch_std
                else:
                    # Skip the update this iteration; keep last known-good running stats.
                    print(
                        f"[iter={iteration}] Skipping running-stat update due to invalid values in batch mean and std: batch_mean={batch_mean}, batch_std={batch_std}"
                    )

                # avoid divide-by-zero if the network collapses to a near-constant output
                safe_std = torch.clamp(self.running_std, min=1e-4)
                # lower/upper are constants w.r.t. reward_estimation -- detach explicitly so
                # autograd never tries to backprop into the running-mean/std EMA itself.
                lower = (self.running_mean - self.norm_k * safe_std).detach()
                upper = (self.running_mean + self.norm_k * safe_std).detach()

            # --- Clamp + rescale: NOT under no_grad.
            # torch.clamp's gradient is 1 inside [lower, upper] and 0 outside it, and the
            # division below contributes the missing 1/(upper-lower) scale factor.
            # Both are now applied automatically and correctly by autograd.
            clamped = torch.clamp(reward_estimation, min=lower, max=upper)
            reward_for_vi = (clamped - lower) / (upper - lower)

            # Value iteration is iterative/non-differentiable -- detach only here, right
            # before it's consumed by the non-autograd VI routine.
            policy, learned_value_function, taken_iterations, final_epsilon_diff = self.approximate_value_iteration(
                reward_for_vi.detach()
            )
            if config.USE_WARM_V_INITIALIZATION:
                self.prev_estimated_V = learned_value_function
            state_visitation_frequency = self.propagate_policy(policy)

            expected_value_difference = torch.abs(optimal_value_function - learned_value_function)

            loss = -torch.sum(torch.log(policy + 1e-6) * state_action_freq, dim=0)
            loss_gradient = feature_expectation - state_visitation_frequency

            # --- NaN/Inf detector: insert here ---
            for name, t in [
                ("features", features),
                ("state_action_freq", state_action_freq),
                ("reward_estimation", reward_estimation),
                ("policy", policy),
                ("state_visitation_frequency", state_visitation_frequency),
                ("loss_gradient", loss_gradient),
                ("running_std", self.running_std),
            ]:
                if torch.isnan(t).any() or torch.isinf(t).any():
                    print(f"[iter={iteration}] NaN/Inf first appears in: {name} for {self.env.parquet_file}")
            # --- end detector ---

            params_before = {name: param.data.clone() for name, param in self.reward_net.named_parameters()}

            def _grad_norm(named_params, predicate):
                return sum(p.grad.norm().item() for n, p in named_params if p.grad is not None and predicate(n))

            self.optimizer.zero_grad()
            # CHANGED: backward through reward_for_vi (which is still connected to
            # reward_estimation via the clamp+rescale graph), not through reward_estimation
            # directly. This lets autograd chain the correct local gradient of the
            # clamp/rescale before it reaches the network's parameters.
            reward_for_vi.backward(-loss_gradient)

            named = list(self.reward_net.named_parameters())
            grad_norms.append(_grad_norm(named, lambda n: True))
            history_grad_norms.append(_grad_norm(named, _is_history_param))
            backbone_grad_norms.append(_grad_norm(named, lambda n: not _is_history_param(n)))

            loss_gradient_norms.append(loss_gradient.norm().item())
            torch.nn.utils.clip_grad_norm_(self.reward_net.parameters(), max_norm=self.grad_clip_norm)

            grad_norms_clipped.append(_grad_norm(named, lambda n: True))
            history_grad_norms_clipped.append(_grad_norm(named, _is_history_param))
            backbone_grad_norms_clipped.append(_grad_norm(named, lambda n: not _is_history_param(n)))

            # Check BEFORE clipping/stepping — clip_grad_norm_ won't rescue you from NaN
            total_norm = torch.nn.utils.clip_grad_norm_(self.reward_net.parameters(), max_norm=self.grad_clip_norm)
            if torch.isnan(total_norm) or torch.isinf(total_norm):
                print(
                    f"[iter={iteration}] NaN/Inf grad norm for {self.env.parquet_file} — skipping optimizer.step() to protect weights"
                )
            else:
                self.optimizer.step()

            if self.scheduler:
                self.scheduler.step()
            weight_update_norms.append(
                sum(
                    (param.data - params_before[name]).norm().item()
                    for name, param in self.reward_net.named_parameters()
                )
            )

            # Logging data in lists
            expected_value_differences.append(expected_value_difference.detach().numpy())
            losses.append(loss.detach().numpy())
            policies.append(policy.detach().numpy())
            rewards.append(reward_estimation.detach().numpy())

        metrics = {
            "expected_value_differences": expected_value_differences,
            "losses": losses,
            "rewards": rewards,
            "policies": policies,
            "taken_iterations": taken_iterations,
            "epsilon_difference_vi": final_epsilon_diff,
            "grad_norms": grad_norms,
            "history_grad_norms": history_grad_norms,
            "backbone_grad_norms": backbone_grad_norms,
            "grad_norms_clipped": grad_norms_clipped,
            "history_grad_norms_clipped": history_grad_norms_clipped,
            "backbone_grad_norms_clipped": backbone_grad_norms_clipped,
            "loss_gradient_norms": loss_gradient_norms,
            "weight_update_norms": weight_update_norms,
            # "value_functions": learned_value_function,
        }

        reward = self.reward_net(
            features,
            road_network=self._road_network,
            obstacles=self._obstacles,
            planning_problem=self._planning_problem,
        ).flatten()  # Final reward prediction

        return reward, metrics, learned_value_function

    def do_single_inference(self):
        """
        This method is a simpler version of the validate method, but includes more verbose information.
        make a single pass of the environment, using the IRL agent to predict cost, and a simple greedy algorithm deciding which action to take
        Currently a purely print method, nothing is returned.
        Not used for the IRL training loop, but included as it provides a nice presentation of training behaviour
        :return:
        """
        seed = config.SEED
        self.env.action_space.seed(seed)
        self.env.observation_space.seed(seed)
        state, _ = self.env.reset(seed=seed)

        trajectory = []
        trajectory_full_info = []
        while True:
            try:
                costs_at_step, terminal_state = self._score_successor_actions(state)
            except ScenarioValidationError as e:
                print(f"Skipping scenario during validation: {e}")
                return None  # sentinel: scenario could not be scored, exclude from stats

            # Check if terminal state (no successors)
            if terminal_state:
                base_state = self._resolve_state_index(state)
                trajectory_full_info.append(
                    f"C{self.env.connCompGraph_as_dataframe.iloc[base_state]['ConnComp_id']} (Terminal)"
                )
                break

            action = costs_at_step.index(max(costs_at_step))  # greedy take the action with the lowest cost
            # the order of successors in this method, is the same as in the environment -> order of action is equal

            if self.verbose:
                base_state = self._resolve_state_index(state)
                print(
                    f"Successors of {state}, C{self.env.connCompGraph_as_dataframe.iloc[base_state]['ConnComp_id']} \n\tCost: {costs_at_step}"
                )

            trajectory.append((state, action))  # Which action was taken when leaving the state

            next_state, reward, terminated, truncated, info = self.env.step(action)

            trajectory_full_info.append(  # What was the cost of entering the new state
                f"C{self.env.connCompGraph_as_dataframe.iloc[self._resolve_state_index(next_state)]['ConnComp_id']}, Cost {max(costs_at_step):.{config.precision}f}, Reward {reward} ->"
            )

            state = next_state
        if self.verbose:
            print(f"State action pairs: {trajectory}")

        print(f"Single inference trajectory:\n\t{trajectory_full_info}")

    @staticmethod
    def time_stats(times):
        if not times:
            return {"mean": 0.0, "median": 0.0, "count": 0}
        return {
            "mean": statistics.mean(times),
            "median": statistics.median(times),
            "count": len(times),
        }

    @staticmethod
    def scenario_score(result):
        if result is None:
            return None

        if result["goal_reached"]:
            distance_score = 1.0  # full credit, reached the goal at all

            if result.get("agent_was_first_to_reach", False):
                first_reach_score = 1.0  # no earlier-ordered component also overlaps the goal
            else:
                first_reach_score = 0.5  # reached, but some other component got there earlier
        elif result.get("goal_in_graph", False):
            # goal was reachable somewhere in the graph but the agent missed it entirely
            distance_score = 0.0
            first_reach_score = 0.0
        else:
            # goal not represented in this graph at all -> partial credit by proximity
            distance_score = result["distance_ratio"]  # in [0, 1], 1 = as close as the best component
            first_reach_score = 0.0

        return {
            "strict_score": result["strict_success"],
            "distance_score": distance_score,
            "first_reach_score": first_reach_score,
        }

    def validate(self):
        """
        Single greedy rollout through the environment, scored two ways:
          - strict: did the agent stay on the expert's exact path the whole time
          - lenient: did the agent's component ever enter the goal region,
                     and if not, how close did it get relative to the best possible component
                     todo: adjust docstring
        :return: dict of metrics, or None if the scenario couldn't be scored
        """
        seed = config.SEED
        self.env.action_space.seed(seed)
        self.env.observation_space.seed(seed)
        state, _ = self.env.reset(seed=seed)

        base_env = self.env
        while hasattr(base_env, "base_mdp"):
            base_env = base_env.base_mdp
        df = base_env.connCompGraph_as_dataframe
        planning_problem = getattr(base_env, "planning_problem", None)
        goal_polygon = _build_goal_polygon(planning_problem) if planning_problem is not None else None

        strict_success = 1
        goal_reach_step = None
        step_idx = 0
        visited_states = []
        step_times = []

        total_steps = 0
        correct_steps = 0
        branch_points = 0
        correct_branch_points = 0

        while True:
            visited_states.append(state)
            tic_step = time.perf_counter()
            try:
                rewards_at_step, terminal_state = self._score_successor_actions(state)
            except ScenarioValidationError as e:
                print(f"Skipping scenario during validation: {e}")
                return None

            # --- lenient check on the state we're currently in ---
            if goal_polygon is not None and goal_reach_step is None:
                idx = self._resolve_state_index(state)
                if _component_bbox(df.iloc[idx]).intersects(goal_polygon):
                    goal_reach_step = step_idx

            if terminal_state:
                break

            is_branch_point = len(rewards_at_step) > 1

            action = rewards_at_step.index(max(rewards_at_step))
            next_state, reward, terminated, truncated, info = self.env.step(action)
            step_times.append(time.perf_counter() - tic_step)
            visited_states.append(next_state)

            # --- strict check ---
            is_on_expert_trajectory = df.iloc[self._resolve_state_index(next_state)]["Expert_trajectory"]
            if strict_success and not is_on_expert_trajectory:
                strict_success = 0

            # --- per-step / per-branch bookkeeping ---
            total_steps += 1
            if is_on_expert_trajectory:
                correct_steps += 1
            if is_branch_point:
                branch_points += 1
                if is_on_expert_trajectory:
                    correct_branch_points += 1

            state = next_state
            step_idx += 1

            if terminated or truncated:
                if goal_polygon is not None and goal_reach_step is None:
                    idx = self._resolve_state_index(state)
                    if _component_bbox(df.iloc[idx]).intersects(goal_polygon):
                        goal_reach_step = step_idx
                break

        result = {
            "strict_success": strict_success,
            "step_accuracy": correct_steps / total_steps if total_steps else None,
            "branch_point_accuracy": correct_branch_points / branch_points if branch_points else None,
            "branch_points_total": branch_points,
            "branch_points_correct": correct_branch_points,
            "visited_indices": [self._resolve_state_index(s) for s in visited_states],
            "step_times": step_times,
        }

        if goal_polygon is not None:
            visited_indices = result["visited_indices"]
            result.update(self.env.goal_reach_diagnostics(df, goal_polygon, visited_indices))

            if not result["goal_reached"] and not result.get("goal_in_graph", True):
                result.update(self.env.goal_unreached_diagnostics(df, goal_polygon, visited_indices))

        return result

    def save_network_checkpoint(self, epoch, savepath=None) -> str:
        """
        Saves the current state of the IRL agent for continued training later
        :param epoch: The current epoch
        :type epoch: int
        :param savepath: The file path where the checkpoint should be saved. If not provided, default path values
                         will be used.
        :type savepath: str
        :return: The path where the checkpoint was saved
        :rtype: str
        """
        if savepath is None:
            if config.USE_TRANSFORMER:
                savepath = f"../../{config.folder_path_net}{config.EXPERIMENT_NUMBER}_{config.time_at_computation}_IRLagent_epoch{epoch}_transformer-{config.SEED}_HISTORY_{config.USE_HISTORY_AUGMENTED_MDP}_DEPTH_{config.HISTORY_AUGMENTED_DEPTH}.pth"  # .pth is pytorch convention, is a pickle file

                torch.save(
                    {
                        "model_state_dict": self.reward_net.state_dict(),
                        "optimizer_state_dict": self.optimizer.state_dict(),
                        "epoch": epoch,
                        "n_features": self.reward_net.n_features,
                        # 'loss': loss, # TODO figure out if loss should be available in this function
                        "d_model": self.reward_net.d_model,
                        "n_heads": self.reward_net.n_heads,
                        "n_layers": self.reward_net.n_layers,
                        "d_feedforward": self.reward_net.d_feedforward,
                        "dropout": self.reward_net.dropout,
                        "use_positional_encoding": self.reward_net.use_positional_encoding,
                        "coord_dim": self.reward_net.coord_dim,
                        "marking_dim": self.reward_net.marking_dim,
                        "obstacle_type_dim": self.reward_net.obstacle_type_dim,
                        "obstacle_shape_dim": self.reward_net.obstacle_shape_dim,
                        "obstacle_state_dim": self.reward_net.obstacle_state_dim,
                        "planning_problem_initial_state_dim": self.reward_net.planning_problem_initial_state_dim,
                    },
                    savepath,
                )
            else:
                savepath = f"{config.folder_path_net}{config.time_at_computation}_IRLagent_epoch{epoch}_FCN-{config.SEED}_HISTORY_{config.USE_HISTORY_AUGMENTED_MDP}_DEPTH_{config.HISTORY_AUGMENTED_DEPTH}.pth"  # .pth is pytorch convention, is a pickle file
                torch.save(
                    {
                        "model_state_dict": self.reward_net.state_dict(),
                        "optimizer_state_dict": self.optimizer.state_dict(),
                        "epoch": epoch,
                        # 'loss': loss, # TODO figure out if loss should be available in this function
                    },
                    savepath,
                )
        print(f"Checkpoint NN saved to {savepath}, at epoch: {epoch}")
        return savepath


def load_network_checkpoint(model_path=None):
    """
    Loads the IRL agent from a checkpoint file. The agent should then be able to continue training
    Currently optimizer and reward net parameters are hardcoded
    :param model_path: The path to the checkpoint file. If not specified, no loading possible
    :type model_path: str
    :return: A tuple containing the loaded model, the optimizer, and the last saved epoch.
    :rtype: Tuple[torch.nn.Module, torch.optim.Optimizer, int]
    """
    assert model_path is not None, "Checkpoint path not specified"

    checkpoint = torch.load(model_path, weights_only=False)
    print(f"Checkpoint loaded from {model_path}.\n\tKeys: {checkpoint.keys()}")

    if config.USE_TRANSFORMER:
        print("Loading Transformer Reward Network")

        # Read architecture from checkpoint — avoids silent mismatches
        # if hyperparameters were changed since the checkpoint was saved.
        num_features = checkpoint.get("n_features", config.N_FEATURES)
        dim_model = checkpoint.get("d_model", 64)
        num_heads = checkpoint.get("n_heads", 4)
        num_layers = checkpoint.get("n_layers", 2)
        dim_feedforward = checkpoint.get("d_feedforward", 128)
        dropout = checkpoint.get("dropout", 0.1)
        use_pos_enc = checkpoint.get("use_positional_encoding", False)
        coord_dim = checkpoint.get("coord_dim", None)
        marking_dim = checkpoint.get("marking_dim", None)
        obstacle_type_dim = checkpoint.get("obstacle_type_dim", None)
        obstacle_shape_dim = checkpoint.get("obstacle_shape_dim", checkpoint.get("obstacle_shape_points", None))
        obstacle_state_dim = checkpoint.get("obstacle_state_dim", None)
        planning_problem_initial_state_dim = checkpoint.get("planning_problem_initial_state_dim", None)

        # n_features in the checkpoint was saved before the 3D refactor and
        # may encode the old flat size (n_base * (1 + depth)).  Normalise it.
        n_base = config.N_FEATURES  # e.g. 8
        if num_features > n_base:
            # old flat checkpoint: strip the history dimension back out
            print(
                f"  Checkpoint n_features={num_features} looks like a flat (pre-3D) value. "
                f"Normalising to n_base_features={n_base}."
            )
            num_features = n_base

        model = TransformerRewardNetwork(
            num_features=num_features,
            dim_model=dim_model,
            num_heads=num_heads,
            num_layers=num_layers,
            dim_feedforward=dim_feedforward,
            dropout=dropout,
            use_positional_encoding=use_pos_enc,
            coord_dim=coord_dim,
            marking_dim=marking_dim,
            obstacle_type_dim=obstacle_type_dim,
            obstacle_shape_dim=obstacle_shape_dim,
            obstacle_state_dim=obstacle_state_dim,
            planning_problem_initial_state_dim=planning_problem_initial_state_dim,
        )

        try:
            model.load_state_dict(checkpoint["model_state_dict"])
        except Exception as e:
            print(f"Error loading model state dict: {e}")

        optimizer = torch.optim.Adam(model.parameters(), lr=1e-3)

    else:
        print("Loading Fully Connected Reward Network")
        model = torch.nn.Sequential()  # placeholder; state dict restores the layers
        checkpoint = torch.load(model_path, weights_only=False)
        model.load_state_dict(checkpoint["model_state_dict"])
        optimizer = torch.optim.Adagrad(model.parameters(), lr=0.05)

    optimizer.load_state_dict(checkpoint["optimizer_state_dict"])
    epoch = checkpoint["epoch"]
    print(f"  epoch={epoch}")
    return model, optimizer, epoch
