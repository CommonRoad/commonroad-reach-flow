"""
Maximum Entropy Deep Inverse Reinforcement Learning (MaxEnt Deep IRL) implementation.
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Since then modifed by Joakim Vik Haukedal

Based on the paper:
 - M. Wulfmeier, P. Ondruska, et I. Posner, "Maximum Entropy Deep Inverse Reinforcement Learning". arXiv, 11 mars 2016. doi: 10.48550/arXiv.1507.04888.
"""

from ast import literal_eval

import matplotlib.pyplot as plt
import torch
from torch.utils.tensorboard import SummaryWriter

# from IRL.IRL_main import create_writer
from IRL.environmets.cr_mdp import ReachGraphMDP
from IRL.maxent_deep_irl.value_iteration import deterministic_value_iteration
from utils import config


class MaximumEntropyDeepIRL:
    def __init__(
        self,
        env: ReachGraphMDP,
        trajectories,
        reward_net: torch.nn.Module,
        optimizer: torch.optim.Optimizer,
        iterations: int,
        current_epoch: int,
        gamma: float,
        device="cpu",
        verbose: bool = config.verbose,
        writer=None,
    ):
        """
        Initialize the Maximum Entropy Deep Inverse Reinforcement Learning (MaxEnt Deep IRL) algorithm.

        :param env: The environment as a subclass of BaseMDP. #changed due to annoying function not implemented warnings
        :param trajectories: The trajectories of the expert of shape (n_trajectories, variable number of step, 2) where
            the last dimension is the state-action pair.
        :param reward_net: The reward network as a torch.nn.Module that return a tensor of shape (n_states,).
        :param optimizer: The optimizer to use for training the reward network.
        :param iterations: The number of iterations to train the reward network on a certain scenario, usually is equal to the number of trajectories.
        :param gamma: The discount factor gamma in [0, 1].
        :param device: The device to use.
        :param verbose: Whether to display the training progress.
        """
        self.env = env
        self.trajectories = trajectories
        if reward_net is None:
            self.reward_net = torch.nn.Sequential(
                torch.nn.Linear(self.env.n_features, 8),
                torch.nn.ReLU(),
                torch.nn.Linear(8, 16),
                torch.nn.ReLU(),
                torch.nn.Linear(16, 1),
                # torch.nn.Tanh()
            )
        self.reward_net = reward_net
        self.optimizer = optimizer
        self.iterations = iterations
        self.current_epoch = current_epoch
        self.gamma = gamma
        self.device = device
        self.verbose = verbose

        if writer is None:
            self.writer = SummaryWriter(f"{config.LOGDIR}IRL_agent/")
        else:
            self.writer = writer

    def state_action_frequency(self):
        """
        Compute the state-action frequency from the given trajectory as shown in the section 3.1. Training Procedure of (Wulfmeir & al, 2016).
        """

        state_action_counts = torch.zeros(self.env.n_states, self.env.n_actions)
        for trajectory in self.trajectories:
            for state, action in trajectory:
                state_action_counts[state, action] += 1

        state_action_freq = state_action_counts.float() / len(self.trajectories)

        return state_action_freq

    def approximate_value_iteration(self, reward, epsilon=1e-5, max_iteration=1000):
        """
        Approximate the value iteration with soft-max value iteration as shown in the algorithm 2 of (Wulfmeir & al, 2016).
        TODO: implement action masking

        :param reward: A tensor of shape (n_states,) representing the reward of the MDP.
        :param epsilon: A small threshold epsilon > 0 determining the accuracy of the estimation.
        :param max_iteration: The maximum number of iterations to perform.

        :return: The policy of shape (n_states, n_actions) and the value function of shape (n_states,).
        """
        V = torch.full((self.env.n_states,), -1e6)

        for iteration in range(max_iteration):
            Vt = V.clone()
            Vt[-1] = 0  # terminal state

            Q = torch.zeros((self.env.n_states, self.env.n_actions))
            for s in range(self.env.n_states):
                for a in range(self.env.n_actions):
                    Q[s, a] = reward[s] + self.gamma * torch.sum(self.env.transition_probabilities[:, s, a] * Vt)

            V = torch.logsumexp(Q, dim=1)  # soft-max over actions

            if torch.max(torch.abs(V - Vt)) < epsilon:
                break

        policy = torch.exp(Q - V.reshape(-1, 1))

        return policy, V

    def propagate_policy(self, policy, epsilon=1e-6, max_iteration=1000):
        """
        Propagate the policy through the environment dynamics as shown in the algorithm 3 of (Wulfmeier & al, 2016).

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
            state_visitation_frequency[t] = torch.sum(
                torch.sum(
                    self.env.transition_probabilities * policy * state_visitation_frequency[t - 1].reshape(-1, 1), dim=1
                ),
                dim=1,
            )
        return state_visitation_frequency.sum(dim=0)

    def train(self):
        """
        Train the reward network using the Maximum Entropy Deep Inverse Reinforcement Learning (MaxEnt Deep IRL) algorithm
        as shown in the algorithm 1 of (Wulfmeier & al, 2016).

        :return: The reward of shape (n_states,)  (a dictionary of metrics accumulated during the training is available in comments).
        """
        optimal_value_function, _, _ = deterministic_value_iteration(
            self.env.transition_probabilities, self.env.reward, self.gamma, epsilon=1e-5
        )

        # Visitation and expert visitation Freqs?
        state_action_freq = self.state_action_frequency()
        feature_expectation = state_action_freq.sum(dim=1)

        features = self.env.feature_matrix

        # expected_value_differences = []
        # losses = []
        # policies = []
        # rewards = []
        # learned_value_function = None
        if self.verbose:
            print("\tTraining IRL Reward Network")
        print("\tIteration: ", end="")
        for iteration in range(self.iterations):  # possible: disable=not self.verbose
            print(f"{iteration + 1}/{self.iterations}", end=", ")
            reward_estimation = self.reward_net(features).flatten()

            policy, learned_value_function = self.approximate_value_iteration(reward_estimation.detach())
            state_visitation_frequency = self.propagate_policy(policy)

            expected_value_difference = torch.abs(optimal_value_function - learned_value_function)

            loss = -torch.sum(torch.log(policy + 1e-6) * state_action_freq, dim=0)
            loss_gradient = feature_expectation - state_visitation_frequency

            self.optimizer.zero_grad()
            reward_estimation.backward(-loss_gradient)
            self.optimizer.step()

            # Tensorboard logging
            if 0:  # TODO fix, does not log correctly after having epochs in IRL_main
                self.log_training_metrics(iteration, expected_value_difference, loss, policy, reward_estimation)

            # Logging data in lists
        #     expected_value_differences.append(expected_value_difference.detach().numpy())
        #     losses.append(loss.detach().numpy())
        #     policies.append(policy.detach().numpy())
        #     rewards.append(reward_estimation.detach().numpy())
        #
        # metrics = {
        #     "expected_value_differences": expected_value_differences,
        #     "value_functions": learned_value_function,
        #     "losses": losses,
        #     "policies": policies,
        #     "rewards": rewards,
        # }

        # if config.SAVE_NETWORK: TODO: move to irl_main
        #     assert iteration == self.iterations - 1  # since iterations in range(self.iterations)
        #     self.save_network_checkpoint(iteration)

        reward = self.reward_net(features).flatten()  # Final reward prediction

        self.writer.flush()  # Ensure pending events has been written to disk
        # return reward, metrics
        return reward

    def do_single_inference(self):
        """
        This method is a simpler version of the validate method, but includes more verbose information.
        make a single pass of the environment, using the IRL agent to predict cost, and a simple greedy algorithm deciding which action to take
        Currently apurely print method, nothing is returned
        :return:
        """
        seed = config.SEED
        self.env.action_space.seed(seed)
        self.env.observation_space.seed(seed)
        state, _ = self.env.reset(seed=seed)

        trajectory = []
        trajectory_full_info = []
        while True:
            costs_at_step = []
            for successor in literal_eval(self.env.reachgraph_as_dataframe.iloc[state]["Successor"]):
                successor_state = self.env.reachgraph_as_dataframe.index[
                    self.env.reachgraph_as_dataframe["ConnComp_id"] == successor
                ]

                features_at_step = self.env.feature_matrix[successor_state]
                costs_at_step.append(
                    self.reward_net(features_at_step).flatten().detach().numpy()[0]
                )  # Convert Tensor to float

            # Check if terminal state (no successors)
            if not costs_at_step:
                # Terminal state reached - add final state info without cost
                trajectory_full_info.append(
                    f"C{self.env.reachgraph_as_dataframe.iloc[state]['ConnComp_id']} (Terminal)"
                )
                break

            action = costs_at_step.index(max(costs_at_step))  # greedy take the action with the lowest cost
            # the order of successors in this method, is the same as in the environment -> order of action is equal

            if self.verbose:
                print(
                    f"Successors of {state}, C{self.env.reachgraph_as_dataframe.iloc[state]['ConnComp_id']} \n\tCost: {costs_at_step}"
                )

            trajectory.append((state, action))  # Which action was taken when leaving the state

            next_state, reward, terminated, truncated, info = self.env.step(action)

            trajectory_full_info.append(  # What was the cost of entering the new state
                f"C{self.env.reachgraph_as_dataframe.iloc[next_state]['ConnComp_id']}, Cost {max(costs_at_step):.{config.precision}f}, Reward {reward} ->"
            )

            state = next_state
        if self.verbose:
            print(f"State action pairs: {trajectory}")

        print(f"Single inference trajectory:\n\t{trajectory_full_info}")

    def validate(self):
        """
        make a single pass of the environment, using the IRL reward network to predict cost,
            and a simple greedy algorithm deciding which action to take
        Checks if the reward network is able to identify the expert trajectories
        :return:  0 if the agent does not follow the expert trajectory, 1 if it does
        """
        # - Set Seed -
        seed = config.SEED
        self.env.action_space.seed(seed)
        self.env.observation_space.seed(seed)

        state, _ = self.env.reset(seed=seed)
        while True:
            rewards_at_step = []
            terminal_state = True

            # - Iterate over all successors of the current state -
            for successor in literal_eval(self.env.reachgraph_as_dataframe.iloc[state]["Successor"]):
                successor_state = self.env.reachgraph_as_dataframe.index[
                    self.env.reachgraph_as_dataframe["ConnComp_id"] == successor
                ]

                features_at_step = self.env.feature_matrix[successor_state]
                rewards_at_step.append(
                    self.reward_net(features_at_step).flatten().detach().numpy()[0]
                )  # Convert Tensor to float
                terminal_state = False  # If successors found, then not in a terminal state

            if terminal_state:
                return 1

            action = rewards_at_step.index(max(rewards_at_step))  # greedy take the action with the highest reward
            # the order of successors in this method, is the same as in the environment -> order of actions are equal

            next_state, reward, terminated, truncated, info = self.env.step(action)

            is_on_expert_trajectory = self.env.reachgraph_as_dataframe.iloc[next_state]["Expert_trajectory"]  # 0 or 1
            if not is_on_expert_trajectory:
                # The following state is not an expert trajectory, so we can stop the validation
                return 0

            # - Go to the next state -
            state = next_state

    def log_training_metrics(
        self, iteration, expected_value_difference, loss, policy, reward_estimation, log_histograms=True
    ):
        """
        Logging relevant tensorboard metrics during training.
        :param iteration:
        :param expected_value_difference:
        :param loss:
        :param policy:
        :param reward_estimation:
        :param log_histograms:
        :return:
        """
        # Expected Value Difference
        ## Log mean and std for overview and per-state values
        self.writer.add_scalar(
            "Metrics/ExpectedValueDiff_mean", expected_value_difference.mean(), iteration * self.current_epoch
        )
        self.writer.add_scalar("Metrics/ExpectedValueDiff_std", expected_value_difference.std(), iteration)
        expected_value_difference_dict = {
            f"state_{i}": expected_value_difference[i] for i in range(len(expected_value_difference))
        }
        self.writer.add_scalars("Metrics/ExpectedValueDiff", expected_value_difference_dict, iteration)

        # Loss
        ## Log loss per action in one plot, and mean loss
        loss_dict = {f"action_{i}": loss[i] for i in range(len(loss))}
        self.writer.add_scalars("Loss", loss_dict, iteration)
        self.writer.add_scalar("Loss/mean", loss.mean(), iteration)

        # Reward mean, std, and per state values
        self.writer.add_scalar("Reward/mean", reward_estimation.mean(), iteration)
        self.writer.add_scalar("Reward/std", reward_estimation.std(), iteration)
        reward_estimation_dict = {f"state_{i}": reward_estimation[i] for i in range(len(reward_estimation))}
        self.writer.add_scalars("Reward", reward_estimation_dict, iteration)

        # Policy entropy (useful metric for exploration)
        policy_probs = torch.softmax(policy, dim=-1)
        entropy = -(policy_probs * torch.log(policy_probs + 1e-10)).sum(dim=-1).mean()
        self.writer.add_scalar("Policy/entropy", entropy, iteration)

        # TODO integrate into IRL_main to only log at certain iterations, not every scenario
        add_more_plots = False
        if add_more_plots:
            # Final Reward compared to true reward
            if iteration == self.iterations - 1:  # only log for the final iteration per scenario
                num_states = self.env.n_states
                fig, axes = plt.subplots(1, 2)

                im0 = axes[0].imshow(
                    self.env.reward.reshape(num_states, 1), cmap="hot", interpolation="nearest", aspect="auto"
                )
                axes[0].set_title("Real rewards")
                axes[0].set_xticks([])
                axes[0].set_yticks(range(num_states))
                axes[0].set_ylabel("State")

                im1 = axes[1].imshow(
                    reward_estimation.detach().reshape(num_states, 1),
                    cmap="hot",
                    interpolation="nearest",
                    aspect="auto",
                )
                axes[1].set_title("Estimated rewards")
                axes[1].set_xticks([])
                axes[1].set_yticks(range(num_states))
                axes[1].yaxis.tick_right()
                fig.colorbar(im0, ax=axes[0], shrink=1, location="bottom", pad=0.05)
                fig.colorbar(im1, ax=axes[1], shrink=1, location="bottom", pad=0.05)
                plt.tight_layout()

                self.writer.add_figure("Visualizations/reward_comparison", fig)
                plt.close(fig)

            # 3. HISTOGRAM LOGGING - Very expensive, do sparingly
            if log_histograms and iteration % 10 == 0:  # Only every 10 iterations
                # Network parameters and gradients
                for name, param in self.reward_net.named_parameters():
                    self.writer.add_histogram(f"Parameters/{name}", param, iteration)
                    if param.grad is not None:
                        self.writer.add_histogram(f"Gradients/{name}", param.grad, iteration)

    def save_network_checkpoint(self, epoch, savepath=None):
        """
        Saves the current state of the IRL agent for continued training later
        :param epoch: The current epoch
        :type epoch: int
        :param savepath: The file path where the checkpoint should be saved. If not provided, default path values
                         will be used.
        :type savepath: str
        :return: None
        """
        if savepath is None:
            if config.USE_TRANSFORMER:
                savepath = f"{config.folder_path_net}{config.time_at_computation}_IRLagent_epoch{epoch}_transformer.pth"  # .pth is pytorch convention, is a pickle file
                torch.save(
                    {
                        "model_state_dict": self.reward_net.state_dict(),
                        "optimizer_state_dict": self.optimizer.state_dict(),
                        "epoch": epoch,
                        # 'loss': loss, # TODO figure out if loss should be available in this function
                        "n_features": self.reward_net.n_features,
                        "d_model": self.reward_net.d_model,
                        "n_heads": self.reward_net.n_heads,
                        "n_layers": self.reward_net.n_layers,
                        "d_feedforward": self.reward_net.d_feedforward,
                        "dropout": self.reward_net.dropout,
                        "use_positional_encoding": self.reward_net.use_positional_encoding,
                    },
                    savepath,
                )
            else:
                savepath = f"{config.folder_path_net}{config.time_at_computation}_IRLagent_epoch{epoch}_FCN.pth"  # .pth is pytorch convention, is a pickle file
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
        return None

    def load_network_checkpoint(self, savepath=None):
        """
        Loads the IRL agent from a checkpoint file. The agent should then be able to continue training
        NB: model.eval currently set
        :param savepath: The path to the checkpoint file. If not specified, a default path will be constructed.
        :type savepath: str
        :return: A tuple containing the loaded model, the optimizer, and the last saved epoch.
        :rtype: Tuple[torch.nn.Module, torch.optim.Optimizer, int]
        """
        if savepath is None:
            savepath = f"{config.folder_path_net}{config.time_at_computation}_rewardnet.pth"
        model = torch.nn.Module
        optimizer = torch.optim.Optimizer

        checkpoint = torch.load(savepath, weights_only=True)
        model.load_state_dict(checkpoint["model_state_dict"])
        optimizer.load_state_dict(checkpoint["optimizer_state_dict"])
        epoch = checkpoint["epoch"]
        # loss = checkpoint['loss'] # TODO

        model.eval()  # alternatively "model.train()" is also available for further training TODO maybe not set here
        return model, optimizer, epoch
