"""
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Then modified by Joakim Vik Haukedal
"""

import matplotlib.pyplot as plt
import numpy
import torch

from IRL.environmets.cr_mdp import ReachGraphMDP
from IRL.expert_trajectories import generate_demonstrations
from IRL.IRL_agent import MaximumEntropyDeepIRL
from IRL.maxent_deep_irl.value_iteration import ValueIterationAgent
from utils import config


def set_seed(seed):
    """
    Define the seed for reproducibility
    :param seed:
    """
    torch.manual_seed(seed)
    torch.backends.cudnn.deterministic = True
    torch.backends.cudnn.benchmark = False

    numpy.random.seed(seed)


def plot_value_function(value_function, prefix=""):
    """
    TODO currently still on gridworld, maybe see if it is worth it to update to current schema (CommonRoad)
    :param value_function:
    :param prefix:
    :return:
    """
    plt.figure()
    plt.imshow(value_function.reshape(24, 1), cmap="hot", interpolation="nearest")
    plt.title(f"{prefix}Value function")
    plt.xticks()
    plt.yticks()


def plot_policy(policy, prefix=""):
    """
    TODO update to CR schema, the reshaping should be variable not hardcoded like now
    :param policy:
    :param prefix:
    :return:
    """
    # action_symbols = ["→", "←", "↑", "↓", "x"]
    print("----- policy -----")
    print(policy)
    policy = policy.argmax(axis=1).reshape(24, 1)
    # print(policy)

    # fig, ax = plt.subplots(1, 1, figsize=(4, 4))
    # checkerboard_pattern = numpy.indices((GRID_SIZE, GRID_SIZE)).sum(axis=0) % 2
    # ax.imshow(checkerboard_pattern)
    #
    # ax.set_title(f"{prefix} - Policy")
    # ax.set_xticks(range(GRID_SIZE))
    # ax.set_yticks(range(GRID_SIZE))
    #
    # for i in range(GRID_SIZE):
    #     for j in range(GRID_SIZE):
    #         ax.text(i, j, action_symbols[policy[j, i]], color="black", ha="center", va="center")


def plot_reward(reward, mdp, prefix=""):
    """
    TODO update to CR schema, the reshaping should be variable not hardcoded like now
        figure out how to have it spread aover all actions
        make the two axes closer together
    :param reward:
    :param mdp:
    :param prefix:
    :return:
    """
    fig, axes = plt.subplots(1, 2)
    num_states = len(mdp.reachgraph_as_dataframe["ConnComp_id"].unique)

    axes[0].imshow(mdp.reward.reshape(24, 1), cmap="hot", interpolation="nearest")
    axes[0].set_title(f"{prefix}Real rewards")
    axes[0].set_xticks(range(num_states))
    axes[0].set_yticks(range(num_states))

    axes[1].imshow(reward.reshape(24, 1), cmap="hot", interpolation="nearest")
    axes[1].set_title(f"{prefix}Estimated rewards")
    axes[1].set_xticks(range(num_states))
    axes[1].set_yticks(range(num_states))


def plot_metrics(metrics, mdp, prefix=""):
    expected_value_differences = numpy.array(metrics["expected_value_differences"])
    losses = numpy.array(metrics["losses"])
    # policies = metrics["policies"]    to be fixed
    rewards = numpy.array(metrics["rewards"])
    # value_functions = metrics["value_functions"]  to be fixed

    plt.figure()
    plt.plot(expected_value_differences)
    plt.xlabel("Epoch")
    plt.ylabel("Expected value difference")
    plt.title(f"{prefix} - Expected value difference")

    plt.figure()
    plt.plot(losses)
    plt.xlabel("Epoch")
    plt.ylabel("Loss")
    plt.title(f"{prefix} - Loss")

    plt.figure()
    for state in range(mdp.n_states):
        plt.plot(rewards[:, state], label=f"State {state}")
    plt.xlabel("Epoch")
    plt.ylabel("Reward")
    plt.title(f"{prefix} - Reward")
    plt.legend()

    # plot_value_function(value_functions, prefix=prefix)  # TODO fix
    # plot_policy(policies[-1], prefix=prefix)  # TODO fix
    plot_reward(rewards[-1], mdp, prefix=prefix)

    plt.show()


def add_rewards_to_csv(mdp, rewards, filepath, csv_filename):
    ## Add rewards to dataframe, and save the dataframe
    mdp.reachgraph_as_dataframe["estimated_reward"] = rewards.detach().numpy()
    mdp.reachgraph_as_dataframe["true_reward"] = mdp.reward

    component_reward_dict = {}
    component_reward_dict_str = {}
    info_list = []
    for i in mdp.reachgraph_as_dataframe.index:
        component_id = mdp.reachgraph_as_dataframe.loc[i, "ConnComp_id"]
        estimated_reward = mdp.reachgraph_as_dataframe.loc[i, "estimated_reward"]
        component_reward_dict[component_id] = estimated_reward
        component_reward_dict_str[f"C{component_id}"] = f"Reward:{estimated_reward:.3f}"
        info_list.append(f"idx:{i}, C:{component_id}, r:{estimated_reward:.3f}")

    print(f"Reward per Connected Component:\n{component_reward_dict_str}")
    if config.verbose:
        print(f"Simplified reward per Connected Component:\n{component_reward_dict}")
        print(f"Reward per Connected Component with indexes:\n{info_list}")

    csv_filename = csv_filename[:-4]  # Remove '.csv' TODO fix
    csv_filename = f"{csv_filename}_after_training_{config.time_at_computation}.csv"  # add identifier, but keep old id
    mdp.reachgraph_as_dataframe.to_csv(f"{filepath}{csv_filename}", index=False)


GRID_SIZE = 7


def main():
    seed = config.SEED
    set_seed(seed)

    discount = 0.90

    n_trajectories = 20
    n_steps = 30

    csv_filename = "2025.11.12:13:05:55_ConnCompGraph.csv"
    filepath = f"./.{config.folder_path_DF_csv}{csv_filename}"

    mdp = ReachGraphMDP(initial_state_distribution=0, render_mode="rgb_array", csv_filepath=filepath)

    reward_net = torch.nn.Sequential(
        torch.nn.Linear(mdp.n_states, 8),
        torch.nn.ReLU(),
        torch.nn.Linear(8, 16),
        torch.nn.ReLU(),
        torch.nn.Linear(16, 1),
        # torch.nn.Tanh()
    )
    optimizer = torch.optim.Adagrad(reward_net.parameters(), lr=0.05)

    expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)

    print("Generating demonstrations...")
    demonstrations = generate_demonstrations(
        expert_agent, mdp, n_trajectories, n_steps=n_steps, jitter=0, seed=seed, full_coverage=False
    )
    print(f"{len(demonstrations)} demonstrations generated\n")

    print("Training the reward network...")
    maxent_deep_irl = MaximumEntropyDeepIRL(
        mdp, demonstrations, reward_net, optimizer, epochs=config.EPOCHS, gamma=discount, verbose=True
    )
    rewards, metrics = maxent_deep_irl.train()

    # TODO use the expert agent to traverse the graph using the rewards from the reward net (give it the action mask)
    # or use a simple graph search algorithm
    # and get some evaluation of it, plot its path or if it fits the expeprt trajectory

    print("-" * 80)
    print(f"Real reward: {mdp.reward}")
    print(f"Estimated reward: {rewards}")

    add_rewards_to_csv(mdp, rewards, filepath, csv_filename)

    plot_metrics(metrics, mdp)


if __name__ == "__main__":
    main()  # pylint: disable=missing-kwoa
