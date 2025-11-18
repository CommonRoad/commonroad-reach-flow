"""
A collection of methods used for visualizing the results from IRL training
Created on 18.11.25
by: jokkus
"""

import matplotlib.pyplot as plt
import numpy as np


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
    num_states = mdp.n_states

    axes[0].imshow(mdp.reward.reshape(24, 1), cmap="hot", interpolation="nearest")
    axes[0].set_title(f"{prefix}Real rewards")
    axes[0].set_xticks(range(num_states))
    axes[0].set_yticks(range(num_states))

    axes[1].imshow(reward.reshape(24, 1), cmap="hot", interpolation="nearest")
    axes[1].set_title(f"{prefix}Estimated rewards")
    axes[1].set_xticks(range(num_states))
    axes[1].set_yticks(range(num_states))


def plot_metrics(metrics, mdp, prefix=""):
    expected_value_differences = np.array(metrics["expected_value_differences"])
    losses = np.array(metrics["losses"])
    # policies = metrics["policies"]    to be fixed
    rewards = np.array(metrics["rewards"])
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
