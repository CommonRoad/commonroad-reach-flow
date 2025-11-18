"""
A collection of methods used for visualizing the results from IRL training
Created on 18.11.25
by: jokkus
"""

import matplotlib.pyplot as plt
import numpy as np

from utils import config


def plot_expected_value_differences(expected_value_differences, mdp, prefix=""):
    states = [f"State: {state}" for state in range(mdp.n_states)]
    fig, ax = plt.subplots(1, 1)

    ax.plot(expected_value_differences)
    ax.set_xlabel("Epoch")
    ax.set_ylabel("Expected value difference")
    ax.set_xticks([config.EPOCHS])
    ax.legend(states, loc="best", ncols=3)
    fig.suptitle(f"{prefix} - Expected value difference")
    fig.tight_layout()


def plot_losses(losses, mdp, prefix=""):
    actions = [f"Action: {action}" for action in range(mdp.n_actions)]
    fig, ax = plt.subplots(1, 1)
    ax.plot(losses)
    ax.set_xlabel("Epoch")
    ax.set_ylabel("Loss")
    ax.set_xticks([config.EPOCHS])
    ax.legend(actions, loc="best")
    fig.suptitle(f"{prefix} - Loss")
    fig.tight_layout()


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


def plot_reward(rewards, mdp, prefix=""):
    """
    TODO update to CR schema, the reshaping should be variable not hardcoded like now
        figure out how to have it spread aover all actions
        make the two axes closer together
    :param reward:
    :param mdp:
    :param prefix:
    :return:
    """
    # Rewards per epoch of training
    fig, ax = plt.subplots(1, 1)
    states = []
    num_states = mdp.n_states
    for state in range(num_states):
        ax.plot(rewards[:, state], label=f"State {state}")
        states.append(f"State: {state}")
    ax.set_xlabel("Epoch")
    ax.set_ylabel("Reward")
    ax.set_xticks([config.EPOCHS])
    ax.legend(states, loc="best", ncols=3)
    fig.suptitle(f"{prefix} - Reward")
    fig.tight_layout()

    # Final Reward compared to true reward
    fig, axes = plt.subplots(1, 2)
    reward = rewards[-1]

    im0 = axes[0].imshow(mdp.reward.reshape(num_states, 1), cmap="hot", interpolation="nearest", aspect="auto")
    axes[0].set_title(f"{prefix}Real rewards")
    axes[0].set_xticks([])
    axes[0].set_yticks(range(num_states))
    axes[0].set_ylabel("State")

    im1 = axes[1].imshow(reward.reshape(num_states, 1), cmap="hot", interpolation="nearest", aspect="auto")
    axes[1].set_title(f"{prefix}Estimated rewards")
    axes[1].set_xticks([])
    axes[1].set_yticks(range(num_states))
    axes[1].yaxis.tick_right()
    fig.colorbar(im0, ax=axes[0], shrink=1, location="bottom", pad=0.05)
    fig.colorbar(im1, ax=axes[1], shrink=1, location="bottom", pad=0.05)
    plt.tight_layout()


def plot_metrics(metrics, mdp, prefix=""):
    expected_value_differences = np.array(
        metrics["expected_value_differences"]
    )  # list of lists(per epoch) of length n_states
    losses = np.array(metrics["losses"])  # list of lists(per epoch) of length n_actions
    # policies = metrics["policies"] # list of matrices(per epoch) of size n_actions * n_states NB: only last is used for plotting
    rewards = np.array(metrics["rewards"])  # list of lists(per epoch) of length n_states
    # value_functions = np.array(metrics["value_functions"]) # list of length n_states

    # print(f"expected_value_differences: \n\t{expected_value_differences}")
    # print(f"losses:\n\t{losses}")
    # print(f"policies:\n\t{policies}")
    # print(f"rewards:\n\t{rewards}")
    # print(f"value_functions:\n\t{value_functions}")

    plot_expected_value_differences(expected_value_differences, mdp, prefix)
    plot_losses(losses, mdp, prefix)
    # plot_value_function(value_functions, prefix=prefix)  # TODO fix
    # plot_policy(policies[-1], prefix=prefix)  # TODO fix
    plot_reward(rewards, mdp, prefix=prefix)

    plt.show()
