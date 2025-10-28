"""
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
"""

import matplotlib.pyplot as plt
import numpy
import torch
import tqdm

from IRL.maxent_deep_irl.environments.expanded_mdp import ExpandedMDP
from IRL.maxent_deep_irl.maxent_deep_irl import MaximumEntropyDeepIRL
from IRL.maxent_deep_irl.value_iteration import ValueIterationAgent
from utils import config


def generate_demonstrations(agent, mdp, n_trajectories, seed=config.SEED):
    torch.manual_seed(seed)
    numpy.random.seed(seed)
    mdp.action_space.seed(seed)
    mdp.observation_space.seed(seed)
    demonstrations = []

    for _ in tqdm.tqdm(range(n_trajectories)):
        trajectory = []

        state, _ = mdp.reset(seed=seed)

        done = False
        while not done:
            action = agent.act(state).item()
            trajectory.append((state, action))
            state, reward, terminated, truncated, info = mdp.step(action)

            done = terminated or truncated

        demonstrations.append(trajectory)

    return torch.tensor(demonstrations)


def plot_value_function(value_function, num_states):
    plt.figure()
    plt.imshow(value_function.reshape(1, num_states), cmap=config.CMAP, interpolation="nearest")
    plt.title("Value function")
    for i in range(num_states):
        plt.text(i, 0, f"{value_function[i]:.2f}", ha="center", va="center", color="white", fontsize=10)
    plt.xticks(range(num_states))
    plt.yticks(range(1))
    plt.legend


def plot_policy(policy, num_states):
    action_symbols = ["Stay", "Switch", "New"]  # TODO: find better names {maybe A1 always > S1}
    policy_actions = policy.argmax(axis=1).reshape(1, num_states)

    fig, ax = plt.subplots(1, 1, figsize=(4, 4))
    checkerboard_pattern = numpy.indices((1, num_states)).sum(axis=0) % num_states
    ax.imshow(checkerboard_pattern, cmap="Wistia")  # purposfully left as different cmap from config.CMAP

    ax.set_title("Policy")
    fig.suptitle("Names currently dont make sense")
    ax.set_xticks(range(num_states))
    ax.set_yticks(range(1))

    for i in range(num_states):  # TODO: change to num_actions if not equal
        action_idx = policy_actions[0, i]
        action_prob = policy[i, action_idx]  # Get the probability of the chosen action
        text = f"{action_symbols[action_idx]}\n({action_prob:.2f})"
        ax.text(i, 0, text, color="black", ha="center", va="center", fontsize=9)


def plot_reward(reward, mdp):
    fig, axes = plt.subplots(1, 2)

    axes[0].imshow(mdp.reward.reshape(1, mdp.n_states), cmap=config.CMAP, interpolation="nearest")
    axes[0].set_title("Real reward")
    axes[0].set_xticks(range(mdp.n_states))
    axes[0].set_yticks(range(1))

    axes[1].imshow(reward.reshape(1, mdp.n_states), cmap=config.CMAP, interpolation="nearest")
    axes[1].set_title("Estimated reward")
    axes[1].set_xticks(range(mdp.n_states))
    axes[1].set_yticks(range(1))

    for i in range(mdp.n_states):
        axes[0].text(i, 0, f"{mdp.reward[i]:.2f}", ha="center", va="center", color="white", fontsize=10)
        axes[1].text(i, 0, f"{reward[i]:.2f}", ha="center", va="center", color="white", fontsize=10)


def plot_metrics(metrics, mdp):
    expected_value_differences = numpy.array(metrics["expected_value_differences"])
    losses = numpy.array(metrics["losses"])
    policies = metrics["policies"]
    rewards = numpy.array(metrics["rewards"])
    value_functions = metrics["value_functions"]

    plt.figure()
    plt.plot(expected_value_differences)
    plt.xlabel("Epoch")
    plt.ylabel("Expected value difference")
    plt.title("Expected value difference")
    plt.suptitle("torch.abs(optimal_value_function - learned_value_function)")

    plt.figure()
    plt.plot(losses)
    plt.xlabel("Epoch")
    plt.ylabel("Loss")
    plt.title("Loss per state per epoch")
    plt.suptitle("-torch.sum(torch.log(policy + 1e-6) * state_action_freq, dim=0)")

    plt.figure()
    for state in range(mdp.n_states):
        plt.plot(rewards[:, state], label=f"State {state}")
    plt.xlabel("Epoch")
    plt.ylabel("Reward")
    plt.title("Reward")
    plt.legend()

    plot_value_function(value_functions, mdp.n_states)
    plot_policy(policies[-1], mdp.n_states)
    plot_reward(rewards[-1], mdp)

    plt.show()


def main():
    mdp = ExpandedMDP(initial_state_distribution=0, render_mode="rgb_array")

    expert_agent = ValueIterationAgent(mdp)

    print("Generating demonstrations...")
    demonstrations = generate_demonstrations(
        expert_agent, mdp, n_trajectories=100, seed=0
    )  # 25.10.28 left as deterministic
    print(f"Generated {len(demonstrations)} demonstrations\n")

    reward_net = torch.nn.Sequential(
        torch.nn.Linear(mdp.n_states, 8),
        torch.nn.ReLU(),
        torch.nn.Linear(8, 16),
        torch.nn.ReLU(),
        torch.nn.Linear(16, 1),
        # torch.nn.Tanh()
    )
    optimizer = torch.optim.Adagrad(reward_net.parameters(), lr=1e-1)

    # Initialize the reward net weights and biases
    for layer in reward_net:
        if isinstance(layer, torch.nn.Linear):
            torch.nn.init.orthogonal_(layer.weight)
            torch.nn.init.zeros_(layer.bias)

    print("Training reward estimator...")
    maxent_deep_irl = MaximumEntropyDeepIRL(
        mdp, demonstrations, reward_net, optimizer, epochs=config.EPOCHS, gamma=0.99, verbose=True
    )
    rewards, metrics = maxent_deep_irl.train()

    print("-----------------------------")
    print(f"Real reward: {mdp.reward}")
    print(f"Estimated reward: {rewards}")

    plot_metrics(metrics, mdp)


if __name__ == "__main__":
    main()  # pylint: disable=missing-kwoa
