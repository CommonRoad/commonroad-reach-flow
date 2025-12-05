"""
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Then modified by Joakim Vik Haukedal
"""

from collections import OrderedDict

import numpy
import torch

from IRL.environmets.cr_mdp import ReachGraphMDP
from IRL.expert_trajectories import generate_demonstrations
from IRL.IRL_agent import MaximumEntropyDeepIRL
from IRL.maxent_deep_irl.value_iteration import ValueIterationAgent
from IRL.transformer_net import TransformerRewardNetwork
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
        component_reward_dict_str[f"C{component_id}"] = f"Cost:{estimated_reward:.{config.precision}f}"
        info_list.append(f"idx:{i}, C:{component_id}, r:{estimated_reward:.{config.precision}f}")

    print(f"Calculated Cost per Connected Component:\n\t{component_reward_dict_str}")
    if config.verbose:
        print(f"Simplified reward per Connected Component:\n{component_reward_dict}")
        print(f"Reward per Connected Component with indexes:\n{info_list}")

    csv_filename_mod = (
        f"{csv_filename[:-4]}_AfterTraining_{config.time_at_computation}.csv"  # add identifier, but keep old filename
    )
    mdp.reachgraph_as_dataframe.to_csv(f"{filepath}{csv_filename_mod}", index=False)


def main():
    seed = config.SEED
    set_seed(seed)

    discount = 0.90

    n_trajectories = config.N_TRAJECTORIES

    csv_filename = "2025.11.13:17:05:40_ConnCompGraph.csv"
    filepath = f"./.{config.folder_path_DF_csv}"

    mdp = ReachGraphMDP(initial_state_distribution=0, render_mode="rgb_array", csv_filepath=f"{filepath}{csv_filename}")

    # --- Transformer network ---
    if config.USE_TRANSFORMER:
        reward_net = TransformerRewardNetwork(
            n_features=mdp.n_features,
            d_model=64,  # Transformer hidden dimension
            nhead=4,  # Number of attention heads
            num_layers=2,  # Number of transformer layers
            dim_feedforward=128,  # FFN dimension
            dropout=0.1,
            use_positional_encoding=False,  # Not needed for single-token
        )
        optimizer = torch.optim.Adam(reward_net.parameters(), lr=1e-3)
    else:
        # --- Fully connected network ---
        reward_net = torch.nn.Sequential(
            OrderedDict(
                [
                    ("input_layer", torch.nn.Linear(mdp.n_features, 8)),
                    ("relu1", torch.nn.ReLU()),
                    ("hidden_layer", torch.nn.Linear(8, 16)),
                    ("relu2", torch.nn.ReLU()),
                    ("output_layer", torch.nn.Linear(16, 1)),
                ]
            )
        )

        optimizer = torch.optim.Adagrad(reward_net.parameters(), lr=0.05)

    expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)

    print("Generating demonstrations...")
    demonstrations = generate_demonstrations(
        expert_agent, mdp, n_trajectories, jitter=0, seed=seed, full_coverage=False
    )
    print(f"{len(demonstrations)} demonstrations generated\n")

    print("Training the reward network...")
    maxent_deep_irl = MaximumEntropyDeepIRL(
        mdp,
        demonstrations,
        reward_net,
        optimizer,
        epochs=config.EPOCHS,
        gamma=discount,
    )
    rewards, metrics = maxent_deep_irl.train()

    print("-" * 80)
    print(f"Real reward: {mdp.reward}")
    print(f"Estimated reward: {rewards}")

    maxent_deep_irl.do_single_inference()

    add_rewards_to_csv(mdp, rewards, filepath, csv_filename)


if __name__ == "__main__":
    main()  # pylint: disable=missing-kwoa
