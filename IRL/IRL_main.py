"""
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Then modified by Joakim Vik Haukedal
"""

import os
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


def add_rewards_to_csv(mdp, rewards, epoch, filepath, csv_filename):
    verbose = config.verbose
    ## Add rewards to dataframe, and save the dataframe
    mdp.reachgraph_as_dataframe["true_reward"] = mdp.reward
    mdp.reachgraph_as_dataframe[f"estimated_reward_epoch_{epoch}"] = rewards.detach().numpy()

    component_reward_dict = {}
    component_reward_dict_str = {}
    info_list = []
    for i in mdp.reachgraph_as_dataframe.index:
        component_id = mdp.reachgraph_as_dataframe.loc[i, "ConnComp_id"]
        estimated_reward = mdp.reachgraph_as_dataframe.loc[i, "estimated_reward"]
        if verbose:
            component_reward_dict[component_id] = estimated_reward
            component_reward_dict_str[f"C{component_id}"] = f"Cost:{estimated_reward:.{config.precision}f}"
            info_list.append(f"idx:{i}, C:{component_id}, r:{estimated_reward:.{config.precision}f}")

    if verbose:
        print(f"Calculated Cost per Connected Component:\n\t{component_reward_dict_str}")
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
    validation_interval = config.VALIDATION_INTERVAL

    # -- Neural Network setup --
    # --- Transformer network ---
    if config.USE_TRANSFORMER:
        reward_net = TransformerRewardNetwork(
            n_features=config.N_FEATURES,  # defined in config.py to enable iteration over multiple envs/scenarios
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
                    ("input_layer", torch.nn.Linear(config.N_FEATURES, 8)),
                    ("relu1", torch.nn.ReLU()),
                    ("hidden_layer", torch.nn.Linear(8, 16)),
                    ("relu2", torch.nn.ReLU()),
                    ("output_layer", torch.nn.Linear(16, 1)),
                ]
            )
        )

        optimizer = torch.optim.Adagrad(reward_net.parameters(), lr=0.05)

    full_training = False
    if full_training:  # Train on all available scenarios
        # -- environment setup --
        folderpath_train = f"./.{config.folder_path_DF_csv_train}"  # Assuming all training csv are in the same folder
        folderpath_val = f"./.{config.folder_path_DF_csv_val}"  # Assuming all training csv are in the same folder
        i = 0
        with os.scandir(folderpath_train) as file_iterator_train, os.scandir(folderpath_val) as file_iterator_val:
            for file in file_iterator_train:
                csv_filename = file.name
                i += 1

                print(f"Training {i}/{14009}. On scenario: {csv_filename}")  # NB hardcoded total num training examples
                mdp = ReachGraphMDP(
                    initial_state_distribution=0,
                    render_mode="rgb_array",
                    csv_filepath=f"{folderpath_train}{csv_filename}",
                )
                expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)

                print("\tGenerating demonstrations...")
                demonstrations = generate_demonstrations(
                    expert_agent, mdp, n_trajectories, jitter=0, seed=seed, full_coverage=False
                )
                if config.verbose:
                    print(f"\t{len(demonstrations)} demonstrations generated\n")

                print("\tTraining the reward network...")
                maxent_deep_irl = MaximumEntropyDeepIRL(
                    mdp,
                    demonstrations,
                    reward_net,
                    optimizer,
                    epochs=config.EPOCHS,
                    gamma=discount,
                )
                rewards, metrics = maxent_deep_irl.train()

                if config.verbose:
                    print(f"\tReal reward: {mdp.reward}")
                    print(f"\tEstimated reward: {rewards}")
                    print("-" * 80)

                add_rewards_to_csv(mdp, rewards, f"{folderpath_train}_afterTraining", csv_filename)

                i += 1

                if i % validation_interval == 0:
                    reward_net.eval()
                    file_val = next(file_iterator_val)
                    csv_filename_val = file_val.name
                    n_trajectories_val = 2

                    mdp = ReachGraphMDP(
                        initial_state_distribution=0,
                        render_mode="rgb_array",
                        csv_filepath=f"{folderpath_val}{csv_filename_val}",
                    )
                    expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)

                    print("\tGenerating demonstrations...")
                    demonstrations = generate_demonstrations(
                        expert_agent, mdp, n_trajectories_val, jitter=0, seed=seed, full_coverage=False
                    )
                    if config.verbose:
                        print(f"\t{len(demonstrations)} demonstrations generated\n")

                    print("\tTraining the reward network...")
                    maxent_deep_irl = MaximumEntropyDeepIRL(
                        mdp,
                        demonstrations,
                        reward_net,
                        optimizer,
                        epochs=config.EPOCHS,
                        gamma=discount,
                    )

                    maxent_deep_irl.validate()  # TODO implement
                    # TODOimp save validation metrics to tensorboard
                    # TODO probably similar to: maxent_deep_irl.do_single_inference()

    else:  # shorter training for testing
        folderpath = f"./.{config.folder_path_DF_csv_train}"
        csv_filenames = [
            "2025.11.13:17:05:40_ConnCompGraph.csv",
            "25.12.08:14:53:44_DEU_LocationEUpper18-1_185251_T-5400_ConnCompGraph.csv",
        ]  # add filenames here

        i = 0
        n_scenarios = len(csv_filenames)
        for csv_filename in csv_filenames:
            print(f"Training {i}/{n_scenarios}. On scenario: {csv_filename}")
            mdp = ReachGraphMDP(
                initial_state_distribution=0, render_mode="rgb_array", csv_filepath=f"{folderpath}{csv_filename}"
            )
            expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)

            print("\tGenerating demonstrations...")
            demonstrations = generate_demonstrations(
                expert_agent, mdp, n_trajectories, jitter=0, seed=seed, full_coverage=False
            )
            if config.verbose:
                print(f"\t{len(demonstrations)} demonstrations generated\n")

            print("\tTraining the reward network...")
            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                epochs=config.EPOCHS,
                gamma=discount,
            )
            rewards, metrics = maxent_deep_irl.train()

            if config.verbose:
                print(f"\tReal reward: {mdp.reward}")
                print(f"\tEstimated reward: {rewards}")
                print("-" * 80)

            add_rewards_to_csv(mdp, rewards, f"{folderpath}_afterTraining", csv_filename)

            i += 1


if __name__ == "__main__":
    main()  # pylint: disable=missing-kwoa
