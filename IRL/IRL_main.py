"""
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Then modified by Joakim Vik Haukedal
"""

import os
from collections import OrderedDict
from pathlib import Path

import numpy
import torch
import tqdm
from torch.utils.tensorboard import SummaryWriter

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
        estimated_reward = mdp.reachgraph_as_dataframe.loc[i, f"estimated_reward_epoch_{epoch}"]
        if verbose:
            component_reward_dict[component_id] = estimated_reward
            component_reward_dict_str[f"C{component_id}"] = f"Cost:{estimated_reward:.{config.precision}f}"
            info_list.append(f"idx:{i}, C:{component_id}, r:{estimated_reward:.{config.precision}f}")

    if verbose:
        print(f"Calculated Cost per Connected Component:\n\t{component_reward_dict_str}")
        print(f"Simplified reward per Connected Component:\n{component_reward_dict}")
        print(f"Reward per Connected Component with indexes:\n{info_list}")

    csv_filename_mod = f"{csv_filename[:-4]}_{config.time_at_computation}.csv"  # add identifier, but keep old filename
    filepath_mod = Path(f"{filepath}_AfterTraining/")
    filepath_mod.mkdir(parents=True, exist_ok=True)
    mdp.reachgraph_as_dataframe.to_csv(f"{filepath_mod}{csv_filename_mod}", index=False)


def main_training_handler():
    """ """

    verbose = config.verbose
    writer = create_writer()

    # - Training setup -
    seed = config.SEED
    set_seed(seed)

    n_epochs = config.N_EPOCHS
    n_iterations = config.N_ITERATIONS_PER_SCENARIO

    # -- Expert agent --
    discount = config.DISCOUNT_FACTOR
    n_trajectories = config.N_TRAJECTORIES

    # -- IRL agent setup --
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
        # folderpath_test = f"./.{config.folder_path_DF_csv_test}"

        training_files = [entry.name for entry in os.scandir(folderpath_train) if entry.is_file()]
        validation_files = [entry.name for entry in os.scandir(folderpath_val) if entry.is_file()]

    else:  # Shorter training with a few hardcoded scenarios, good NN accuracy is not expected
        folderpath_train = f"./.{config.folder_path_DF_csv_train}"
        folderpath_val = f"./.{config.folder_path_DF_csv_val}"
        # folderpath_test = f"./.{config.folder_path_DF_csv_test}"

        training_files = [
            "DEU_LocationALower11-1_111801_T-1950_ConnCompGraph.csv",
            "DEU_LocationALower11-1_114501_T-4650_ConnCompGraph.csv",
            # "DEU_LocationALower11-1_116601_T-6750_ConnCompGraph.csv",
            # "DEU_LocationALower56-1_561351_T-1500_ConnCompGraph.csv",
            # "DEU_LocationAUpper47-1_4710651_T-10800_ConnCompGraph.csv",
            #
            # "DEU_LocationCLower4-1_45701_T-5850_ConnCompGraph.csv",
            # "DEU_LocationCLower4-1_417851_T-18000_ConnCompGraph.csv",
            # "DEU_LocationCLower4-1_421751_T-21900_ConnCompGraph.csv",
            # "DEU_LocationELower21-1_217801_T-7950_ConnCompGraph.csv",
            # "DEU_LocationFUpper60-1_6019951_T-20100_ConnCompGraph.csv"
        ]  # add filenames here
        validation_files = [
            "DEU_LocationALower12-1_127351_T-7500_ConnCompGraph.csv",
            # "DEU_LocationALower57-1_5717101_T-17250_ConnCompGraph.csv",
            # "DEU_LocationCUpper6-1_612601_T-12750_ConnCompGraph.csv",
            # "DEU_LocationDLower10-1_1011401_T-11550_ConnCompGraph.csv",
            # "DEU_LocationELower24-1_245851_T-6000_ConnCompGraph.csv"
        ]

    for epoch in range(n_epochs):
        print(f"\n=== Epoch {epoch+1}/{n_epochs} ===")
        # --- Training step ---
        i_train = 0  # Iterator used for tensorboard logging
        for training_file in tqdm.tqdm(training_files):
            # ---- Creating Environment ----
            mdp = ReachGraphMDP(
                initial_state_distribution=0,
                render_mode="rgb_array",
                csv_filepath=f"{folderpath_train}{training_file}",
            )
            # ---- Initializing Expert Agent and generating Demonstrations ----
            expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)
            demonstrations = generate_demonstrations(
                expert_agent, mdp, n_trajectories, jitter=0, seed=seed, full_coverage=False
            )

            # ---- Training the Reward Network ----
            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                iterations=n_iterations,
                current_epoch=epoch,
                gamma=discount,
                writer=writer,
            )
            rewards = maxent_deep_irl.train()

            writer.add_scalar("Reward/mean", rewards.mean(), (epoch * len(training_files) + i_train))
            writer.add_scalar("Reward/std", rewards.std(), (epoch * len(training_files) + i_train))

            if verbose:
                print(f"\tReal reward: {mdp.reward}")
                print(f"\tEstimated reward: {rewards}")
                print("-" * 80)

            if epoch == n_epochs - 1:  # add calculated files to the csv files when training is finished
                add_rewards_to_csv(mdp, rewards, f"{folderpath_train}_afterTraining", folderpath_train, training_file)

            i_train += 1

        # --- Validation ---
        reward_net.eval()
        scenario_id = 0  # This id is used to order the datapoints in tensorboard and calculate % correctly found trajectories, it is not intended to be able to identify the scenarios from this value
        found_trajectories_list = []
        for validation_file in tqdm.tqdm(validation_files):
            n_trajectories_val = 2

            # ---- Creating Environment ----
            mdp = ReachGraphMDP(
                initial_state_distribution=0,
                render_mode="rgb_array",
                csv_filepath=f"{folderpath_val}{validation_file}",
            )

            # ---- Using Empty Demonstrations ----
            demonstrations = []  # Dont need demonstrations for validation

            # ---- Validating the Reward Network ----
            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                iterations=n_trajectories_val,
                current_epoch=epoch,
                gamma=discount,
                writer=writer,
            )

            agent_found_expert_traj = maxent_deep_irl.validate()
            found_trajectories_list.append(agent_found_expert_traj)
            writer.add_scalar(f"Validation/Expert_trajectory_Epoch{epoch}", agent_found_expert_traj, scenario_id)

            scenario_id += 1
        writer.add_scalar(
            "Validation/Percentage_Expert_Trajectory_Found",
            sum(found_trajectories_list) / len(found_trajectories_list),
            epoch,
        )

        # TODOimp Save reward network checkpoint

    # Deprecated but functioning code
    # else:  # shorter training for testing
    #     folderpath = f"./.{config.folder_path_DF_csv_train}"
    #     csv_filenames = [
    #         "2025.11.13:17:05:40_ConnCompGraph.csv",
    #         "25.12.08:14:53:44_DEU_LocationEUpper18-1_185251_T-5400_ConnCompGraph.csv",
    #     ]  # add filenames here
    #
    #     i = 0
    #     n_scenarios = len(csv_filenames)
    #     for csv_filename in csv_filenames:
    #         print(f"Training {i}/{n_scenarios}. On scenario: {csv_filename}")
    #         mdp = ReachGraphMDP(
    #             initial_state_distribution=0, render_mode="rgb_array", csv_filepath=f"{folderpath}{csv_filename}"
    #         )
    #         expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)
    #
    #         print("\tGenerating demonstrations...")
    #         demonstrations = generate_demonstrations(
    #             expert_agent, mdp, n_trajectories, jitter=0, seed=seed, full_coverage=False
    #         )
    #         if verbose:
    #             print(f"\t{len(demonstrations)} demonstrations generated\n")
    #
    #         print("\tTraining the reward network...")
    #         maxent_deep_irl = MaximumEntropyDeepIRL(
    #             mdp,
    #             demonstrations,
    #             reward_net,
    #             optimizer,
    #             iterations=n_iterations,
    #             gamma=discount,
    #         )
    #         rewards, metrics = maxent_deep_irl.train()
    #
    #         if verbose:
    #             print(f"\tReal reward: {mdp.reward}")
    #             print(f"\tEstimated reward: {rewards}")
    #             print("-" * 80)
    #
    #         add_rewards_to_csv(mdp, rewards, f"{folderpath}_afterTraining", csv_filename)
    #
    #         i += 1


def create_writer(base_dir=config.LOGDIR, experiment_name=None, run_name=None):
    """
    Create a tensorboard writer for logging.
     base_dir/experiment_name/run_name_timestamp
    :param base_dir:
    :param experiment_name:
    :param run_name:
    :return:
    """
    if experiment_name is None:
        if config.USE_TRANSFORMER:
            experiment_name = "Transformer_IRL"
        else:
            experiment_name = "FCN_IRL"
    if run_name is None:
        run_name = config.time_at_computation
    else:
        run_name = f"{run_name}_{config.time_at_computation}"

    log_dir = os.path.join(base_dir, experiment_name, run_name)
    return SummaryWriter(log_dir)


if __name__ == "__main__":
    main_training_handler()  # pylint: disable=missing-kwoa
