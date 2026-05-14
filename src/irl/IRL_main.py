"""
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Then modified by Joakim Vik Haukedal
"""

import os
import time
from collections import OrderedDict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy
import torch
import tqdm
from torch.utils.tensorboard import SummaryWriter

from irl.environmets.cr_mdp import ReachGraphMDP
from irl.expert_trajectories import generate_demonstrations
from irl.IRL_agent import MaximumEntropyDeepIRL, load_network_checkpoint
from irl.transformer_net import TransformerRewardNetwork
from irl.utils import config
from irl.value_iteration import ValueIterationAgent


def set_seed(seed):
    """
    Define the seed for reproducibility
    :param seed: integer for the seed, used for reproducibility
    """
    torch.manual_seed(seed)
    torch.backends.cudnn.deterministic = True
    torch.backends.cudnn.benchmark = False

    numpy.random.seed(seed)


def add_rewards_to_csv(mdp, rewards, epoch, filepath, csv_filename):
    """
    Adds the trained rewards to the scenario DataFrames, and saves the DataFrames.
    Currently not included in the main Training loop, but left due to the benefits offered by saving the trained rewards
    :param mdp: Environment of the current scenario
    :param rewards: The true rewards
    :param epoch: Current Epoch
    :param filepath: Filepath where the new CSV file should be saved
    :param csv_filename: Current filename of CSV file
    :return: None, but saves a CSV file at location
    """
    verbose = config.verbose
    ## Add rewards to dataframe, and save the dataframe
    mdp.connCompGraph_as_dataframe["true_reward"] = mdp.reward
    mdp.connCompGraph_as_dataframe[f"estimated_reward_epoch_{epoch}"] = rewards.detach().numpy()

    component_reward_dict = {}
    component_reward_dict_str = {}
    info_list = []
    for i in mdp.connCompGraph_as_dataframe.index:
        component_id = mdp.connCompGraph_as_dataframe.loc[i, "ConnComp_id"]
        estimated_reward = mdp.connCompGraph_as_dataframe.loc[i, f"estimated_reward_epoch_{epoch}"]
        if verbose:
            component_reward_dict[component_id] = estimated_reward
            component_reward_dict_str[f"C{component_id}"] = f"Cost:{estimated_reward:.{config.precision}f}"
            info_list.append(f"idx:{i}, C:{component_id}, r:{estimated_reward:.{config.precision}f}")

    if verbose:
        print(f"Calculated Cost per Connected Component:\n\t{component_reward_dict_str}")
        print(f"Simplified reward per Connected Component:\n{component_reward_dict}")
        print(f"Reward per Connected Component with indexes:\n{info_list}")

    csv_filename_mod = (
        f"{csv_filename[:-4]}_{config.time_at_computation}.csv_area_2"  # add identifier, but keep old filename
    )
    filepath_mod = Path(f"{filepath}_AfterTraining/")
    filepath_mod.mkdir(parents=True, exist_ok=True)
    mdp.connCompGraph_as_dataframe.to_csv(f"{filepath_mod}{csv_filename_mod}", index=False)


def main_training_handler(reward_net=None, optimizer=None, already_trained_epochs=0):
    """
    Main Method to conduct IRL training, sets up the Envs and keeps track of the reward network.
        Also handles tensorboard logging
    :param reward_net: Input pretrained NN if existing
    :param optimizer: Input optimizer used during NN pretraining if existing
    :param epoch: Number of already trained epochs, used to name the checkpoint files, and tensorboard logging
    :return:
    """
    tic = time.perf_counter()
    verbose = config.verbose
    verbose_timings = False
    full_training = False
    writer = create_writer()

    # - Training setup -
    seed = config.SEED
    set_seed(seed)

    n_epochs = config.N_EPOCHS  # This is the number of epochs to be trained (not the total if pretrained)
    n_iterations = config.N_ITERATIONS_PER_SCENARIO
    if already_trained_epochs == 0:
        print("Starting new training run")
    else:  # The model will still train for n_epochs epochs, but the tensorboard logging will start at epoch
        already_trained_epochs += 1  # adjustment due to range stopping at n-1
        print(
            f"Resuming training run, already trained for {already_trained_epochs} epochs, will train for {n_epochs} more epochs"
        )

    # -- Expert agent --
    discount = config.DISCOUNT_FACTOR
    n_trajectories = config.N_TRAJECTORIES

    if verbose_timings:
        print(f"\tInitialization took {time.perf_counter() - tic:3f} seconds")

    # -- Reward network setup --
    tic = time.perf_counter()
    if reward_net is None and optimizer is None:
        # --- Transformer network ---
        if config.USE_TRANSFORMER:
            reward_net = TransformerRewardNetwork(
                num_features=config.N_FEATURES,  # defined in config.py to enable iteration over multiple envs/scenarios
                dim_model=64,  # Transformer hidden dimension
                num_heads=4,  # Number of attention heads
                num_layers=2,  # Number of transformer layers
                dim_feedforward=128,  # FFN dimension
                dropout=0.1,
                use_positional_encoding=False,  # No positional relationship between individual features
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
    elif reward_net is None and optimizer is not None:
        print("No reward network provided, using default")
        # --- Transformer network ---
        if config.USE_TRANSFORMER:
            reward_net = TransformerRewardNetwork(
                num_features=config.N_FEATURES,  # defined in config.py to enable iteration over multiple envs/scenarios
                dim_model=64,  # Transformer hidden dimension
                num_heads=4,  # Number of attention heads
                num_layers=2,  # Number of transformer layers
                dim_feedforward=128,  # FFN dimension
                dropout=0.1,
                use_positional_encoding=False,  # No positional relationship between individual features
            )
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
    elif reward_net is not None and optimizer is None:
        print("No optimizer provided, using default")
        # --- Transformer network ---
        if config.USE_TRANSFORMER:
            optimizer = torch.optim.Adam(reward_net.parameters(), lr=1e-3)
        else:
            optimizer = torch.optim.Adagrad(reward_net.parameters(), lr=0.05)

    if verbose_timings:
        print(f"\tReward net setup took {time.perf_counter() - tic:3f} seconds")

    tic = time.perf_counter()
    if full_training:  # Train on all available scenarios
        # -- environment setup --
        # NB: might encounter relative path problems when running, adding './.' at the start of each path might work
        folderpath_train = (
            f"../../{config.folder_path_DF_csv_train}"  # Assuming all training csv_area_2 are in the same folder
        )
        folderpath_val = (
            f"../../{config.folder_path_DF_csv_val}"  # Assuming all training csv_area_2 are in the same folder
        )
        folderpath_test = f"../../{config.folder_path_DF_csv_test}"

        training_files = [entry.name for entry in os.scandir(folderpath_train) if entry.is_file()]
        validation_files = [entry.name for entry in os.scandir(folderpath_val) if entry.is_file()]
        test_files = [entry.name for entry in os.scandir(folderpath_test) if entry.is_file()]

    else:  # Shorter training with a few hardcoded scenarios, good NN accuracy is not expected
        folderpath_train = (
            f"../../{config.folder_path_DF_csv_train}"  # add './.' at the start if not using relative paths
        )
        folderpath_val = f"../../{config.folder_path_DF_csv_val}"  # add './.' at the start if not using relative paths
        folderpath_test = (
            f"../../{config.folder_path_DF_csv_test}"  # add './.' at the start if not using relative paths
        )

        training_files = [
            "DEU_LocationALower11-1_111801_T-1950_ConnCompGraph.csv_area_2",
            "DEU_LocationALower11-1_114501_T-4650_ConnCompGraph.csv_area_2",
            "DEU_LocationALower11-1_116601_T-6750_ConnCompGraph.csv_area_2",
            "DEU_LocationALower56-1_561351_T-1500_ConnCompGraph.csv_area_2",
            "DEU_LocationAUpper47-1_4710651_T-10800_ConnCompGraph.csv_area_2",
            #
            # "DEU_LocationCLower4-1_45701_T-5850_ConnCompGraph.csv_area_2",
            # "DEU_LocationCLower4-1_417851_T-18000_ConnCompGraph.csv_area_2",
            # "DEU_LocationCLower4-1_421751_T-21900_ConnCompGraph.csv_area_2",
            # "DEU_LocationELower21-1_217801_T-7950_ConnCompGraph.csv_area_2",
            # "DEU_LocationFUpper60-1_6019951_T-20100_ConnCompGraph.csv_area_2"
        ]  # add filenames here
        validation_files = [
            "DEU_LocationALower12-1_127351_T-7500_ConnCompGraph.csv_area_2",
            "DEU_LocationALower57-1_5717101_T-17250_ConnCompGraph.csv_area_2",
            # "DEU_LocationCUpper6-1_612601_T-12750_ConnCompGraph.csv_area_2",
            # "DEU_LocationDLower10-1_1011401_T-11550_ConnCompGraph.csv_area_2",
            # "DEU_LocationELower24-1_245851_T-6000_ConnCompGraph.csv_area_2"
        ]
        test_files = [
            "DEU_LocationALower39-1_3912151_T-12300_ConnCompGraph.csv_area_2",
            "DEU_LocationAUpper37-1_375101_T-5250_ConnCompGraph.csv_area_2",
            "DEU_LocationFLower60-1_607801_T-7950_ConnCompGraph.csv_area_2",
        ]

    if verbose_timings:
        print(f"\tFile setup took {time.perf_counter() - tic:3f} seconds")

    # Cache expert demonstrations based on training_file name
    demonstrations_cache = {}
    mdp_cache = {}

    for epoch in range(n_epochs):
        print(f"\n=== Epoch {epoch+already_trained_epochs}/{n_epochs-1+already_trained_epochs} ===")
        # --- Training step ---
        i_train = 0  # Iterator used for tensorboard logging
        for training_file in tqdm.tqdm(training_files):
            reward_net.train()  # Ensure the reward network is in training mode
            tic = time.perf_counter()
            tic_time_per_scenario = time.perf_counter()
            # ---- Creating Environment ----
            # OPTIMIZATION: Cache the entire MDP object
            if training_file not in mdp_cache:
                mdp_cache[training_file] = ReachGraphMDP(
                    initial_state_distribution=0,
                    render_mode="rgb_array",
                    csv_filepath=f"{folderpath_train}{training_file}",
                )
            mdp = mdp_cache[training_file]
            if verbose_timings:
                print(f"\tEnvironment setup took {time.perf_counter() - tic:3f} seconds")
            # ---- Initializing Expert Agent and generating Demonstrations ----
            tic = time.perf_counter()
            # OPTIMIZATION: Cache demonstrations based on training_file name
            if training_file not in demonstrations_cache:
                expert_agent = ValueIterationAgent(mdp, gamma=discount, epsilon=1e-5)
                demonstrations_cache[training_file] = generate_demonstrations(
                    expert_agent, mdp, n_trajectories, jitter=0, seed=seed, full_coverage=False
                )
            demonstrations = demonstrations_cache[training_file]
            if verbose_timings:
                print(
                    f"\tInitializing Expert Agent and generating Demonstrations took {time.perf_counter() - tic:3f} seconds"
                )

            # ---- Training the Reward Network ----
            tic = time.perf_counter()
            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                iterations=n_iterations,
                current_epoch=epoch + already_trained_epochs,
                gamma=discount,
            )
            if verbose_timings:
                print(f"\tInitializing IRL Agent and took {time.perf_counter() - tic:3f} seconds")
            tic = time.perf_counter()
            rewards, metrics = maxent_deep_irl.train()
            if verbose_timings:
                toc = time.perf_counter()
                print(
                    f"\tTraining for {n_iterations} iterations took {toc - tic:3f} seconds, per iteration: {(toc-tic)/n_iterations:3f} seconds"
                )

            log_index = (epoch + already_trained_epochs) * len(training_files) + i_train
            writer.add_scalar("Reward/mean", rewards.mean(), log_index)
            writer.add_scalar("Reward/std", rewards.std(), log_index)
            writer.add_scalar("Time/per_scenario_training", (time.perf_counter() - tic_time_per_scenario), log_index)
            writer.add_scalar("Time/n_states_training", (time.perf_counter() - tic_time_per_scenario), mdp.n_states)
            log_training_metrics(writer, log_index, metrics)

            if verbose:
                print(f"\tReal reward: {mdp.reward}")
                print(f"\tEstimated reward: {rewards}")
                print("-" * 80)

            # if epoch == n_epochs - 1:  # add calculated rewards to the csv_area_2 files when training is finished
            #     add_rewards_to_csv(mdp, rewards, f"{folderpath_train}_afterTraining", folderpath_train, training_file)

            i_train += 1

        # --- Validation ---
        reward_net.eval()  # Change to evaluation mode during Validation.
        i_val = 0  # Iterator used for tensorboard logging
        found_trajectories_list = []
        with torch.no_grad():  # Optimization: No gradients needed for final testing
            for validation_file in tqdm.tqdm(validation_files):
                tic_time_per_scenario = time.perf_counter()
                n_trajectories_val = 1  # no Trajectories needed for validation, but variable must be filled...

                # ---- Creating Environment ----
                # OPTIMIZATION: Cache the entire MDP object
                if validation_file not in mdp_cache:
                    mdp_cache[validation_file] = ReachGraphMDP(
                        initial_state_distribution=0,
                        render_mode="rgb_array",
                        csv_filepath=f"{folderpath_val}{validation_file}",
                    )
                mdp = mdp_cache[validation_file]

                # ---- Using Empty Demonstrations ----
                demonstrations = []  # Dont need demonstrations for validation

                # ---- Validating the Reward Network ----
                maxent_deep_irl = MaximumEntropyDeepIRL(
                    mdp,
                    demonstrations,
                    reward_net,
                    optimizer,
                    iterations=n_trajectories_val,
                    current_epoch=epoch + already_trained_epochs,
                    gamma=discount,
                )

                log_index = (epoch + already_trained_epochs) * len(validation_files) + i_val
                agent_found_expert_traj = maxent_deep_irl.validate()
                found_trajectories_list.append(agent_found_expert_traj)
                writer.add_scalar(
                    f"Validation/Expert_trajectory_Epoch{epoch+already_trained_epochs}",
                    agent_found_expert_traj,
                    log_index,
                )
                writer.add_scalar(
                    "Time/per_scenario_validation", (time.perf_counter() - tic_time_per_scenario), log_index
                )
                writer.add_scalar(
                    "Time/n_states_validation", (time.perf_counter() - tic_time_per_scenario), mdp.n_states
                )

                i_val += 1
        writer.add_scalar(
            "Validation/Percentage_Expert_Trajectory_Found",
            sum(found_trajectories_list) / len(found_trajectories_list),
            epoch + already_trained_epochs,
        )

        # --- Save reward network checkpoint ---
        maxent_deep_irl.save_network_checkpoint(epoch=epoch + already_trained_epochs)

    if epoch == n_epochs - 1:  # after all epochs finished
        # --- Test ---
        reward_net.eval()
        i_test = 0  # Iterator used for tensorboard logging
        found_trajectories_list = []
        with torch.no_grad():  # Optimization: No gradients needed for final testing
            for test_file in tqdm.tqdm(test_files):
                tic_time_per_scenario = time.perf_counter()
                n_trajectories_test = (
                    n_trajectories_val  # no Trajectories needed for test, but variable must be filled...
                )
                # ---- Creating Environment ----
                if test_file not in mdp_cache:
                    mdp_cache[test_file] = ReachGraphMDP(
                        initial_state_distribution=0,
                        render_mode="rgb_array",
                        csv_filepath=f"{folderpath_test}{test_file}",
                    )
                mdp = mdp_cache[test_file]

                # ---- Using Empty Demonstrations ----
                demonstrations = []  # Dont need demonstrations for test

                # ---- Validating the Reward Network ----
                maxent_deep_irl = MaximumEntropyDeepIRL(
                    mdp,
                    demonstrations,
                    reward_net,
                    optimizer,
                    iterations=n_trajectories_test,
                    current_epoch=epoch + already_trained_epochs,
                    gamma=discount,
                )

                agent_found_expert_traj = maxent_deep_irl.validate()
                found_trajectories_list.append(agent_found_expert_traj)

                log_index = (epoch + already_trained_epochs) * len(test_files) + i_test
                writer.add_scalar(
                    f"Test/Expert_trajectory_Epoch{epoch+already_trained_epochs}", agent_found_expert_traj, i_test
                )
                writer.add_scalar("Time/per_scenario_test", (time.perf_counter() - tic_time_per_scenario), log_index)
                writer.add_scalar("Time/n_states_test", (time.perf_counter() - tic_time_per_scenario), mdp.n_states)

                i_test += 1
            writer.add_scalar(
                "Test/Percentage_Expert_Trajectory_Found",
                sum(found_trajectories_list) / len(found_trajectories_list),
                epoch + already_trained_epochs,
            )
    writer.flush()


def create_writer(base_dir=config.LOGDIR, experiment_name=None, run_name=None):
    """
    Create a tensorboard writer for logging.
     base_dir/experiment_name/run_name_timestamp
    :param base_dir: The base directory used for logging
    :param experiment_name: Name of the experiment, defaults FCN_IRL/Transformer_IRL
    :param run_name: Name of the run, defaults to the current time
    :return: a tensorboard SummaryWriter object
    """
    if experiment_name is None:
        if config.USE_TRANSFORMER:
            experiment_name = "Transformer_IRL"
        else:
            experiment_name = "FCN_IRL"
    if run_name is None:
        run_name = f"{config.time_at_computation}_Seed{config.SEED}"
    else:
        run_name = f"{run_name}_{config.time_at_computation}_Seed{config.SEED}"

    log_dir = os.path.join(base_dir, experiment_name, run_name)
    return SummaryWriter(log_dir)


def log_training_metrics(writer, logging_index, metrics):
    """
    Logging relevant tensorboard metrics during training.
        It is expected that 'metrics' contains the following keys: expected_value_difference, losses, rewards, policies
    :param writer: a Tensorboard SummaryWriter object
    :param logging_index: The logging index used for logging
    :param metrics: a dict containing the metrics to log
    :return:
    """
    log_individial_values = False

    expected_value_difference = metrics["expected_value_differences"][-1]  # only take use last iteration of training
    loss = metrics["losses"][-1]  # only take use last iteration of training
    reward_estimation = metrics["rewards"][-1]  # only take use last iteration of training
    # policy = metrics["policies"]

    # print(f"Policy: {policy}")

    # Expected Value Difference
    ## Log mean and std for overview and per-state values
    writer.add_scalar("Metrics/ExpectedValueDiff_mean", expected_value_difference.mean(), logging_index)
    writer.add_scalar("Metrics/ExpectedValueDiff_std", expected_value_difference.std(), logging_index)
    if log_individial_values:
        expected_value_difference_dict = {
            f"state_{i}": expected_value_difference[i] for i in range(len(expected_value_difference))
        }
        writer.add_scalars("Metrics/ExpectedValueDiff", expected_value_difference_dict, logging_index)

    # Loss
    ## Log loss per action in one plot, and mean loss
    if log_individial_values:
        loss_dict = {f"action_{i}": loss[i] for i in range(len(loss))}
        writer.add_scalars("Loss", loss_dict, logging_index)
    writer.add_scalar("Loss/mean", loss.mean(), logging_index)

    # Reward mean, std, and per state values
    writer.add_scalar("Reward/mean", reward_estimation.mean(), logging_index)
    writer.add_scalar("Reward/std", reward_estimation.std(), logging_index)
    if log_individial_values:
        reward_estimation_dict = {f"state_{i}": reward_estimation[i] for i in range(len(reward_estimation))}
        writer.add_scalars("Reward", reward_estimation_dict, logging_index)

    # # Policy entropy (useful metric for exploration)
    # policy_probs = torch.softmax(policy, dim=-1)
    # entropy = -(policy_probs * torch.log(policy_probs + 1e-10)).sum(dim=-1).mean()
    # writer.add_scalar("Policy/entropy", entropy, logging_index)


def log_network_mertrics(writer, neural_net, logging_index):
    """
    An expensive logging metric, used to visualize parameters and gradients of the NN
    :param writer: a Tensorboard SummaryWriter object
    :param neural_net: a pytorch neural network object
    :param logging_index: The logging index used for logging, if done once per epoch, this is the epoch
    """
    # 3. HISTOGRAM LOGGING - Very expensive, do sparingly
    for name, param in neural_net.named_parameters():
        writer.add_histogram(f"Parameters/{name}", param, logging_index)
        if param.grad is not None:
            writer.add_histogram(f"Gradients/{name}", param.grad, logging_index)


def log_reward_comparison(writer, env, predicted_rewards, logging_index):
    """
    Method to compare the true reward and the predicted reward.
        Currently unused, but can be a nice visual tool to identify if the NN is learning properly
    :param writer: a Tensorboard SummaryWriter object
    :param env: The environment used for training
    :param predicted_rewards: Rewards predicted by the NN
    :param logging_index: The logging index used for logging, if done once per epoch, this is the epoch
    """
    # Final Reward compared to true reward
    num_states = env.n_states
    fig, axes = plt.subplots(1, 2)

    im0 = axes[0].imshow(env.reward.reshape(num_states, 1), cmap="hot", interpolation="nearest", aspect="auto")
    axes[0].set_title("Real rewards")
    axes[0].set_xticks([])
    axes[0].set_yticks(range(num_states))
    axes[0].set_ylabel("State")

    im1 = axes[1].imshow(
        predicted_rewards.detach().reshape(num_states, 1),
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

    writer.add_figure("Visualizations/reward_comparison", fig, logging_index)
    plt.close(fig)


if __name__ == "__main__":
    continue_training = False  # Bool if a pretrained network should be trained further NB: Check model path
    if continue_training:
        model_path = "commonroad-reach-flow/data/networks/25.12.23:22:38:05_IRLagent_epoch4_transformer.pth"  # path to pretrained NN
        model, optimizer, trained_epochs = load_network_checkpoint(model_path)
        model.train()  # Ensure NN/model is set to training mode
        main_training_handler(model, optimizer, trained_epochs)
    else:
        main_training_handler()
