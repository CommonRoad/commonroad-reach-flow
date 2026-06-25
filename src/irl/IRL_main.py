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
from torch.utils.tensorboard import SummaryWriter

from irl.dataloader import ScenarioDataLoader
from irl.early_stopping import EarlyStopping, _compute_effective_lr_stats
from irl.environmets.cr_mdp import ReachGraphMDP
from irl.IRL_agent import MaximumEntropyDeepIRL, load_network_checkpoint
from irl.transformer_net import TransformerRewardNetwork
from irl.utils import config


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

    csv_filename_mod = f"{csv_filename[:-4]}_{config.time_at_computation}.csv"  # add identifier, but keep old filename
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
    total_training_start = time.perf_counter()

    train_time_total = 0.0
    validation_time_total = 0.0

    verbose = config.verbose
    verbose_timings = False
    full_training = config.FULL_TRAINING
    writer = create_writer()
    ReachGraphMDP.clear_action_mask_violations()

    # # - Training setup -
    seed = config.SEED
    set_seed(seed)

    n_epochs = config.N_EPOCHS  # This is the number of epochs to be trained (not the total if pretrained)
    n_iterations = config.N_ITERATIONS_PER_SCENARIO
    use_early_stopping = getattr(config, "EARLY_STOPPING", True)
    early_stopping = (
        EarlyStopping(
            patience=getattr(config, "EARLY_STOPPING_PATIENCE", 5),
            min_delta=getattr(config, "EARLY_STOPPING_DELTA", 1e-4),
            mode="max",
        )
        if use_early_stopping
        else None
    )
    optimizer_collapse_threshold = getattr(config, "OPTIMIZER_COLLAPSE_THRESHOLD", 1e-12)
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
    hparams = {
        "full_training": full_training,
        "discount": discount,
        "n_trajectories": n_trajectories,
        "seed": seed,
        "warm_init_V_function": config.USE_WARM_V_INITIALIZATION,
        "use_cached_demonstrations": config.USE_DEMONSTRATION_CACHE,
    }
    if reward_net is None:
        print("No reward network provided, using default")

        if config.USE_TRANSFORMER:
            hparams = {
                **hparams,
                "dim_model": 64,
                "num_heads": 4,
                "num_layers": 2,
                "dim_feedforward": 128,
                "dropout": 0.1,
                "use_positional_encoding": False,
            }

            reward_net = TransformerRewardNetwork(
                num_features=config.N_FEATURES,
                dim_model=hparams["dim_model"],
                num_heads=hparams["num_heads"],
                num_layers=hparams["num_layers"],
                dim_feedforward=hparams["dim_feedforward"],
                dropout=hparams["dropout"],
                use_positional_encoding=hparams["use_positional_encoding"],
            )
        else:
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
    else:
        # extract hparams from the network
        if isinstance(reward_net, TransformerRewardNetwork):
            hparams = {
                **hparams,
                "dim_model": reward_net.dim_model,
                "num_heads": reward_net.num_heads,
                "num_layers": reward_net.num_layers,
                "dim_feedforward": reward_net.dim_feedforward,
                "dropout": reward_net.dropout,
                "use_positional_encoding": reward_net.use_positional_encoding,
            }

    if optimizer is None:
        print("No optimizer provided, using default")
        if isinstance(reward_net, TransformerRewardNetwork):
            hparams["optimizer_lr"] = 1e-3
            hparams["optimizer"] = "Adam"
            optimizer = torch.optim.Adam(reward_net.parameters(), lr=hparams["optimizer_lr"])
        else:
            hparams["optimizer_lr"] = 0.05
            hparams["optimizer"] = "Adagrad"
            optimizer = torch.optim.Adagrad(reward_net.parameters(), lr=hparams["optimizer_lr"])
    else:
        hparams["optimizer_lr"] = optimizer.param_groups
        if isinstance(optimizer, torch.optim.Adam):
            hparams["optimizer"] = "Adam"
        elif isinstance(optimizer, torch.optim.Adagrad):
            hparams["optimizer"] = "Adagrad"

    if verbose_timings:
        print(f"\tReward net setup took {time.perf_counter() - tic:3f} seconds")

    tic = time.perf_counter()
    model_init_time = tic - total_training_start

    # Initialize dataloader
    if full_training:
        # Train on all available scenarios
        dataloader = ScenarioDataLoader(
            enable_cache=True,
            verbose=verbose,
        )
    else:
        # Shorter training with a few hardcoded scenarios
        training_files = [
            "DEU_LocationBLower2-1_216801_T-16950_ConnCompGraph.csv",
            "DEU_LocationBLower2-1_219351_T-19500_ConnCompGraph.csv",
            "DEU_LocationBLower2-1_220101_T-20250_ConnCompGraph.csv",
            "DEU_LocationBLower2-1_221301_T-21450_ConnCompGraph.csv",
            # "DEU_LocationBLower2-1_26301_T-6450_ConnCompGraph.csv",
        ]
        # validation_files = [
        #     "DEU_LocationBLower2-1_24201_T-4350_ConnCompGraph.csv",
        #     "DEU_LocationBUpper2-1_21801_T-1950_ConnCompGraph.csv",
        # ]
        # test_files = [
        #     "DEU_LocationBLower2-1_222651_T-22800_ConnCompGraph.csv",
        #     "DEU_LocationBUpper2-1_211401_T-11550_ConnCompGraph.csv",
        #     "DEU_LocationBUpper2-1_220401_T-20550_ConnCompGraph.csv",
        # ]

        dataloader = ScenarioDataLoader(
            train_files=training_files,
            # val_files=validation_files,
            # test_files=test_files,
            enable_cache=True,
            verbose=verbose,
        )

    if verbose_timings:
        print(f"\tDataloader setup took {time.perf_counter() - tic:3f} seconds")
    dataloader_init_time = time.perf_counter() - tic

    # Get dataset sizes for logging
    dataset_sizes = dataloader.get_sizes()
    hparams = {**hparams, **dataset_sizes}  # Combine hparams with dataset sizes for logging
    print(
        f"Dataloader initialized with {dataset_sizes['train']} train, "
        f"{dataset_sizes['val']} val, {dataset_sizes['test']} test scenarios"
    )

    collapse_counter = 0
    collapse_patience = config.EARLY_STOPPING_PATIENCE

    warm_start_V = {}  # persists across epochs, keyed by scenario index
    for epoch in range(n_epochs):
        epoch_start_tic = time.perf_counter()
        print(f"\n=== Epoch {epoch+already_trained_epochs}/{n_epochs-1+already_trained_epochs} ===")
        # --- Training step ---
        effective_lr_history = []
        i_train = 0  # Iterator used for tensorboard logging
        for scenario_item, demonstrations in dataloader.iterate_train(
            generate_demonstrations_flag=True,
            n_trajectories=n_trajectories,
            discount_factor=discount,
            seed=seed,
            show_progress=True,
        ):
            # reset seed to be independent of demonstration generation or demonstration loading from disk
            set_seed(seed + i_train)

            reward_net.train()  # Ensure the reward network is in training mode
            tic = time.perf_counter()
            tic_time_per_scenario = time.perf_counter()

            mdp = scenario_item.env

            if verbose_timings:
                print(f"\tEnvironment setup (from dataloader) took {time.perf_counter() - tic:3f} seconds")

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
                prev_estimated_V=warm_start_V.get(i_train, None),
            )
            if verbose_timings:
                print(f"\tInitializing IRL Agent took {time.perf_counter() - tic:3f} seconds")
            tic = time.perf_counter()
            training_phase_start = time.perf_counter()
            rewards, metrics, learned_V = maxent_deep_irl.train()
            train_time_total += time.perf_counter() - training_phase_start
            if config.USE_WARM_V_INITIALIZATION:
                warm_start_V[i_train] = learned_V.detach()
                # save value function from now for initialization of MEDIRL in next iteration
                # for faster convergence
                # otherwise it will just stay None and will be initialized as before

            if verbose_timings:
                toc = time.perf_counter()
                print(
                    f"\tTraining for {n_iterations} iterations took {toc - tic:3f} seconds, per iteration: {(toc-tic)/n_iterations:3f} seconds"
                )

            effective_lr_mean, _, _ = _compute_effective_lr_stats(optimizer)
            if effective_lr_mean is not None:
                effective_lr_history.append(effective_lr_mean)

            log_index = (epoch + already_trained_epochs) * dataset_sizes["train"] + i_train
            writer.add_scalar("Reward/mean", rewards.mean(), log_index)
            writer.add_scalar("Reward/std", rewards.std(), log_index)
            writer.add_scalar("Time/per_scenario_training", (time.perf_counter() - tic_time_per_scenario), log_index)
            writer.add_scalar("Time/n_states_training", (time.perf_counter() - tic_time_per_scenario), mdp.n_states)
            writer.add_scalar("Time/VI_Taken_Iterations", metrics.pop("taken_iterations"), log_index)
            log_training_metrics(writer, log_index, metrics, reward_net, optimizer)

            if verbose:
                print(f"\tReal reward: {mdp.reward}")
                print(f"\tEstimated reward: {rewards}")
                print("-" * 80)

            i_train += 1

        if epoch == 0 and config.USE_DEMONSTRATION_CACHE:
            # only write violations if we actually generated demonstrations
            # we only generate the demostrations in the first epoch and then reuse them in the later epochs
            # therefore we can already log the action mask validation errors after epoch 0, as they are only thrown here
            log_action_mask_violations(writer, global_step=already_trained_epochs)

        # --- Validation ---
        reward_net.eval()  # Change to evaluation mode during Validation.
        i_val = 0  # Iterator used for tensorboard logging
        found_trajectories_list = []
        maxent_deep_irl_val = None  # Store last validator for checkpoint saving
        validation_phase_start = time.perf_counter()
        with torch.no_grad():  # Optimization: No gradients needed for final testing
            for scenario_item in dataloader.iterate_val(show_progress=True):
                tic_time_per_scenario = time.perf_counter()
                n_trajectories_val = 1  # no Trajectories needed for validation, but variable must be filled...

                mdp = scenario_item.env
                demonstrations = []  # Dont need demonstrations for validation

                # ---- Validating the Reward Network ----
                maxent_deep_irl_val = MaximumEntropyDeepIRL(
                    mdp,
                    demonstrations,
                    reward_net,
                    optimizer,
                    iterations=n_trajectories_val,
                    current_epoch=epoch + already_trained_epochs,
                    gamma=discount,
                )

                log_index = (epoch + already_trained_epochs) * dataset_sizes["val"] + i_val
                agent_found_expert_traj = maxent_deep_irl_val.validate()
                found_trajectories_list.append(agent_found_expert_traj)
                validation_time_total += time.perf_counter() - validation_phase_start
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
            sum(found_trajectories_list) / len(found_trajectories_list) if found_trajectories_list else 0,
            epoch + already_trained_epochs,
        )
        if use_early_stopping:
            validation_score = (
                sum(found_trajectories_list) / len(found_trajectories_list) if found_trajectories_list else 0
            )
            is_best_epoch = early_stopping.step(validation_score, epoch + already_trained_epochs, reward_net)
            writer.add_scalar(
                "EarlyStopping/best_validation_score", early_stopping.best_score, epoch + already_trained_epochs
            )
            writer.add_scalar("EarlyStopping/patience_counter", early_stopping.counter, epoch + already_trained_epochs)
            writer.add_scalar("EarlyStopping/is_best_epoch", int(is_best_epoch), epoch + already_trained_epochs)
            writer.add_scalar(
                "EarlyStopping/should_stop", int(early_stopping.should_stop), epoch + already_trained_epochs
            )
        writer.add_scalar("Time/Epoch_time", time.perf_counter() - epoch_start_tic, epoch)

        # --- Save reward network checkpoint ---
        if maxent_deep_irl_val is not None:
            maxent_deep_irl_val.save_network_checkpoint(epoch=epoch + already_trained_epochs)

        if effective_lr_history:
            # for effective lr we take a look over all lrs over the whole epoch to prevent us from early stopping at just a spike
            epoch_median_lr = numpy.median(effective_lr_history)
            optimizer_collapsed = epoch_median_lr < optimizer_collapse_threshold

        writer.add_scalar(
            "Optimizer/effective_lr_collapsed",
            int(optimizer_collapsed),
            epoch + already_trained_epochs,
        )
        if optimizer_collapsed:
            collapse_counter += 1
            if collapse_counter >= collapse_patience and config.EARLY_STOPPING_ON_OPT_COLLAPSE:
                break
        else:
            collapse_counter = 0

        if use_early_stopping and early_stopping.should_stop:
            print(
                f"Early stopping triggered at epoch {epoch + already_trained_epochs}. "
                f"Best validation score {early_stopping.best_score:.6f} at epoch {early_stopping.best_epoch}."
            )
            break

    if use_early_stopping and early_stopping.best_state_dict is not None:
        reward_net = early_stopping.load_best(reward_net)
        print(
            f"Loaded best model from epoch {early_stopping.best_epoch} "
            f"with validation score {early_stopping.best_score:.6f} before test evaluation."
        )

    # --- Test (after all epochs) ---
    test_phase_start = time.perf_counter()
    reward_net.eval()
    i_test = 0  # Iterator used for tensorboard logging
    found_trajectories_list = []
    with torch.no_grad():  # Optimization: No gradients needed for final testing
        for scenario_item in dataloader.iterate_test(show_progress=True):
            tic_time_per_scenario = time.perf_counter()
            n_trajectories_test = 1  # no Trajectories needed for test, but variable must be filled...

            mdp = scenario_item.env
            demonstrations = []  # Dont need demonstrations for test

            # ---- Validating the Reward Network ----
            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                iterations=n_trajectories_test,
                current_epoch=n_epochs - 1 + already_trained_epochs,
                gamma=discount,
            )

            agent_found_expert_traj = maxent_deep_irl.validate()
            found_trajectories_list.append(agent_found_expert_traj)

            log_index = (n_epochs - 1 + already_trained_epochs) * dataset_sizes["test"] + i_test
            writer.add_scalar(
                f"Test/Expert_trajectory_Epoch{n_epochs - 1 + already_trained_epochs}", agent_found_expert_traj, i_test
            )
            writer.add_scalar("Time/per_scenario_test", (time.perf_counter() - tic_time_per_scenario), log_index)
            writer.add_scalar("Time/n_states_test", (time.perf_counter() - tic_time_per_scenario), mdp.n_states)

            i_test += 1

        # time logging for tensorboard
        test_time_total = time.perf_counter() - test_phase_start
        total_runtime = time.perf_counter() - total_training_start
        hparams.update(
            {
                "runtime_total_sec": total_runtime,
                "runtime_model_init": model_init_time,
                "runtime_dataloader_init": dataloader_init_time,
                "runtime_training_sec": train_time_total,
                "runtime_validation_sec": validation_time_total,
                "runtime_test_sec": test_time_total,
                "runtime_total_min": total_runtime / 60,
            }
        )

        expert_percentage = sum(found_trajectories_list) / len(found_trajectories_list)
        print(f"Test/Percentage_Expert_Trajectory_Found: {expert_percentage}")
        writer.add_scalar(
            "Test/Percentage_Expert_Trajectory_Found",
            expert_percentage,
            n_epochs - 1 + already_trained_epochs,
        )
        # write params with test metrics for easier comparison in the end
        writer.add_hparams(
            hparams, metric_dict={"Test/Percentage_Expert_Trajectory_Found": expert_percentage}
        )  # Log hyperparameters to tensorboard for tracking and comparison

    writer.flush()


def run_test_only(model_path, run_name=None):
    """
    Load a specific reward network checkpoint from disk and run the test evaluation
    on it, without any further training.

    :param model_path: Path to the saved network checkpoint (.pth file)
    :param run_name: Optional name for the tensorboard run. Defaults to a name based
                      on the loaded checkpoint's epoch.
    :return: expert_percentage (float) - fraction of test scenarios where the agent
             found the expert trajectory under the loaded reward network
    """
    verbose = config.verbose

    # -- Load the network and optimizer from checkpoint --
    reward_net, optimizer, trained_epochs = load_network_checkpoint(model_path)
    reward_net.eval()  # Ensure evaluation mode

    # -- Setup --
    seed = config.SEED
    set_seed(seed)
    discount = config.DISCOUNT_FACTOR

    if run_name is None:
        run_name = f"TestOnly_{model_path}_epoch{trained_epochs}"
    writer = create_writer(run_name=run_name)

    hparams = {
        "model_path": str(model_path),
        "loaded_trained_epochs": trained_epochs,
        "discount": discount,
        "seed": seed,
    }
    if isinstance(reward_net, TransformerRewardNetwork):
        hparams.update(
            {
                "dim_model": reward_net.d_model,
                "num_heads": reward_net.n_heads,
                "num_layers": reward_net.n_layers,
                "dim_feedforward": reward_net.d_feedforward,
                "dropout": reward_net.dropout,
                "use_positional_encoding": reward_net.use_positional_encoding,
            }
        )

    # -- Dataloader setup (same as in main_training_handler) --
    dataloader = ScenarioDataLoader(enable_cache=True, verbose=verbose)
    dataset_sizes = dataloader.get_sizes()
    hparams = {**hparams, **dataset_sizes}
    if verbose:
        print(f"Dataloader initialized with {dataset_sizes['test']} test scenarios")

    # --- Test ---
    test_phase_start = time.perf_counter()
    i_test = 0
    found_trajectories_list = []
    with torch.no_grad():  # No gradients needed for testing
        for scenario_item in dataloader.iterate_test(show_progress=True):
            tic_time_per_scenario = time.perf_counter()
            n_trajectories_test = 1  # no trajectories needed for test, but variable must be filled...

            mdp = scenario_item.env
            demonstrations = []  # Don't need demonstrations for test

            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                iterations=n_trajectories_test,
                current_epoch=trained_epochs,
                gamma=discount,
            )

            agent_found_expert_traj = maxent_deep_irl.validate()
            found_trajectories_list.append(agent_found_expert_traj)

            log_index = trained_epochs * dataset_sizes["test"] + i_test
            writer.add_scalar(f"Test/Expert_trajectory_Epoch{trained_epochs}", agent_found_expert_traj, i_test)
            writer.add_scalar("Time/per_scenario_test", (time.perf_counter() - tic_time_per_scenario), log_index)
            writer.add_scalar("Time/n_states_test", (time.perf_counter() - tic_time_per_scenario), mdp.n_states)

            i_test += 1

    test_time_total = time.perf_counter() - test_phase_start
    expert_percentage = sum(found_trajectories_list) / len(found_trajectories_list)
    print(f"Test/Percentage_Expert_Trajectory_Found: {expert_percentage}")
    writer.add_scalar("Test/Percentage_Expert_Trajectory_Found", expert_percentage, trained_epochs)

    hparams["runtime_test_sec"] = test_time_total
    writer.add_hparams(hparams, metric_dict={"Test/Percentage_Expert_Trajectory_Found": expert_percentage})

    writer.flush()
    return expert_percentage


def log_action_mask_violations(writer, global_step=0):
    """
    Log scenarios with masked-action violations from ReachGraphMDP to TensorBoard.
    """
    scenarios_with_violations = ReachGraphMDP.get_action_mask_violation_scenarios()
    writer.add_scalar("Validation/action_mask_violation_scenarios", len(scenarios_with_violations), global_step)
    writer.add_text(
        "Validation/action_mask_violations", ReachGraphMDP.format_action_mask_violations_report(), global_step
    )


def get_git_commit_hash(short=True):
    """Return the current git commit hash or 'unknown' if not in a git repo."""
    import subprocess

    env_hash = os.environ.get("GIT_COMMIT_HASH")
    if env_hash and env_hash != "unknown":
        return env_hash[:7] if short else env_hash

    try:
        args = ["git", "rev-parse"]
        if short:
            args.append("--short")
        args.append("HEAD")

        return subprocess.check_output(
            args,
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
    except subprocess.CalledProcessError:
        return "no_commit"
    except FileNotFoundError:
        return "no_git"


def create_writer(base_dir=config.LOGDIR, experiment_name=None, run_name=None):
    """
    Create a tensorboard writer for logging.
     base_dir/experiment_name/run_name_timestamp
    """
    if experiment_name is None:
        experiment_name = "Transformer_IRL" if config.USE_TRANSFORMER else "FCN_IRL"

    git_hash = get_git_commit_hash()

    suffix = (
        f"{config.time_at_computation}"
        f"_Seed{config.SEED}"
        # f"_HISTORY_{config.USE_HISTORY_AUGMENTED_MDP}"
        # f"_DEPTH_{config.HISTORY_AUGMENTED_DEPTH}"
        f"_GIT_{git_hash}"
    )

    if run_name is None:
        run_name = suffix
    else:
        run_name = f"{run_name}_{suffix}"

    log_dir = os.path.join(base_dir, experiment_name, run_name)
    print(f"Logging to {os.path.abspath(log_dir)}")
    return SummaryWriter(log_dir)


def log_training_metrics(writer, logging_index, metrics, reward_net=None, optimizer=None):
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
    writer.add_scalar("Reward/min", numpy.min(reward_estimation), logging_index)
    writer.add_scalar("Reward/max", numpy.max(reward_estimation), logging_index)
    writer.add_scalar("Reward/range", numpy.max(reward_estimation) - numpy.min(reward_estimation), logging_index)
    if log_individial_values:
        reward_estimation_dict = {f"state_{i}": reward_estimation[i] for i in range(len(reward_estimation))}
        writer.add_scalars("Reward", reward_estimation_dict, logging_index)

    loss_means = [numpy.mean(loss) for loss in metrics["losses"]]
    writer.add_scalar("Loss/first_iter_mean", loss_means[0], logging_index)
    writer.add_scalar("Loss/last_iter_mean", loss_means[-1], logging_index)
    writer.add_scalar("Loss/delta_first_to_last", loss_means[0] - loss_means[-1], logging_index)
    writer.add_scalar("Loss/std_across_iters", numpy.std(loss_means), logging_index)

    evd_means = [numpy.mean(evd) for evd in metrics["expected_value_differences"]]
    writer.add_scalar("Metrics/ExpectedValueDiff_first_iter", evd_means[0], logging_index)
    writer.add_scalar("Metrics/ExpectedValueDiff_last_iter", evd_means[-1], logging_index)
    writer.add_scalar("Metrics/ExpectedValueDiff_delta", evd_means[0] - evd_means[-1], logging_index)

    if reward_net is not None and optimizer is not None:
        grad_norms = [p.grad.norm().item() for p in reward_net.parameters() if p.grad is not None]
        if grad_norms:
            writer.add_scalar("Gradients/grad_norm_sum", sum(grad_norms), logging_index)
            writer.add_scalar("Gradients/grad_norm_mean", numpy.mean(grad_norms), logging_index)
            writer.add_scalar("Gradients/grad_norm_max", max(grad_norms), logging_index)

        if metrics.get("grad_norms"):
            writer.add_scalar("Gradients/grad_norm_sum_first_iter", metrics["grad_norms"][0], logging_index)
            writer.add_scalar("Gradients/grad_norm_sum_last_iter", metrics["grad_norms"][-1], logging_index)
            writer.add_scalar(
                "Gradients/grad_norm_sum_mean_over_iters", numpy.mean(metrics["grad_norms"]), logging_index
            )

        if metrics.get("loss_gradient_norms"):
            writer.add_scalar("Gradients/loss_gradient_norm_last", metrics["loss_gradient_norms"][-1], logging_index)
            writer.add_scalar(
                "Gradients/loss_gradient_norm_mean", numpy.mean(metrics["loss_gradient_norms"]), logging_index
            )

        if metrics.get("weight_update_norms"):
            writer.add_scalar("Metrics/weight_update_norm_last", metrics["weight_update_norms"][-1], logging_index)
            writer.add_scalar(
                "Metrics/weight_update_norm_mean", numpy.mean(metrics["weight_update_norms"]), logging_index
            )

        param_norms = [p.norm().item() for p in reward_net.parameters()]
        writer.add_scalar("Parameters/param_norm_sum", sum(param_norms), logging_index)

        writer.add_scalar("Optimizer/optimizer_lr", optimizer.param_groups[0]["lr"], logging_index)
        effective_lr_mean, effective_lr_min, effective_lr_max = _compute_effective_lr_stats(optimizer)
        if effective_lr_mean is not None:
            writer.add_scalar("Optimizer/effective_lr_mean", effective_lr_mean, logging_index)
            writer.add_scalar("Optimizer/effective_lr_min", effective_lr_min, logging_index)
            writer.add_scalar("Optimizer/effective_lr_max", effective_lr_max, logging_index)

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
    test_only = config.test_only

    if test_only:
        model_path = f"../../{config.model_path}"
        run_test_only(model_path)
    elif continue_training:
        model_path = "commonroad-reach-flow/data/networks/25.12.23:22:38:05_IRLagent_epoch4_transformer.pth"  # path to pretrained NN
        model, optimizer, trained_epochs = load_network_checkpoint(model_path)
        model.train()  # Ensure NN/model is set to training mode
        main_training_handler(model, optimizer, trained_epochs)
    else:
        main_training_handler()
