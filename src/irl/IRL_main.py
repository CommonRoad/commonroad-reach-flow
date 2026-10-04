"""
Cloned from https://github.com/G-Lauz/maxent_deep_irl/tree/99d84511314024732d47cf288d49a0b88627eee9 on 17.10.25
Then modified by Joakim Vik Haukedal
"""

import os
import random
import re
import time
from collections import OrderedDict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy
import torch
from torch.utils.tensorboard import SummaryWriter

import mlflow
from irl.dataloader import ScenarioDataLoader
from irl.dataloader.mlflow_datasource import LocalFileSystemDatasetSource
from irl.early_stopping import EarlyStopping, _compute_effective_lr_stats, _compute_effective_lr_stats_by_group
from irl.environmets.cr_mdp import ReachGraphMDP
from irl.environmets.history_augmented_mdp import reward_input_dim
from irl.IRL_agent import MaximumEntropyDeepIRL, _is_history_param, load_network_checkpoint
from irl.transformer_net import TransformerRewardNetwork
from irl.utils import config
from irl.utils.dataset_insights import (
    _count_corridors_from_dataframe,
    _format_corridor_summary,
    _scenario_name_from_parquet_path,
    _summarize_corridor_counts,
)
from mlflow.data.dataset import Dataset


def set_seed(seed):
    torch.manual_seed(seed)
    torch.backends.cudnn.deterministic = True
    torch.backends.cudnn.benchmark = False
    numpy.random.seed(seed)


# ── Environment / provenance helpers ─────────────────────────────────────────


def get_git_commit_hash(short=True):
    """Return the git commit hash, preferring the build-time env var."""
    import subprocess

    env_hash = os.environ.get("GIT_COMMIT_HASH")
    if env_hash and env_hash != "unknown":
        return env_hash[:7] if short else env_hash

    try:
        args = ["git", "rev-parse"]
        if short:
            args.append("--short")
        args.append("HEAD")
        return subprocess.check_output(args, stderr=subprocess.DEVNULL, text=True).strip()
    except subprocess.CalledProcessError:
        return "no_commit"
    except FileNotFoundError:
        return "no_git"


def get_git_info(field: str) -> str:
    """
    Return git metadata with optional environment-variable override.

    Args:
        field: "branch" or "commit_message"
    """
    import subprocess

    if field not in ["branch", "commit_message"]:
        return "unknown"

    env_map = {
        "branch": "GIT_BRANCH",
        "commit_message": "GIT_COMMIT_MESSAGE",
    }

    cmd_map = {
        "branch": ["git", "rev-parse", "--abbrev-ref", "HEAD"],
        "commit_message": ["git", "log", "-1", "--pretty=%B"],
    }

    env_value = os.environ.get(env_map[field])
    if env_value and env_value != "unknown":
        return env_value

    try:
        value = subprocess.check_output(
            cmd_map[field],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()

        if field == "commit_message":
            value = " ".join(value.split())  # normalize whitespace

        return value

    except Exception:
        return "unknown"


def get_docker_image_tag() -> str:
    """
    Return the Docker image tag baked in at build time via the IMAGE_TAG env var.
    Falls back to 'not-in-docker' when running outside a container so the rest
    of the code can call this unconditionally without branching.
    """
    return os.environ.get("IMAGE_TAG", "not-in-docker")


def _collect_run_tags() -> dict:
    """Gather provenance + config values that should be attached to every MLflow run."""
    tags = {
        # ── provenance ────────────────────────────────────────────────────────
        "git.commit_short": get_git_commit_hash(short=True),
        "git.commit_full": get_git_commit_hash(short=False),
        "git.commit_message": get_git_info("commit_message"),
        "git.branch": get_git_info("branch"),
        "docker.image_tag": get_docker_image_tag(),
        # ── training config ───────────────────────────────────────────────────
        "config.N_EPOCHS": str(config.N_EPOCHS),
        "config.N_ITERATIONS_PER_SCENARIO": str(config.N_ITERATIONS_PER_SCENARIO),
        "config.LR": str(config.LR),
        "config.LR_SCHEDULER": str(config.USE_LR_SCHEDULER),
        "config.LR_SCHEDULER_WARMUP": str(config.USE_LR_SCHEDULER_WARMUP),
        "config.USE_WARM_V_INITIALIZATION": str(config.USE_WARM_V_INITIALIZATION),
        "config.USE_WARM_V_INITIALIZATION_ACROSS_EPOCHS": str(config.USE_WARM_V_INITIALIZATION_ACROSS_EPOCHS),
        "config.EARLY_STOPPING_ON_OPT_COLLAPSE": str(getattr(config, "EARLY_STOPPING_ON_OPT_COLLAPSE", False)),
        "config.SEED": str(config.SEED),
        "config.DISCOUNT_FACTOR": str(config.DISCOUNT_FACTOR),
        "config.USE_TRANSFORMER": str(config.USE_TRANSFORMER),
        "config.FULL_TRAINING": str(config.FULL_TRAINING),
        # ── data paths ────────────────────────────────────────────────────────
        "data.base_folder": str(getattr(config, "base", "unknown")),
        "data.data_fraction": str(getattr(config, "data_fraction", "unknown")),
    }
    return tags


# ── Writer / MLflow setup ─────────────────────────────────────────────────────
def create_writer(
    tensorboard_base_dir=config.LOGDIR,
    mlflow_base_dir=config.MLFLOW_DIR,
    experiment_name=None,
    run_name=None,
    use_mlflow=True,
):
    """
    Create a TensorBoard SummaryWriter *and* start an MLflow run.
    Both are keyed to the same run_name so results are easy to correlate.

    The active MLflow run is left open so callers can keep logging into it;
    call  mlflow.end_run()  when the training/test loop finishes.
    """

    if experiment_name is None:
        experiment_name = "Transformer_IRL" if config.USE_TRANSFORMER else "FCN_IRL"

    # ── Determine Next Experiment Number ─────────────────────────────────────
    exp_dir = os.path.join(tensorboard_base_dir, experiment_name)
    next_exp_num = int(
        config.EXPERIMENT_NUMBER
    )  # start with the number set in config, will only be used if there is no experiment with a number yet

    if (not config.FORCE_EXPERIMENT_NUMBER) and os.path.exists(exp_dir):
        existing_nums = []
        # Look for directories/files starting with exactly 4 digits followed by an underscore
        pattern = re.compile(r"^(\d{4})_")

        for name in os.listdir(exp_dir):
            match = pattern.match(name)
            if match:
                existing_nums.append(int(match.group(1)))

        if existing_nums:
            next_exp_num = max(existing_nums) + 1

    # Format as a 4-digit zero-padded string (e.g., 0001, 0012)
    exp_prefix = f"{next_exp_num:04d}"
    config.EXPERIMENT_NUMBER = exp_prefix  # needed for usage later on when saving network

    # ── Build the Run Name ───────────────────────────────────────────────────
    git_hash = get_git_commit_hash()
    suffix = f"{config.time_at_computation}" f"_Seed{config.SEED}" f"_GIT_{git_hash}"
    if config.USE_HISTORY_AUGMENTED_MDP and config.USE_SCENARIO_AND_HISTORY_ENCODING:
        suffix += "_HISTORY_True_DEPTH_" + str(config.HISTORY_AUGMENTED_DEPTH)

    base_run_name = f"{run_name}_{suffix}" if run_name else suffix

    # Prepend the experiment number to the final run name
    if run_name is not None and "TestOnly" in run_name:
        # if it is a test run, dont use an experiment number for it
        run_name = f"{base_run_name}"
    else:
        run_name = f"{exp_prefix}_{base_run_name}"

    # ── TensorBoard ──────────────────────────────────────────────────────────
    log_dir = os.path.join(exp_dir, run_name)
    print(f"Logging to {os.path.abspath(log_dir)}")
    writer = SummaryWriter(log_dir)

    if use_mlflow:
        # ── MLflow ───────────────────────────────────────────────────────────────
        if config.MLFLOW_EXTERNAL_TRACKING:
            mlflow_tracking_uri = getattr(config, "MLFLOW_EXTERNAL_TRACKING_URI", f"file:{mlflow_base_dir}")
        else:
            mlflow_tracking_uri = f"file:{mlflow_base_dir}"
        mlflow.set_tracking_uri(mlflow_tracking_uri)
        mlflow.set_experiment(experiment_name)
        mlflow.start_run(run_name=run_name, tags=_collect_run_tags())
        mlflow.log_param("tensorboard_log_dir", os.path.abspath(log_dir))

    return writer


def mlflow_dataset_get_digest(data_source: LocalFileSystemDatasetSource) -> str:
    import hashlib

    h = hashlib.sha256()

    all_folders = data_source.train_folders + data_source.val_folders + data_source.test_folders

    for folder in all_folders:
        if not folder.exists():
            continue

        for file in sorted(folder.rglob("*")):
            if file.is_file():
                h.update(str(file.relative_to(folder)).encode())

    return h.hexdigest()


# ── Main training loop ────────────────────────────────────────────────────────


def main_training_handler(reward_net=None, optimizer=None, already_trained_epochs=0):
    tic = time.perf_counter()
    total_training_start = time.perf_counter()

    train_time_total = 0.0
    validation_time_total = 0.0

    verbose = config.verbose
    verbose_timings = False
    full_training = config.FULL_TRAINING
    writer = create_writer()  # also opens an MLflow run
    ReachGraphMDP.clear_action_mask_violations()

    seed = config.SEED
    set_seed(seed)

    n_epochs = config.N_EPOCHS
    n_iterations = config.N_ITERATIONS_PER_SCENARIO
    use_early_stopping = getattr(config, "EARLY_STOPPING", True)
    # Always instantiate so best-model tracking works regardless of early stopping.
    # The should_stop flag is only consulted when use_early_stopping=True.
    early_stopping = EarlyStopping(
        patience=getattr(config, "EARLY_STOPPING_PATIENCE", 5),
        min_delta=getattr(config, "EARLY_STOPPING_DELTA", 1e-4),
        mode="max",
    )
    optimizer_collapse_threshold = getattr(config, "OPTIMIZER_COLLAPSE_THRESHOLD", 1e-12)
    if already_trained_epochs == 0:
        print("Starting new training run")
    else:
        already_trained_epochs += 1
        print(
            f"Resuming training run, already trained for {already_trained_epochs} epochs, "
            f"will train for {n_epochs} more epochs"
        )

    discount = config.DISCOUNT_FACTOR
    n_trajectories = config.N_TRAJECTORIES

    if verbose_timings:
        print(f"\tInitialization took {time.perf_counter() - tic:3f} seconds")

    # ── Dataloader ───────────────────────────────────────────────────────────
    if full_training:
        dataloader = ScenarioDataLoader(enable_cache=True, verbose=verbose)
    else:
        training_files = [
            "DEU_LocationBLower2-1_216801_T-16950_ConnCompGraph.csv",
            "DEU_LocationBLower2-1_219351_T-19500_ConnCompGraph.csv",
            "DEU_LocationBLower2-1_220101_T-20250_ConnCompGraph.csv",
            "DEU_LocationBLower2-1_221301_T-21450_ConnCompGraph.csv",
        ]
        dataloader = ScenarioDataLoader(
            train_files=training_files,
            enable_cache=True,
            verbose=verbose,
        )

    if verbose_timings:
        print(f"\tDataloader setup took {time.perf_counter() - tic:3f} seconds")
    dataloader_init_time = time.perf_counter() - tic

    dataset_sizes = dataloader.get_sizes()
    hparams = dataset_sizes
    print(
        f"Dataloader initialized with {dataset_sizes['train']} train, "
        f"{dataset_sizes['val']} val, {dataset_sizes['test']} test scenarios"
    )

    datasource = LocalFileSystemDatasetSource(
        dataset_names=[Path(p.rstrip("/")).name for p in config.folder_path_DF],
        train_folders=config.folder_path_DF_train,
        val_folders=config.folder_path_DF_val,
        test_folders=config.folder_path_DF_test,
        data_fractions=config.data_fraction,
    )
    dataset = Dataset(datasource, datasource.uri, digest=mlflow_dataset_get_digest(datasource))
    mlflow.log_input(dataset)

    # ── Reward network setup ─────────────────────────────────────────────────
    tic = time.perf_counter()
    hparams = {
        **hparams,
        "full_training": full_training,
        "discount": discount,
        "n_trajectories": n_trajectories,
        "seed": seed,
        "warm_init_V_function": config.USE_WARM_V_INITIALIZATION,
        "warm_init_V_function_across_epochs": config.USE_WARM_V_INITIALIZATION_ACROSS_EPOCHS,
        "use_cached_demonstrations": config.USE_DEMONSTRATION_CACHE,
        "lr": config.LR,
        "use_lr_scheduler": config.USE_LR_SCHEDULER,
        "lr_min": config.LR / config.LR_MIN_FACTOR,
        "use_lr_warmup": config.USE_LR_SCHEDULER_WARMUP,
        "lr_warmup_percentage": config.LR_SCHEDULER_WARMUP,
        "use_history_augmented_mdp": getattr(config, "USE_HISTORY_AUGMENTED_MDP", False)
        and getattr(config, "USE_SCENARIO_AND_HISTORY_ENCODING", False),
        "use_history_and_scenario_encoder": getattr(config, "USE_SCENARIO_AND_HISTORY_ENCODING", False),
        "curriculum_training": getattr(config, "CURRICULUM_TRAINING", False),
        "curriculum_total_epochs": getattr(config, "CURRICULUM_TOTAL_EPOCHS", None),
        "curriculum_easy_floow": getattr(config, "CURRICULUM_EASY_FLOOR", False),
    }
    if config.USE_HISTORY_AUGMENTED_MDP and config.USE_SCENARIO_AND_HISTORY_ENCODING:
        hparams["history_depth"] = config.HISTORY_AUGMENTED_DEPTH
    input_dim = reward_input_dim()
    if reward_net is None:
        hparams, reward_net = initialize_reward_network(dataloader, hparams, input_dim)
    else:
        if isinstance(reward_net, TransformerRewardNetwork):
            hparams = {
                **hparams,
                "dim_model": reward_net.d_model,
                "num_heads": reward_net.n_heads,
                "num_layers": reward_net.n_layers,
                "dim_feedforward": reward_net.d_feedforward,
                "dropout": reward_net.dropout,
                "use_positional_encoding": reward_net.use_positional_encoding,
                "coord_dim": reward_net.coord_dim,
                "marking_dim": reward_net.marking_dim,
                "obstacle_type_dim": reward_net.obstacle_type_dim,
                "obstacle_shape_dim": reward_net.obstacle_shape_dim,
                "obstacle_state_dim": reward_net.obstacle_state_dim,
                "planning_problem_initial_state_dim": reward_net.planning_problem_initial_state_dim,
            }

    if optimizer is None:
        print("No optimizer provided, using default")
        if isinstance(reward_net, TransformerRewardNetwork):
            hparams["optimizer_lr"] = config.LR
            hparams["optimizer"] = "Adam"
            optimizer = torch.optim.Adam(reward_net.parameters(), lr=hparams["optimizer_lr"])
        else:
            hparams["optimizer_lr"] = config.LR
            hparams["optimizer"] = "Adagrad"
            optimizer = torch.optim.Adagrad(reward_net.parameters(), lr=hparams["optimizer_lr"])
    else:
        hparams["optimizer_lr"] = optimizer.param_groups[0]["initial_lr"]
        hparams["optimizer"] = (
            "Adam"
            if isinstance(optimizer, torch.optim.Adam)
            else "Adagrad"
            if isinstance(optimizer, torch.optim.Adagrad)
            else "unknown"
        )

    scheduler = None
    if config.USE_LR_SCHEDULER:
        iterations_max = config.N_EPOCHS * dataset_sizes["train"]

        assert config.LR_SCHEDULER_WARMUP >= 0 and config.LR_SCHEDULER_WARMUP <= 1
        milestone_warmup_finished = int(iterations_max * config.LR_SCHEDULER_WARMUP)

        cosine = torch.optim.lr_scheduler.CosineAnnealingLR(
            optimizer, T_max=iterations_max, eta_min=config.LR / config.LR_MIN_FACTOR
        )

        if config.USE_LR_SCHEDULER_WARMUP:
            warmup = torch.optim.lr_scheduler.LinearLR(
                optimizer, start_factor=config.LR, total_iters=milestone_warmup_finished
            )
            scheduler = torch.optim.lr_scheduler.SequentialLR(
                optimizer,
                schedulers=[warmup, cosine],
                milestones=[milestone_warmup_finished],
            )
        else:
            scheduler = cosine

    if verbose_timings:
        print(f"\tReward net setup took {time.perf_counter() - tic:3f} seconds")

    tic = time.perf_counter()
    model_init_time = tic - total_training_start

    # Log everything we know so far to MLflow
    mlflow.log_params(hparams)
    mlflow.log_params(
        {
            "dataset.n_train": dataset_sizes["train"],
            "dataset.n_val": dataset_sizes["val"],
            "dataset.n_test": dataset_sizes["test"],
        }
    )

    collapse_counter = 0
    collapse_patience = config.EARLY_STOPPING_PATIENCE

    # ── Training ─────────────────────────────────────────────────────────────
    warm_start_V = {}
    optimizer_collapsed = False  # initialise so the writer.add_scalar below is always safe
    for epoch in range(n_epochs):
        epoch_start_tic = time.perf_counter()
        print(f"\n=== Epoch {epoch+already_trained_epochs}/{n_epochs-1+already_trained_epochs} ===")

        effective_lr_history = []
        i_train = 0
        for scenario_item, demonstrations in dataloader.iterate_train(
            generate_demonstrations_flag=True,
            n_trajectories=n_trajectories,
            discount_factor=discount,
            seed=seed,
            show_progress=True,
            shuffle=True,
            epoch=epoch + already_trained_epochs,
            curriculum=config.CURRICULUM_TRAINING,
            curriculum_total_epochs=config.CURRICULUM_TOTAL_EPOCHS,
            curriculum_easy_floor=config.CURRICULUM_EASY_FLOOR,
            tensorboard_writer=writer,
        ):
            set_seed(seed + i_train)
            reward_net.train()
            tic_time_per_scenario = time.perf_counter()
            mdp = scenario_item.env

            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                scheduler,
                iterations=n_iterations,
                current_epoch=epoch + already_trained_epochs,
                gamma=discount,
                prev_estimated_V=warm_start_V.get(i_train, None),
            )
            training_phase_start = time.perf_counter()
            try:
                rewards, metrics, learned_V = maxent_deep_irl.train()
            except RuntimeError as e:
                print(
                    f"\t[SKIPPED] scenario {i_train} (epoch {epoch + already_trained_epochs}) "
                    f"failed with non-finite values: {e}"
                )
                writer.add_scalar(
                    "Training/scenario_skipped", 1, (epoch + already_trained_epochs) * dataset_sizes["train"] + i_train
                )

                # Safety net: confirm reward_net weights are still finite.
                # If they're NOT, the corruption already happened before the raise
                # (e.g. inside a previous, un-guarded backward/step), and skipping
                # here won't save you -- you'd need to stop training and fix upstream.
                bad_params = [n for n, p in reward_net.named_parameters() if not torch.isfinite(p).all()]
                if bad_params:
                    raise RuntimeError(
                        f"reward_net weights are already non-finite in {bad_params} after "
                        f"scenario {i_train} — the guard inside train() came too late. "
                        "This must be fixed at the backward/step level, not by skipping scenarios."
                    )

                i_train += 1
                continue
            train_time_total += time.perf_counter() - training_phase_start
            if config.USE_WARM_V_INITIALIZATION and config.USE_WARM_V_INITIALIZATION_ACROSS_EPOCHS:
                warm_start_V[scenario_item] = learned_V.detach()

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
            log_action_mask_violations(writer, global_step=already_trained_epochs)

        # ── Validation ───────────────────────────────────────────────────────
        reward_net.eval()
        i_val = 0
        skipped_val_scenarios = 0
        found_trajectories_list = []
        distance_scores = []
        first_to_reach_list = []
        branch_point_accuracy_list = []
        maxent_deep_irl_val = None
        validation_phase_start = time.perf_counter()
        with torch.no_grad():  # Optimization: No gradients needed for final testing
            for scenario_item in dataloader.iterate_val(show_progress=True):
                tic_time_per_scenario = time.perf_counter()
                mdp = scenario_item.env
                demonstrations = []  # Dont need demonstrations for validation

                maxent_deep_irl_val = MaximumEntropyDeepIRL(
                    mdp,
                    demonstrations,
                    reward_net,
                    optimizer,
                    scheduler,
                    iterations=1,
                    current_epoch=epoch + already_trained_epochs,
                    gamma=discount,
                )

                log_index = (epoch + already_trained_epochs) * dataset_sizes["val"] + i_val
                validation_result = maxent_deep_irl_val.validate()
                scenario_scores = MaximumEntropyDeepIRL.scenario_score(validation_result)
                if scenario_scores["strict_score"] is None:
                    skipped_val_scenarios += 1
                    print(f"Scenario {mdp.parquet_file} skipped during validation (not counted in score).")
                    continue  # don't append to found_trajectories_list, don't log per-scenario scalars for it, don't increment i_val
                distance_scores.append(scenario_scores["distance_score"])
                first_to_reach_list.append(scenario_scores["first_reach_score"])
                found_trajectories_list.append(scenario_scores["strict_score"])
                branch_point_accuracy_list.append(validation_result["branch_point_accuracy"])
                validation_time_total += time.perf_counter() - validation_phase_start
                writer.add_scalar(
                    f"Validation/Expert_trajectory_Epoch{epoch+already_trained_epochs}",
                    scenario_scores["strict_score"],
                    log_index,
                )
                writer.add_scalar(
                    "Time/per_scenario_validation", (time.perf_counter() - tic_time_per_scenario), log_index
                )
                writer.add_scalar(
                    "Time/n_states_validation", (time.perf_counter() - tic_time_per_scenario), mdp.n_states
                )
                i_val += 1

        val_score = sum(found_trajectories_list) / len(found_trajectories_list) if found_trajectories_list else 0.0
        val_dist_score = sum(distance_scores) / len(distance_scores) if distance_scores else 0.0
        val_first_to_reach_score = sum(first_to_reach_list) / len(first_to_reach_list) if first_to_reach_list else 0.0
        val_branch_point_accuracy = (
            sum(branch_point_accuracy_list) / len(branch_point_accuracy_list) if branch_point_accuracy_list else 0.0
        )
        writer.add_scalar(
            "Validation/Percentage_Expert_Trajectory_Found",
            val_score,
            epoch + already_trained_epochs,
        )
        writer.add_scalar(
            "Validation/Distance_Score",
            val_dist_score,
            epoch + already_trained_epochs,
        )
        writer.add_scalar(
            "Validation/First_To_Reach_Score",
            val_first_to_reach_score,
            epoch + already_trained_epochs,
        )
        writer.add_scalar(
            "Validation/Branch_Point_Accuracy",
            val_branch_point_accuracy,
            epoch + already_trained_epochs,
        )
        writer.add_scalar(
            "Validation/Skipped_Validation_Scenarios",
            skipped_val_scenarios,
            epoch + already_trained_epochs,
        )
        # Mirror epoch-level validation score to MLflow
        mlflow.log_metric("val/expert_trajectory_pct", val_score, step=epoch + already_trained_epochs)

        is_best_epoch = early_stopping.step(val_score, epoch + already_trained_epochs, reward_net)
        writer.add_scalar(
            "EarlyStopping/best_validation_score", early_stopping.best_score, epoch + already_trained_epochs
        )
        writer.add_scalar("EarlyStopping/patience_counter", early_stopping.counter, epoch + already_trained_epochs)
        writer.add_scalar("EarlyStopping/is_best_epoch", int(is_best_epoch), epoch + already_trained_epochs)
        writer.add_scalar("EarlyStopping/should_stop", int(early_stopping.should_stop), epoch + already_trained_epochs)

        writer.add_scalar("Time/Epoch_time", time.perf_counter() - epoch_start_tic, epoch)

        if maxent_deep_irl_val is not None:
            checkpoint_path = maxent_deep_irl_val.save_network_checkpoint(epoch=epoch + already_trained_epochs)
            # Log the checkpoint file as an MLflow artifact so every epoch's
            # weights are traceable back to this run / git commit.
            if checkpoint_path is not None:
                mlflow.log_artifact(str(checkpoint_path), artifact_path="checkpoints")

        if effective_lr_history:
            epoch_median_lr = numpy.median(effective_lr_history)
            optimizer_collapsed = epoch_median_lr < optimizer_collapse_threshold

        writer.add_scalar(
            "Optimizer/effective_lr_collapsed",
            int(optimizer_collapsed),
            epoch + already_trained_epochs,
        )
        mlflow.log_metric("optimizer/collapsed", int(optimizer_collapsed), step=epoch + already_trained_epochs)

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

    if early_stopping.best_state_dict is not None:
        reward_net = early_stopping.load_best(reward_net)
        print(
            f"Loaded best model from epoch {early_stopping.best_epoch} "
            f"with validation score {early_stopping.best_score:.6f} before test evaluation."
        )
        mlflow.log_param("early_stopping.best_epoch", early_stopping.best_epoch)
        mlflow.log_metric("val/best_expert_trajectory_pct", early_stopping.best_score)

    # ── Test ─────────────────────────────────────────────────────────────────
    test_phase_start = time.perf_counter()
    final_epoch = n_epochs - 1 + already_trained_epochs

    expert_percentage, distance_score_total, first_to_reach_total, branch_point_accuracy_total, time_stats = (
        run_test_phase(
            dataloader,
            reward_net,
            optimizer,
            scheduler,
            discount,
            epoch_for_logging=final_epoch,
            writer=writer,
            source_filter=None,
            label="merged",
        )
    )

    # Per-dataset breakdown, only when the test set actually mixes >1 source
    test_sources = dataloader.get_test_source_names()
    if len(test_sources) > 1:
        print(f"\nRunning per-dataset test breakdown for: {test_sources}")
        per_source_scores = {}
        for source_name in test_sources:
            per_source_scores[source_name] = {}
            (
                per_source_scores[source_name]["expert_percentage"],
                per_source_scores[source_name]["distance_score"],
                per_source_scores[source_name]["first_to_reach"],
                per_source_scores[source_name]["branch_point_accuracy"],
                per_source_scores[source_name]["step_time_stats"],
            ) = run_test_phase(
                dataloader,
                reward_net,
                optimizer,
                scheduler,
                discount,
                epoch_for_logging=final_epoch,
                writer=writer,
                source_filter=source_name,
                label=source_name,
            )
        print(f"Per-dataset test scores: {per_source_scores}")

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

    print(f"Test/Percentage_Expert_Trajectory_Found: {expert_percentage}")
    print(f"Test/Distance_Score_Total: {distance_score_total}")
    print(f"Test/First_To_Reach_Total: {first_to_reach_total}")
    print(f"Test/Branch_Point_Accuracy_Total: {branch_point_accuracy_total}")
    writer.add_hparams(
        hparams,
        metric_dict={
            "Test/Percentage_Expert_Trajectory_Found": expert_percentage,
            "Test/Distance_Score_Total": distance_score_total,
            "Test/First_To_Reach_Total": first_to_reach_total,
            "Test/Branch_Point_Accuracy_Total": branch_point_accuracy_total,
        },
    )
    # ── Final MLflow logging ──────────────────────────────────────────────────
    mlflow.log_metrics(
        {
            "runtime/total_sec": total_runtime,
            "runtime/total_min": total_runtime / 60,
            "runtime/training_sec": train_time_total,
            "runtime/validation_sec": validation_time_total,
            "runtime/test_sec": test_time_total,
        }
    )
    mlflow.set_tag("finished", True)  # set this tag to filter out all experiment runs, which were aborted
    # Log the final model weights so they're permanently tied to this run
    mlflow.pytorch.log_model(reward_net, artifact_path="final_model")

    writer.flush()
    mlflow.end_run()


def initialize_reward_network(dataloader, hparams, input_dim):
    print("No reward network provided, using default")

    # Check if scenario encoding is enabled
    if config.USE_SCENARIO_AND_HISTORY_ENCODING:
        sample_road_network = get_sample_road_network(dataloader)
        if sample_road_network is None:
            raise RuntimeError("Could not find a scenario with a road_network to infer coord_dim/marking_dim.")
        coord_dim = sample_road_network["coordinates"].shape[-1]
        marking_dim = sample_road_network["markings"].shape[-1]
        number_lanes = sample_road_network["coordinates"].shape[0]

        sample_neighbors = get_sample_neighbors(dataloader)
        if sample_neighbors is None:
            obstacle_type_dim = obstacle_shape_dim = obstacle_state_dim = None
            num_neighbors = 0
        else:
            obstacle_type_dim = sample_neighbors["types"].shape[-1]
            obstacle_shape_dim = sample_neighbors["shapes"].shape[-1]  # [width, length]
            obstacle_state_dim = sample_neighbors["initial_states"].shape[-1]
            num_neighbors = sample_neighbors["types"].shape[0]  # == shapes.shape[0] == initial_states.shape[0] == on
    else:
        # When scenario encoding is disabled, don't use scenario encoders
        coord_dim = marking_dim = number_lanes = None
        obstacle_type_dim = obstacle_shape_dim = obstacle_state_dim = num_neighbors = None

    if config.USE_TRANSFORMER:
        hparams = {
            **hparams,
            "input_dim": input_dim,
            "dim_model": 64,
            "num_heads": 4,
            "num_layers": 2,
            "dim_feedforward": 256,
            "dropout": 0.1,
            "use_positional_encoding": False,  # todo: check if we even use this, i dont think we do
            "number_road_network_lanes": number_lanes,
            "coord_dim": coord_dim,
            "marking_dim": marking_dim,
            "number_nearest_obstacles": num_neighbors,
            "obstacle_type_dim": obstacle_type_dim,
            "obstacle_shape_dim": obstacle_shape_dim,
            "obstacle_state_dim": obstacle_state_dim,
            "planning_problem_initial_state_dim": 7,  # [time_step, x, y, velocity, acceleration, orientation, yaw_rate]
        }
        reward_net = TransformerRewardNetwork(
            num_features=input_dim,
            dim_model=hparams["dim_model"],
            num_heads=hparams["num_heads"],
            num_layers=hparams["num_layers"],
            dim_feedforward=hparams["dim_feedforward"],
            dropout=hparams["dropout"],
            use_positional_encoding=hparams["use_positional_encoding"],
            coord_dim=hparams["coord_dim"],
            marking_dim=hparams["marking_dim"],
            obstacle_type_dim=hparams["obstacle_type_dim"],
            obstacle_shape_dim=hparams["obstacle_shape_dim"],
            obstacle_state_dim=hparams["obstacle_state_dim"],
            planning_problem_initial_state_dim=hparams["planning_problem_initial_state_dim"]
            if config.USE_SCENARIO_AND_HISTORY_ENCODING
            else None,
        )
    else:
        reward_net = torch.nn.Sequential(
            OrderedDict(
                [
                    ("input_layer", torch.nn.Linear(input_dim, 8)),
                    ("relu1", torch.nn.ReLU()),
                    ("hidden_layer", torch.nn.Linear(8, 16)),
                    ("relu2", torch.nn.ReLU()),
                    ("output_layer", torch.nn.Linear(16, 1)),
                ]
            )
        )
    return hparams, reward_net


def run_test_phase(
    dataloader,
    reward_net,
    optimizer,
    scheduler,
    discount,
    epoch_for_logging,
    writer,
    log_mlflow=True,
    source_filter=None,
    label="merged",
    collect_scenario_details=False,
):
    """
    Runs the test-evaluation loop once, optionally scoped to a single source
    dataset via source_filter. Logs to TensorBoard and MLflow with `label`
    baked into the tag/metric names so merged vs. per-dataset runs don't collide.
    """
    reward_net.eval()
    i_test = 0
    skipped_test_scenarios = 0
    found_trajectories_list = []
    distance_scores = []
    first_to_reach_list = []
    branch_point_accuracy_list = []
    wrong = []
    right = []
    scenario_details = []
    all_step_times = []

    with torch.no_grad():
        for scenario_item in dataloader.iterate_test(show_progress=True, source_filter=source_filter):
            tic_time_per_scenario = time.perf_counter()
            mdp = scenario_item.env
            demonstrations = []
            corridor_count = _count_corridors_from_dataframe(mdp.connCompGraph_as_dataframe)
            scenario_name = _scenario_name_from_parquet_path(mdp.parquet_file)

            maxent_deep_irl = MaximumEntropyDeepIRL(
                mdp,
                demonstrations,
                reward_net,
                optimizer,
                scheduler,
                iterations=1,
                current_epoch=epoch_for_logging,
                gamma=discount,
            )

            validation_result = maxent_deep_irl.validate()
            scenario_scores = MaximumEntropyDeepIRL.scenario_score(validation_result)
            step_times = validation_result.get("step_times", [])
            all_step_times.extend(step_times)
            scenario_step_stats = MaximumEntropyDeepIRL.time_stats(step_times)

            visited_indices = validation_result.get("visited_indices", [])
            agent_component_ids = list(
                dict.fromkeys(
                    mdp.connCompGraph_as_dataframe.iloc[idx]["ConnComp_id"]
                    for idx in visited_indices
                    if 0 <= idx < len(mdp.connCompGraph_as_dataframe)
                )
            )
            if scenario_scores["strict_score"] is None:
                skipped_test_scenarios += 1
                print(f"[{label}] Scenario {mdp.parquet_file} skipped during testing (not counted in score).")
                if collect_scenario_details:
                    scenario_details.append(
                        {
                            "scenario_name": scenario_name,
                            "scenario_path": str(mdp.parquet_file),
                            "corridor_count": corridor_count,
                            "is_correct": None,
                            "agent_component_ids": agent_component_ids,
                            "label": label,
                        }
                    )
                continue
            distance_scores.append(scenario_scores["distance_score"])
            first_to_reach_list.append(scenario_scores["first_reach_score"])
            found_trajectories_list.append(scenario_scores["strict_score"])
            branch_point_accuracy_list.append(validation_result["branch_point_accuracy"])
            if scenario_scores["strict_score"] == 0:
                wrong.append(mdp.parquet_file)
            else:
                right.append(mdp.parquet_file)

            if collect_scenario_details:
                scenario_details.append(
                    {
                        "scenario_name": scenario_name,
                        "scenario_path": str(mdp.parquet_file),
                        "corridor_count": corridor_count,
                        "is_correct": bool(scenario_scores["strict_score"]),
                        "agent_component_ids": agent_component_ids,
                        "label": label,
                    }
                )

            writer.add_scalar(
                f"Test/{label}/Expert_trajectory_Epoch{epoch_for_logging}", scenario_scores["strict_score"], i_test
            )
            writer.add_scalar(
                f"Test/{label}/Agent_Distance_To_Goal_Score_Epoch{epoch_for_logging}",
                scenario_scores["distance_score"],
                i_test,
            )
            writer.add_scalar(
                f"Test/{label}/Agent_Branch_Point_Accuracy_Epoch{epoch_for_logging}",
                validation_result["branch_point_accuracy"],
                i_test,
            )
            writer.add_scalar(
                f"Test/{label}/Agent_First_To_Reach_Score_Epoch{epoch_for_logging}",
                scenario_scores["first_reach_score"],
                i_test,
            )
            writer.add_scalar(f"Time/{label}/per_scenario_test", time.perf_counter() - tic_time_per_scenario, i_test)
            writer.add_scalar(f"Time/{label}/n_states_test", time.perf_counter() - tic_time_per_scenario, mdp.n_states)
            writer.add_scalar(f"Time/{label}/step_mean_per_scenario", scenario_step_stats["mean"], i_test)
            writer.add_scalar(f"Time/{label}/step_median_per_scenario", scenario_step_stats["median"], i_test)
            i_test += 1

    expert_percentage = sum(found_trajectories_list) / len(found_trajectories_list) if found_trajectories_list else 0.0
    distance_score_total = sum(distance_scores) / len(distance_scores) if distance_scores else 0.0
    first_to_reach_total = sum(first_to_reach_list) / len(first_to_reach_list) if first_to_reach_list else 0.0
    branch_point_accuracy_total = (
        sum(branch_point_accuracy_list) / len(branch_point_accuracy_list) if branch_point_accuracy_list else 0.0
    )

    if config.save_wrong_test_scenarios and wrong:
        writer.add_text(
            f"Wrong Predicted epoch {epoch_for_logging}",
            "\n\n".join(wrong),
        )
        writer.add_text(
            f"Right Predicted epoch {epoch_for_logging}",
            "\n\n".join(right),
        )

    step_time_stats = MaximumEntropyDeepIRL.time_stats(all_step_times)
    print(
        f"[{label}] Step time (s): mean={step_time_stats['mean']:.6f}, "
        f"median={step_time_stats['median']:.6f}, n_steps={step_time_stats['count']}"
    )
    writer.add_scalar(f"Time/{label}/step_mean_overall", step_time_stats["mean"], epoch_for_logging)
    writer.add_scalar(f"Time/{label}/step_median_overall", step_time_stats["median"], epoch_for_logging)
    if log_mlflow:
        mlflow.log_metric(f"test/{label}/step_time_mean", step_time_stats["mean"])
        mlflow.log_metric(f"test/{label}/step_time_median", step_time_stats["median"])

    print(f"[{label}] Test/Percentage_Expert_Trajectory_Found: {expert_percentage}")
    print(f"[{label}] Test/Distance_Score_Total: {distance_score_total}")
    print(f"[{label}] Test/First_To_Reach_Total: {first_to_reach_total}")
    if label == "merged":
        writer.add_scalar("Test/Percentage_Expert_Trajectory_Found", expert_percentage, epoch_for_logging)
        writer.add_scalar("Test/Distance_Score_Total", distance_score_total, epoch_for_logging)
        writer.add_scalar("Test/First_To_Reach_Total", first_to_reach_total, epoch_for_logging)
        writer.add_scalar("Test/Branch_Point_Accuracy_Total", branch_point_accuracy_total, epoch_for_logging)
        writer.add_scalar("Test/Skipped_Test_Scenarios", skipped_test_scenarios, epoch_for_logging)
        if log_mlflow:
            mlflow.log_metric("test/expert_trajectory_pct", expert_percentage)
            mlflow.log_metric("test/skipped_scenarios", skipped_test_scenarios)
            mlflow.log_metric("test/distance_score_total", distance_score_total)
            mlflow.log_metric("test/first_to_reach_total", first_to_reach_total)
            mlflow.log_metric("test/branch_point_accuracy_total", branch_point_accuracy_total)
    else:
        writer.add_scalar(f"Test/{label}/Percentage_Expert_Trajectory_Found", expert_percentage, epoch_for_logging)
        writer.add_scalar(f"Test/{label}/Distance_Score_Total", distance_score_total, epoch_for_logging)
        writer.add_scalar(f"Test/{label}/Branch_Point_Accuracy_Total", branch_point_accuracy_total, epoch_for_logging)
        writer.add_scalar(f"Test/{label}/First_To_Reach_Total", first_to_reach_total, epoch_for_logging)
        writer.add_scalar(f"Test/{label}/Skipped_Test_Scenarios", skipped_test_scenarios, epoch_for_logging)
        if log_mlflow:
            mlflow.log_metric(f"test/{label}/expert_trajectory_pct", expert_percentage)
            mlflow.log_metric(f"test/{label}/skipped_scenarios", skipped_test_scenarios)
            mlflow.log_metric(f"test/{label}/distance_score_total", distance_score_total)
            mlflow.log_metric(f"test/{label}/first_to_reach_total", first_to_reach_total)
            mlflow.log_metric(f"test/{label}/branch_point_accuracy_total", branch_point_accuracy_total)

    if collect_scenario_details:
        return (
            expert_percentage,
            distance_score_total,
            first_to_reach_total,
            branch_point_accuracy_total,
            step_time_stats,
            scenario_details,
        )

    return expert_percentage, distance_score_total, first_to_reach_total, branch_point_accuracy_total, step_time_stats


def run_test_only(
    model_path=None,
    run_name=None,
    plot_wrong_component_graph=False,
    plot_wrong_road_network=False,
    max_wrong_scenarios_to_plot=10,
):
    """
    Load a specific reward network checkpoint from disk (or initialize a fresh untrained model)
    and run the test evaluation on it, without any further training.

    :param model_path: Optional path to the saved network checkpoint (.pth file). If None,
                       a fresh model is initialized.
    :param run_name: Optional name for the tensorboard run.
    :param plot_wrong_component_graph: If True, save component/reach graph plots for wrong scenarios.
    :param plot_wrong_road_network: If True, save road-network + conn-comp plots for wrong scenarios.
    :param max_wrong_scenarios_to_plot: Maximum number of wrong scenarios to plot (None = no limit).
    :return: expert_percentage (float or dict) - fraction of test scenarios where the agent
             found the expert trajectory under the reward network
    """
    import re

    import torch

    from irl.utils.plot_scenario_training_files import plot_scenario
    from irl.utils.visualize_graph import visualize_scenario

    # 1. Handle History-Augmented MDP config from path regex if provided
    if model_path is not None:
        match = re.search(r"_HISTORY_(True|False)_DEPTH_(\d+)", model_path)
        if match is None:
            config.USE_HISTORY_AUGMENTED_MDP = False
            config.HISTORY_AUGMENTED_DEPTH = 1
        else:
            config.USE_HISTORY_AUGMENTED_MDP = match.group(1) == "True"
            config.HISTORY_AUGMENTED_DEPTH = int(match.group(2))

    verbose = config.verbose
    seed = config.SEED
    set_seed(seed)
    discount = config.DISCOUNT_FACTOR

    # Initialize dataloader early (needed for network shape inference if model_path is None)
    dataloader = ScenarioDataLoader(enable_cache=True, verbose=verbose)
    dataset_sizes = dataloader.get_sizes()

    # 2. Network Loading or Initialization
    trained_epochs = 0
    if model_path is not None:
        reward_net, optimizer, trained_epochs = load_network_checkpoint(model_path)
    else:
        input_dim = reward_input_dim()
        hparams, reward_net = initialize_reward_network(dataloader, {}, input_dim)

        optimizer = torch.optim.Adam(reward_net.parameters(), lr=config.LR)

    reward_net.eval()

    # 3. Setup TensorBoard logging & HParams
    if run_name is None:
        if model_path is not None:
            run_name = f"TestOnly_{model_path.split('/')[-1]}_epoch{trained_epochs}"
        else:
            run_name = f"TestOnly_UntrainedModel_epoch{trained_epochs}"

    writer = create_writer(run_name=run_name, use_mlflow=False)

    hparams = {
        "model_path": str(model_path) if model_path is not None else "None (Untrained)",
        "loaded_trained_epochs": trained_epochs,
        "discount": discount,
        "seed": seed,
        "use_history_augmented_mdp": getattr(config, "USE_HISTORY_AUGMENTED_MDP", False),
        "history_depth": getattr(config, "HISTORY_DEPTH", 0),
        **dataset_sizes,
    }

    if isinstance(reward_net, TransformerRewardNetwork):
        transformer_params = {
            "dim_model": reward_net.d_model,
            "num_heads": reward_net.n_heads,
            "num_layers": reward_net.n_layers,
            "dim_feedforward": reward_net.d_feedforward,
            "dropout": reward_net.dropout,
            "use_positional_encoding": reward_net.use_positional_encoding,
            "coord_dim": reward_net.coord_dim,
            "marking_dim": reward_net.marking_dim,
            "obstacle_type_dim": reward_net.obstacle_type_dim,
            "obstacle_shape_dim": reward_net.obstacle_shape_dim,
            "obstacle_state_dim": reward_net.obstacle_state_dim,
        }
        hparams.update(transformer_params)

    if verbose:
        print(f"Dataloader initialized with {dataset_sizes['test']} test scenarios")

    # 4. Run Evaluation
    expert_percentages = {}
    distance_scores = {}
    first_to_reach_scores = {}
    branch_point_accuracy = {}

    test_phase_start = time.perf_counter()
    (
        expert_percentage,
        distance_score_total,
        first_to_reach_total,
        branch_point_acc,
        step_time_stats,
        scenario_details,
    ) = run_test_phase(
        dataloader,
        reward_net,
        optimizer,
        None,
        discount,
        epoch_for_logging=trained_epochs,
        writer=writer,
        log_mlflow=False,
        source_filter=None,
        label="merged",
        collect_scenario_details=True,
    )

    expert_percentages["merged"] = expert_percentage
    distance_scores["merged"] = distance_score_total
    first_to_reach_scores["merged"] = first_to_reach_total
    branch_point_accuracy["merged"] = branch_point_acc

    corridor_summary = _summarize_corridor_counts(scenario_details)
    corridor_summary_text = _format_corridor_summary(corridor_summary)
    print("\nTest-only corridor statistics:")
    print(corridor_summary_text)

    correct_counts = [record["corridor_count"] for record in scenario_details if record.get("is_correct") is True]
    wrong_counts = [record["corridor_count"] for record in scenario_details if record.get("is_correct") is False]

    if correct_counts:
        writer.add_histogram(
            "Test/CorridorCount/correct", numpy.array(correct_counts, dtype=numpy.float32), trained_epochs
        )
    if wrong_counts:
        writer.add_histogram("Test/CorridorCount/wrong", numpy.array(wrong_counts, dtype=numpy.float32), trained_epochs)

    writer.add_scalar("Test/CorridorCount/correct_count", corridor_summary["correct"]["count"], trained_epochs)
    writer.add_scalar("Test/CorridorCount/wrong_count", corridor_summary["wrong"]["count"], trained_epochs)
    writer.add_scalar("Test/CorridorCount/correct_mean", corridor_summary["correct"]["mean"], trained_epochs)
    writer.add_scalar("Test/CorridorCount/wrong_mean", corridor_summary["wrong"]["mean"], trained_epochs)
    writer.add_text("Test/CorridorCount/summary", corridor_summary_text, trained_epochs)

    plot_root = (
        Path(config.LOGDIR).expanduser().resolve() / "test_only_plots" / re.sub(r"[^A-Za-z0-9_.-]+", "_", run_name)
    )
    wrong_scenarios = [record for record in scenario_details if record.get("is_correct") is False]
    # Randomly shuffle the wrong scenarios list in-place
    #  independent random generator for shuffling
    random.Random().shuffle(wrong_scenarios)
    if (plot_wrong_component_graph or plot_wrong_road_network) and wrong_scenarios:
        print(f"\nPlotting {len(wrong_scenarios)} wrong scenario(s) to {plot_root}")
        plotted = 0
        for record in wrong_scenarios:
            if max_wrong_scenarios_to_plot is not None and plotted >= max_wrong_scenarios_to_plot:
                break

            scenario_path = Path(record["scenario_path"])
            scenario_folder = scenario_path.parent
            scenario_name = record["scenario_name"]

            if plot_wrong_component_graph:
                visualize_scenario(
                    base_path=scenario_folder,
                    scenario_name=scenario_name,
                    plots_root=plot_root / "component_graphs",
                    show=False,
                    agent_component_ids=record.get("agent_component_ids", []),
                )

            if plot_wrong_road_network:
                plot_scenario(
                    folder=scenario_folder,
                    scenario_name=scenario_name,
                    save_path=plot_root / "road_network" / scenario_name / f"{scenario_name}_road_network.png",
                    show=False,
                    normalization="unnormalized",
                )

            plotted += 1

        if max_wrong_scenarios_to_plot is not None and len(wrong_scenarios) > max_wrong_scenarios_to_plot:
            print(f"Plotted only random {max_wrong_scenarios_to_plot} wrong scenario(s).")

    # Per-dataset breakdown, only when the test set actually mixes >1 source
    test_sources = dataloader.get_test_source_names()
    per_source_scores = {}
    if len(test_sources) > 1:
        print(f"\nRunning per-dataset test breakdown for: {test_sources}")
        for source_name in test_sources:
            per_source_scores[source_name] = {}
            (
                per_source_scores[source_name]["expert_percentage"],
                per_source_scores[source_name]["distance_score"],
                per_source_scores[source_name]["first_to_reach"],
                per_source_scores[source_name]["branch_point_accuracy"],
                per_source_scores[source_name]["step_time_stats"],
            ) = run_test_phase(
                dataloader,
                reward_net,
                optimizer,
                None,
                discount,
                epoch_for_logging=trained_epochs,
                writer=writer,
                log_mlflow=False,
                source_filter=source_name,
                label=source_name,
            )
        print(f"Per-dataset test scores: {per_source_scores}")

    expert_percentages = {**expert_percentages, **per_source_scores}
    distance_scores = {**distance_scores, **per_source_scores}
    first_to_reach_scores = {**first_to_reach_scores, **per_source_scores}
    branch_point_accuracy = {**branch_point_accuracy, **per_source_scores}

    test_time_total = time.perf_counter() - test_phase_start

    print(f"Test/Percentage_Expert_Trajectory_Found: {expert_percentage}")
    print(f"Test/Distance_Scores: {distance_scores}")
    print(f"Test/First_to_Reach_Scores: {first_to_reach_scores}")
    print(f"Test/Branch_Point_Accuracy: {branch_point_accuracy}")

    hparams["runtime_test_sec"] = test_time_total
    writer.add_hparams(
        hparams,
        metric_dict={
            "Test/Percentage_Expert_Trajectory_Found": expert_percentage,
            "Test/CorridorCount/correct_count": corridor_summary["correct"]["count"],
            "Test/CorridorCount/wrong_count": corridor_summary["wrong"]["count"],
            "Test/CorridorCount/correct_mean": corridor_summary["correct"]["mean"],
            "Test/CorridorCount/wrong_mean": corridor_summary["wrong"]["mean"],
        },
    )
    writer.flush()

    return expert_percentages


def get_sample_road_network(dataloader):
    """
    Grab one scenario's road_network from the dataloader, purely to read off
    coord_dim/marking_dim before the reward network is constructed.

    Pulls the road_network straight off the underlying ReachGraphMDP (unwrapping
    the history-augmented wrapper if present), without generating demonstrations —
    we only need the static geometry, not trajectories, so this should be cheap
    regardless of dataset size.

    :param dataloader: A ScenarioDataLoader instance (already constructed).
    :return: dict with "coordinates" (sl, coord_dim) and "markings" (sl, marking_dim)
             torch tensors, or None if no scenario/road_network could be found or if scenario encoding is disabled.
    """
    # Return None if scenario encoding is disabled
    if not config.USE_SCENARIO_AND_HISTORY_ENCODING:
        return None

    for scenario_item, _ in dataloader.iterate_train(
        generate_demonstrations_flag=False,
        show_progress=False,
        shuffle=False,
    ):
        env = scenario_item.env

        base_env = env
        while hasattr(base_env, "base_mdp"):  # adjust to your actual wrapper attribute name
            base_env = base_env.base_mdp

        road_network = getattr(base_env, "road_network", None)
        if road_network is not None:
            return road_network

    return None


def get_sample_neighbors(dataloader):
    """
    Grab one scenario's neighbors (nearest dynamic obstacles) from the
    dataloader, purely to read off type_dim/shape_dim/obstacle_state_dim
    before the reward network is constructed. Mirrors get_sample_road_network:
    pulls straight off the underlying ReachGraphMDP without generating
    demonstrations, since we only need static shapes, not trajectories.

    :param dataloader: A ScenarioDataLoader instance (already constructed).
    :return: dict with "types" (on, type_dim), "shapes" (on, shape_dim),
             "initial_states" (on, obstacle_state_dim), etc. torch tensors,
             or None if no scenario/neighbors could be found or if scenario encoding is disabled.
    """
    # Return None if scenario encoding is disabled
    if not config.USE_SCENARIO_AND_HISTORY_ENCODING:
        return None

    for scenario_item, _ in dataloader.iterate_train(
        generate_demonstrations_flag=False,
        show_progress=False,
        shuffle=False,
    ):
        env = scenario_item.env
        base_env = env
        while hasattr(base_env, "base_mdp"):  # adjust to your actual wrapper attribute name
            base_env = base_env.base_mdp
        neighbors = getattr(base_env, "nearest_obstacles", None)
        if neighbors is not None:
            return neighbors
    return None


# ── TensorBoard helpers ──────────────────────────────────────────


def log_action_mask_violations(writer, global_step=0):
    scenarios_with_violations = ReachGraphMDP.get_action_mask_violation_scenarios()
    writer.add_scalar("Validation/action_mask_violation_scenarios", len(scenarios_with_violations), global_step)
    writer.add_text(
        "Validation/action_mask_violations", ReachGraphMDP.format_action_mask_violations_report(), global_step
    )


def log_training_metrics(writer, logging_index, metrics, reward_net=None, optimizer=None):
    log_individial_values = False

    expected_value_difference = metrics["expected_value_differences"][-1]
    loss = metrics["losses"][-1]
    reward_estimation = metrics["rewards"][-1]

    writer.add_scalar("Metrics/ExpectedValueDiff_mean", expected_value_difference.mean(), logging_index)
    writer.add_scalar("Metrics/ExpectedValueDiff_std", expected_value_difference.std(), logging_index)
    if log_individial_values:
        expected_value_difference_dict = {
            f"state_{i}": expected_value_difference[i] for i in range(len(expected_value_difference))
        }
        writer.add_scalars("Metrics/ExpectedValueDiff", expected_value_difference_dict, logging_index)

    if log_individial_values:
        loss_dict = {f"action_{i}": loss[i] for i in range(len(loss))}
        writer.add_scalars("Loss", loss_dict, logging_index)
    writer.add_scalar("Loss/mean", loss.mean(), logging_index)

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

        named = list(reward_net.named_parameters())
        hist_mean, hist_min, hist_max = _compute_effective_lr_stats_by_group(optimizer, named, _is_history_param)
        back_mean, back_min, back_max = _compute_effective_lr_stats_by_group(
            optimizer, named, lambda n: not _is_history_param(n)
        )
        if hist_mean is not None:
            writer.add_scalar("Optimizer/history_effective_lr_mean", hist_mean, logging_index)
            writer.add_scalar("Optimizer/history_effective_lr_min", hist_min, logging_index)
            writer.add_scalar("Optimizer/history_effective_lr_max", hist_max, logging_index)
        if back_mean is not None:
            writer.add_scalar("Optimizer/backbone_effective_lr_mean", back_mean, logging_index)
            writer.add_scalar("Optimizer/backbone_effective_lr_min", back_min, logging_index)
            writer.add_scalar("Optimizer/backbone_effective_lr_max", back_max, logging_index)

        param_norms = [p.norm().item() for p in reward_net.parameters()]
        writer.add_scalar("Parameters/param_norm_sum", sum(param_norms), logging_index)

        writer.add_scalar("Optimizer/optimizer_lr", optimizer.param_groups[0]["lr"], logging_index)
        effective_lr_mean, effective_lr_min, effective_lr_max = _compute_effective_lr_stats(optimizer)
        if effective_lr_mean is not None:
            writer.add_scalar("Optimizer/effective_lr_mean", effective_lr_mean, logging_index)
            writer.add_scalar("Optimizer/effective_lr_min", effective_lr_min, logging_index)
            writer.add_scalar("Optimizer/effective_lr_max", effective_lr_max, logging_index)


def log_network_mertrics(writer, neural_net, logging_index):
    for name, param in neural_net.named_parameters():
        writer.add_histogram(f"Parameters/{name}", param, logging_index)
        if param.grad is not None:
            writer.add_histogram(f"Gradients/{name}", param.grad, logging_index)


def log_reward_comparison(writer, env, predicted_rewards, logging_index):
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
    if config.test_only:
        model_path = None
        if config.model_path:
            model_path = f"../../{config.model_path}"
        run_test_only(model_path, plot_wrong_component_graph=False, plot_wrong_road_network=False)
    elif config.FINETUNE:
        model_path = f"../../{config.model_path}"
        model, optimizer, trained_epochs = load_network_checkpoint(model_path)
        model.train()
        main_training_handler(model, optimizer, trained_epochs)
    else:
        main_training_handler()
