"""
ScenarioDataLoader for managing scenario data with caching and split handling.
"""

import hashlib
import json
import os
import pickle
import random
import re
from pathlib import Path
from typing import List, Optional, Union

import tqdm

from irl.dataloader.scenario_dataset import CorruptedScenarioError, ScenarioDataset, ScenarioItem
from irl.expert_trajectories import generate_demonstrations
from irl.utils import config
from irl.value_iteration import ValueIterationAgent


def files_for_maps(
    folder_or_folders: Union[str, List[str]],
    map_names: Optional[Union[str, List[str]]] = None,
) -> Optional[List[str]]:
    """
    Return parquet filenames matching any of `map_names` (substring match)
    across the given folder(s). If map_names is None, return None so the
    loader falls back to "all files in folder" behavior.
    """
    if map_names is None:
        return None

    if isinstance(map_names, str):
        map_names = [map_names]

    folders = [folder_or_folders] if isinstance(folder_or_folders, str) else folder_or_folders

    names = []
    for folder in folders:
        p = Path(folder)
        if not p.exists():
            continue
        for f in p.iterdir():
            if f.suffix == ".parquet" and any(m in f.name for m in map_names):
                names.append(f.name)
    return names


class ScenarioDataLoader:
    """
    Main dataloader for IRL training and inference.

    Manages loading scenarios with environment creation, caching of environments
    and demonstrations, and provides convenient iteration over data splits.
    """

    def __init__(
        self,
        train_folder: Optional[Union[str, List[str]]] = None,
        val_folder: Optional[Union[str, List[str]]] = None,
        test_folder: Optional[Union[str, List[str]]] = None,
        train_files: Optional[List[str]] = None,
        val_files: Optional[List[str]] = None,
        test_files: Optional[List[str]] = None,
        initial_state_distribution: int = 0,
        render_mode: str = "rgb_array",
        enable_cache: bool = True,
        verbose: Optional[bool] = None,
    ):
        """
        Initialize the ScenarioDataLoader.

        Args:
            train_folder: Path to training folder (uses config if None)
            val_folder: Path to validation folder (uses config if None)
            test_folder: Path to test folder (uses config if None)
            train_files: List of training filenames (uses all files in folder if None)
            val_files: List of validation filenames (uses all files in folder if None)
            test_files: List of test filenames (uses all files in folder if None)
            initial_state_distribution: Initial state for environments
            render_mode: Render mode for environments
            enable_cache: Whether to cache loaded environments and demonstrations
            verbose: Whether to print debug info (uses config.verbose if None)

        Raises:
            ValueError: If no folders or files are provided
        """
        self.initial_state_distribution = initial_state_distribution
        self.render_mode = render_mode
        self.enable_cache = enable_cache
        self.verbose = verbose if verbose is not None else config.verbose

        def _as_folder_list(folder, config_attr):
            if folder is not None:
                return [folder] if isinstance(folder, (str, Path)) else list(folder)
            cfg_val = getattr(config, config_attr)
            cfg_list = [cfg_val] if isinstance(cfg_val, str) else list(cfg_val)
            return [f"../../{p}" for p in cfg_list]

        self.train_folder = [Path(f) for f in _as_folder_list(train_folder, "folder_path_DF_train")]
        self.val_folder = [Path(f) for f in _as_folder_list(val_folder, "folder_path_DF_val")]
        self.test_folder = [Path(f) for f in _as_folder_list(test_folder, "folder_path_DF_test")]

        self.source_names = self._derive_source_names()

        # Initialize datasets for each split
        self.train_dataset, self.train_sources = self._init_dataset(self.train_folder, train_files, "train")
        self.val_dataset, self.val_sources = self._init_dataset(self.val_folder, val_files, "val")
        self.test_dataset, self.test_sources = self._init_dataset(self.test_folder, test_files, "test")

        if config.FILTER_ZERO_DIFFICULTY:
            # Filter out zero-difficulty scenarios
            self.train_dataset, self.train_sources = self._filter_zero_difficulty(
                self.train_dataset, self.train_sources, "train"
            )
            self.val_dataset, self.val_sources = self._filter_zero_difficulty(self.val_dataset, self.val_sources, "val")
            self.test_dataset, self.test_sources = self._filter_zero_difficulty(
                self.test_dataset, self.test_sources, "test"
            )

        # Optional: keep only scenarios with a specific number of driving corridors.
        # Controlled by config.FILTER_NUM_CORRIDORS, which can be:
        #   - falsy (None/False/0) -> filter disabled (default)
        #   - True                 -> filter enabled, defaults to requiring 2 corridors
        #   - an int               -> filter enabled, requiring that exact corridor count
        required_corridors = getattr(config, "FILTER_NUM_CORRIDORS", None)
        if required_corridors:
            required_corridors = 2 if required_corridors is True else int(required_corridors)
            self.train_dataset, self.train_sources = self._filter_by_corridor_count(
                self.train_dataset, self.train_sources, "train", required_corridors
            )
            self.val_dataset, self.val_sources = self._filter_by_corridor_count(
                self.val_dataset, self.val_sources, "val", required_corridors
            )
            self.test_dataset, self.test_sources = self._filter_by_corridor_count(
                self.test_dataset, self.test_sources, "test", required_corridors
            )

        # Initialize caches
        self._env_cache = {}
        self._demo_cache = {}

        if self.verbose:
            train_size = len(self.train_dataset) if self.train_dataset else 0
            val_size = len(self.val_dataset) if self.val_dataset else 0
            test_size = len(self.test_dataset) if self.test_dataset else 0
            print(f"ScenarioDataLoader initialized: " f"{train_size} train, {val_size} val, {test_size} test scenarios")

        for splitname in ["train", "val", "test"]:
            # show the difficulty of the dataset
            difficulty_scores = self.get_difficulty_scores(dataset_type=splitname, force_recompute=False)
            if difficulty_scores:
                print(f"--------Difficulty scores for {splitname} dataset:--------")
                print(f"  Max: {max(difficulty_scores.values())}")
                print(f"  Min: {min(difficulty_scores.values())}")
                print(f"  Mean: {sum(difficulty_scores.values()) / len(difficulty_scores.values()):.4f}")

    def _filter_zero_difficulty(self, dataset, sources, split_name):
        """Drop scenarios with difficulty 0.0, where no state has >1 valid action."""
        if dataset is None:
            return dataset, sources

        keep_filepaths, keep_sources = [], []
        dropped = 0

        for idx in tqdm.tqdm(range(len(dataset)), desc=f"Filtering zero-difficulty {split_name} scenarios"):
            try:
                scenario_item = dataset[idx]
            except CorruptedScenarioError as e:
                print(f"Warning: skipping corrupted {split_name} scenario at idx {idx}: {e}")
                continue

            if self._compute_difficulty(scenario_item) > 0.0:
                keep_filepaths.append(dataset.parquet_filepaths[idx])
                keep_sources.append(sources[idx])
            else:
                dropped += 1

        if dropped:
            print(
                f"Dropped {dropped} zero-difficulty scenario(s) from {split_name} split "
                f"({len(keep_filepaths)} remaining out of {len(dataset)})"
            )

        if not keep_filepaths:
            return None, []

        filtered_dataset = ScenarioDataset(
            parquet_filepaths=keep_filepaths,
            initial_state_distribution=self.initial_state_distribution,
            render_mode=self.render_mode,
        )
        return filtered_dataset, keep_sources

    def _count_corridors(self, scenario_item) -> int:
        """
        Count the driving corridors present in a scenario's connected-component
        graph dataframe. Corridors are encoded as columns named "Corridor_0",
        "Corridor_1", etc.
        """
        df = scenario_item.env.connCompGraph_as_dataframe
        corridor_pattern = re.compile(r"^Corridor_\d+$")
        corridor_cols = [c for c in df.columns if corridor_pattern.match(str(c))]
        return len(corridor_cols)

    def _filter_by_corridor_count(self, dataset, sources, split_name, required_corridors: int = 2):
        """Keep only scenarios that have exactly `required_corridors` driving corridors."""
        if dataset is None:
            return dataset, sources

        keep_filepaths, keep_sources = [], []
        dropped = 0

        for idx in tqdm.tqdm(range(len(dataset)), desc=f"Filtering by corridor count {split_name} scenarios"):
            try:
                scenario_item = dataset[idx]
            except CorruptedScenarioError as e:
                print(f"Warning: skipping corrupted {split_name} scenario at idx {idx}: {e}")
                continue

            if self._count_corridors(scenario_item) == required_corridors:
                keep_filepaths.append(dataset.parquet_filepaths[idx])
                keep_sources.append(sources[idx])
            else:
                dropped += 1

        if dropped:
            print(
                f"Dropped {dropped} scenario(s) without exactly {required_corridors} corridor(s) "
                f"from {split_name} split ({len(keep_filepaths)} remaining out of {len(dataset)})"
            )

        if not keep_filepaths:
            return None, []

        filtered_dataset = ScenarioDataset(
            parquet_filepaths=keep_filepaths,
            initial_state_distribution=self.initial_state_distribution,
            render_mode=self.render_mode,
        )
        return filtered_dataset, keep_sources

    def _init_dataset(self, folders, filenames=None, split_name=""):
        existing = [(f, name, i) for i, (f, name) in enumerate(zip(folders, self.source_names)) if f.exists()]
        for folder, _ in [(f, n) for f, n in zip(folders, self.source_names) if not f.exists()]:
            print(f"Warning: {split_name} folder not found: {folder}")

        if not existing:
            return None, []

        def _upsample_factor(i):
            # only upsample the train dataset
            if split_name != "train":
                return 1
            n = config.UPSAMPLING[i] if config.UPSAMPLING and i < len(config.UPSAMPLING) else 1
            return max(1, n)

        if filenames is None:
            parquet_files, file_sources = [], []
            for folder, name, i in existing:
                files = sorted(f for f in folder.iterdir() if f.suffix == ".parquet")

                allowed_maps = (
                    config.ACCEPTED_MAPS[i] if config.ACCEPTED_MAPS and i < len(config.ACCEPTED_MAPS) else None
                )
                if allowed_maps:
                    files = [f for f in files if any(m in f.name for m in allowed_maps)]

                n = _upsample_factor(i)
                if n > 1:
                    files = [f for f in files for _ in range(n)]

                parquet_files.extend(files)
                file_sources.extend([name] * len(files))
        else:
            parquet_files, file_sources = [], []
            for fname in filenames:
                for folder, name, i in existing:
                    candidate = folder / fname
                    if candidate.exists():
                        n = _upsample_factor(i)
                        parquet_files.extend([candidate] * n)
                        file_sources.extend([name] * n)
                        break
                else:
                    raise FileNotFoundError(
                        f"{fname} not found in any {split_name} folder: {[f for f, _, _ in existing]}"
                    )

        if not parquet_files:
            print(f"Warning: No Parquet files found in {split_name} folders: {[f for f, _, _ in existing]}")
            return None, []

        dataset = ScenarioDataset(
            parquet_filepaths=[str(f) for f in parquet_files],
            initial_state_distribution=self.initial_state_distribution,
            render_mode=self.render_mode,
        )

        if self.verbose:
            print(f"Initialized {split_name} dataset with {len(dataset)} scenarios from {len(existing)} folder(s)")

        return dataset, file_sources

    def _derive_source_names(self) -> List[str]:
        """
        One name per configured source folder (e.g. from config.folder_path_DF),
        used to tag which dataset each scenario came from. Falls back to folder
        stems if config.folder_path_DF isn't available or doesn't line up.
        """
        raw = getattr(config, "folder_path_DF", None)
        if raw is None:
            return [f.name for f in self.train_folder]

        paths = [raw] if isinstance(raw, str) else list(raw)
        names = [Path(p.rstrip("/")).name for p in paths]

        if len(names) != len(self.train_folder):
            # config.folder_path_DF didn't line up with the resolved train folders
            return [f.name for f in self.train_folder]

        return names

    def _compute_difficulty(self, scenario_item) -> float:
        """
        Difficulty = branching density: how often the expert has more than
        one valid action (i.e. more than one reachable successor) to choose between.
        """
        action_mask = scenario_item.env.action_mask  # np.array, shape (n_states, n_actions)
        n_valid_actions_per_state = action_mask.sum(axis=1)  # (n_states,)

        n_states = action_mask.shape[0]
        # n_splits = int((n_valid_actions_per_state > 1).sum())
        branch_weight = float((n_valid_actions_per_state[n_valid_actions_per_state > 1] - 1).sum())

        # return {"difficulty": branch_weight / max(n_states, 1), "n_splits": n_splits, "n_states": n_states}
        if branch_weight / max(n_states, 1) == 0:
            print(f"Warning: No valid actions in {scenario_item.filename}")
        return branch_weight / max(n_states, 1)

    def _get_dataset_name(self):
        dataset_names = []
        for f in self.test_folder:
            dataset_names.append(f.name.replace("_test", ""))
        return " + ".join(dataset_names)

    def _get_difficulty_cache_path(self, dataset_name: str, dataset_type: str) -> Path:
        raw_identifier = f"{dataset_name}_{dataset_type}"
        hashed_name = hashlib.md5(raw_identifier.encode("utf-8")).hexdigest()

        return Path("../../data/trajectories/difficulty_cache/") / f"{hashed_name}_difficulty.json"

    def get_difficulty_scores(self, dataset_type: str = "train", force_recompute: bool = False) -> dict:
        """Returns {idx: difficulty_score}, computed once and cached to disk."""
        dataset_name = self._get_dataset_name()
        cache_path = self._get_difficulty_cache_path(dataset_name, dataset_type)
        if cache_path.exists() and not force_recompute:
            with open(cache_path) as f:
                return {int(k): v for k, v in json.load(f).items()}

        dataset = getattr(self, f"{dataset_type}_dataset")
        scores = {}
        for idx in tqdm.tqdm(range(len(dataset)), desc=f"Scoring {dataset_type} difficulty"):
            try:
                scenario_item = self.get_scenario(dataset_type, idx)
            except CorruptedScenarioError as e:
                print(f"Warning: skipping corrupted {dataset_type} scenario at idx {idx}: {e}")
                continue
            scores[idx] = self._compute_difficulty(scenario_item)

        cache_path.parent.mkdir(parents=True, exist_ok=True)
        with open(cache_path, "w") as f:
            json.dump(scores, f)
        return scores

    def _get_env_cache_key(self, dataset_name: str, idx: int) -> str:
        """Generate a cache key for environment/demonstrations."""
        return f"{dataset_name}_{idx}"

    def _get_demo_cache_key(
        self, dataset_name: str, idx: int, n_trajectories: int, discount_factor: float, seed: int
    ) -> str:
        """
        Generate a cache key encoding dataset identity, file state, and generation params.
        Uses a hash to keep the key short and filesystem-safe.
        """
        dataset = getattr(self, f"{dataset_name}_dataset")
        filepath = Path(dataset.parquet_filepaths[idx])

        road_network_fp = filepath.with_name(filepath.name.replace("_ConnCompGraph.parquet", "_RoadNetwork.pt"))
        road_network_mtime = os.path.getmtime(road_network_fp) if road_network_fp.exists() else 0.0

        obstacles_fp = filepath.with_name(filepath.name.replace("_ConnCompGraph.parquet", "_Obstacles.pt"))
        obstacles_mtime = os.path.getmtime(obstacles_fp) if obstacles_fp.exists() else 0.0

        # File modification time to detect if the source parquet file changed
        mtime = os.path.getmtime(filepath) if filepath.exists() else 0.0

        fingerprint = {
            "dataset_name": dataset_name,
            "idx": idx,
            "filename": filepath.name,
            "folder_path": str(filepath.parent),
            "mtime": mtime,
            "road_network_mtime": road_network_mtime,
            "obstacles_mtime": obstacles_mtime,
            "n_trajectories": n_trajectories,
            "discount_factor": discount_factor,
            "seed": seed,
            "use_history_augmented_mdp": getattr(config, "USE_HISTORY_AUGMENTED_MDP", False)
            and getattr(config, "USE_SCENARIO_AND_HISTORY_ENCODING", False),
            "history_length": getattr(config, "HISTORY_AUGMENTED_DEPTH", 1),
            "source_folder": str(filepath.parent),
        }

        fingerprint_str = json.dumps(fingerprint, sort_keys=True)
        return hashlib.sha256(fingerprint_str.encode()).hexdigest()[:32]

    def _get_demo_cache_path(self, cache_dir: str, cache_key: str) -> Path:
        return Path(cache_dir) / f"{cache_key}.pkl"

    def get_scenario(self, dataset_type: str, idx: int) -> ScenarioItem:
        """
        Get a scenario from the specified dataset.

        Args:
            dataset_type: "train", "val", or "test"
            idx: Index within the dataset

        Returns:
            ScenarioItem containing environment and scenario data

        Raises:
            ValueError: If invalid dataset_type or index
        """
        dataset_map = {"train": self.train_dataset, "val": self.val_dataset, "test": self.test_dataset}

        if dataset_type not in dataset_map:
            raise ValueError(f"Invalid dataset_type: {dataset_type}. Must be 'train', 'val', or 'test'")

        dataset = dataset_map[dataset_type]
        if dataset is None:
            raise ValueError(f"Dataset {dataset_type} not available")

        if idx < 0 or idx >= len(dataset):
            raise IndexError(f"Index {idx} out of range for {dataset_type} dataset [0, {len(dataset)-1}]")

        # Check cache first
        cache_key = self._get_env_cache_key(dataset_type, idx)
        if self.enable_cache and cache_key in self._env_cache:
            return self._env_cache[cache_key]

        # Load scenario
        scenario_item = dataset[idx]

        # Store in cache
        if self.enable_cache:
            self._env_cache[cache_key] = scenario_item

        return scenario_item

    def get_demonstrations(
        self,
        dataset_type: str,
        idx: int,
        n_trajectories: Optional[int] = None,
        discount_factor: Optional[float] = None,
        seed: Optional[int] = None,
        force_regenerate: bool = False,
    ) -> List:
        """
        Get expert demonstrations for a scenario.

        Args:
            dataset_type: "train", "val", or "test"
            idx: Index within the dataset
            n_trajectories: Number of trajectories (uses config if None)
            discount_factor: Discount factor (uses config if None)
            seed: Random seed (uses config if None)
            force_regenerate: Regenerate even if cached

        Returns:
            List of demonstration trajectories

        Raises:
            ValueError: If invalid dataset_type or demonstration generation fails
        """
        if n_trajectories is None:
            n_trajectories = config.N_TRAJECTORIES
        if discount_factor is None:
            discount_factor = config.DISCOUNT_FACTOR
        if seed is None:
            seed = config.SEED

        # Check cache first
        cache_key = self._get_demo_cache_key(dataset_type, idx, n_trajectories, discount_factor, seed)
        cache_path = self._get_demo_cache_path("../../data/trajectories/demonstrations_cache/", cache_key)
        if self.enable_cache and cache_key in self._demo_cache and not force_regenerate:
            return self._demo_cache[cache_key]

        # Check disk cache second
        if config.USE_DEMONSTRATION_CACHE and cache_path.exists():
            with open(cache_path, "rb") as f:
                d = pickle.load(f)
                # Store in cache
                if self.enable_cache:
                    self._demo_cache[cache_key] = d
                return d

        # Get scenario
        scenario_item = self.get_scenario(dataset_type, idx)
        env = scenario_item.env

        try:
            # Generate expert demonstrations
            expert_agent = ValueIterationAgent(env, gamma=discount_factor, epsilon=1e-5)
            demonstrations = generate_demonstrations(
                expert_agent, env, n_trajectories, jitter=0, seed=seed, full_coverage=False
            )

            # Store in cache
            if self.enable_cache:
                self._demo_cache[cache_key] = demonstrations

            # always write the demonstrations to disk for possible later usage
            cache_path.parent.mkdir(exist_ok=True)
            with open(cache_path, "wb") as f:
                pickle.dump(demonstrations, f)

            if self.verbose:
                print(f"Generated {len(demonstrations)} demonstrations for {scenario_item.filename}")

            return demonstrations

        except Exception as e:
            raise RuntimeError(f"Failed to generate demonstrations for {scenario_item.filename}: {str(e)}") from e

    def iterate_train(
        self,
        generate_demonstrations_flag: bool = True,
        n_trajectories: Optional[int] = None,
        discount_factor: Optional[float] = None,
        seed: Optional[int] = None,
        show_progress: bool = True,
        shuffle: bool = True,
        epoch: Optional[int] = None,
        curriculum: bool = False,
        curriculum_total_epochs: Optional[int] = None,
        curriculum_easy_floor: float = 0.2,  # always keep sampling some easy examples
        tensorboard_writer=None,
    ):
        """
        Iterate over training scenarios.

        Args:
            generate_demonstrations_flag: Whether to generate demonstrations
            n_trajectories: Number of trajectories per scenario
            discount_factor: Discount factor for expert agent
            seed: Random seed (also used to seed the shuffle order)
            show_progress: Whether to show progress bar
            shuffle: Whether to shuffle scenario order each call
            epoch: Optional epoch number; if given, combined with seed so each
                epoch gets a different (but reproducible) shuffle order
            curriculum: True if you want to run curriculum training - dataset getting progressively harder
            curriculum_total_epochs: how many epochs we use curriculum spreads
            curriculum_easy_floor: minimum percentage of easy samples in the dataset
            tensorboard_writer: Tensorboard writer - if curriculum is set the difficulty will be logged for each epoch

        Yields:
            Tuple[ScenarioItem, List] - (scenario, demonstrations or empty list)
        """
        if self.train_dataset is None:
            raise ValueError(f"Training dataset {self.train_folder} not available")

        base_seed = seed if seed is not None else config.SEED
        indices = list(range(len(self.train_dataset)))

        if curriculum:
            scores = self.get_difficulty_scores("train")
            indices = sorted(indices, key=lambda i: scores.get(i, 0.0))

            total = curriculum_total_epochs or config.N_EPOCHS
            progress = min((epoch or 0) / max(total - 1, 1), 1.0)

            # window grows from curriculum_easy_floor to 1.0 of the sorted (easy->hard) list
            frac_included = curriculum_easy_floor + (1 - curriculum_easy_floor) * progress
            cutoff = max(1, int(len(indices) * frac_included))
            indices = indices[:cutoff]

            # Extract scores for the selected subset
            selected_scores = [scores.get(i, 0.0) for i in indices]

            # Print summary stats for the selected data
            if selected_scores:
                max_difficulty = max(selected_scores)
                min_difficulty = min(selected_scores)
                mean_difficulty = sum(selected_scores) / len(selected_scores)
                print(f"Selected dataset size: {len(selected_scores)} / {len(scores)}")
                print(f"Max difficulty score (selected): {max_difficulty}")
                print(f"Min difficulty score (selected): {min_difficulty}")
                print(f"Mean difficulty score (selected): {mean_difficulty:.4f}")

                if tensorboard_writer:
                    tensorboard_writer.add_scalar("Difficulty/mean", mean_difficulty, epoch)
                    tensorboard_writer.add_scalar("Difficulty/max", max_difficulty, epoch)
                    tensorboard_writer.add_scalar("Difficulty/min", min_difficulty, epoch)

        if shuffle:
            shuffle_seed = base_seed + epoch if epoch is not None else base_seed
            random.Random(shuffle_seed).shuffle(indices)

        iterator = tqdm.tqdm(indices) if show_progress else indices

        for idx in iterator:
            try:
                scenario_item = self.get_scenario("train", idx)
            except CorruptedScenarioError as e:
                print(f"Warning: skipping corrupted train scenario at idx {idx}: {e}")
                continue

            if generate_demonstrations_flag:
                demonstrations = self.get_demonstrations(
                    "train",
                    idx,
                    n_trajectories=n_trajectories,
                    discount_factor=discount_factor,
                    seed=seed,
                )
            else:
                demonstrations = []

            yield scenario_item, demonstrations

    def iterate_val(self, show_progress: bool = True):
        """
        Iterate over validation scenarios.

        Args:
            show_progress: Whether to show progress bar

        Yields:
            ScenarioItem - validation scenario
        """
        if self.val_dataset is None:
            raise ValueError("Validation dataset not available")

        iterator = tqdm.tqdm(range(len(self.val_dataset))) if show_progress else range(len(self.val_dataset))

        for idx in iterator:
            try:
                scenario_item = self.get_scenario("val", idx)
            except CorruptedScenarioError as e:
                print(f"Warning: skipping corrupted val scenario at idx {idx}: {e}")
                continue
            yield scenario_item

    def iterate_test(self, show_progress=True, source_filter: Optional[str] = None):
        """
        Iterate over test scenarios, optionally scoped to a single source dataset
        (e.g. "exid_csv_traj_static_costs_normalized").
        """
        if self.test_dataset is None:
            raise ValueError(f"Test dataset {self.test_folder} not available")

        indices = range(len(self.test_dataset))
        if source_filter is not None:
            indices = [i for i in indices if self.test_sources[i] == source_filter]

        iterator = tqdm.tqdm(indices) if show_progress else indices
        for idx in iterator:
            try:
                yield self.get_scenario("test", idx)
            except CorruptedScenarioError as e:
                print(f"Warning: skipping corrupted test scenario at idx {idx}: {e}")
                continue

    def get_test_source_names(self) -> List[str]:
        """Unique source dataset names present in the test split, in first-seen order."""
        seen = []
        for name in self.test_sources:
            if name not in seen:
                seen.append(name)
        return seen

    def clear_cache(self):
        """Clear all caches (environments and demonstrations)."""
        self._env_cache.clear()
        self._demo_cache.clear()
        if self.verbose:
            print("Cache cleared")

    def get_cache_stats(self) -> dict:
        """
        Get statistics about current cache usage.

        Returns:
            Dictionary with cache statistics
        """
        return {
            "environment_cache_size": len(self._env_cache),
            "demonstrations_cache_size": len(self._demo_cache),
            "cache_enabled": self.enable_cache,
        }

    def get_sizes(self) -> dict:
        """
        Get dataset sizes for all splits.

        Returns:
            Dictionary with 'train', 'val', 'test' keys
        """
        return {
            "train": len(self.train_dataset) if self.train_dataset else 0,
            "val": len(self.val_dataset) if self.val_dataset else 0,
            "test": len(self.test_dataset) if self.test_dataset else 0,
        }

    def __len__(self) -> int:
        """Get total dataset size (train + val + test)."""
        sizes = self.get_sizes()
        return sizes["train"] + sizes["val"] + sizes["test"]
