"""
ScenarioDataLoader for managing scenario data with caching and split handling.
"""

import hashlib
import json
import os
import pickle
import random
from pathlib import Path
from typing import List, Optional

import tqdm

from irl.dataloader.scenario_dataset import ScenarioDataset, ScenarioItem
from irl.expert_trajectories import generate_demonstrations
from irl.utils import config
from irl.value_iteration import ValueIterationAgent


class ScenarioDataLoader:
    """
    Main dataloader for IRL training and inference.

    Manages loading scenarios with environment creation, caching of environments
    and demonstrations, and provides convenient iteration over data splits.
    """

    def __init__(
        self,
        train_folder: Optional[str] = None,
        val_folder: Optional[str] = None,
        test_folder: Optional[str] = None,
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

        # Set default folders from config if not provided
        if train_folder is None:
            train_folder = f"../../{config.folder_path_DF_train}"
        if val_folder is None:
            val_folder = f"../../{config.folder_path_DF_val}"
        if test_folder is None:
            test_folder = f"../../{config.folder_path_DF_test}"

        self.train_folder = Path(train_folder)
        self.val_folder = Path(val_folder)
        self.test_folder = Path(test_folder)

        # Initialize datasets for each split
        self.train_dataset = self._init_dataset(self.train_folder, train_files, "train")
        self.val_dataset = self._init_dataset(self.val_folder, val_files, "val")
        self.test_dataset = self._init_dataset(self.test_folder, test_files, "test")

        # Initialize caches
        self._env_cache = {}
        self._demo_cache = {}

        if self.verbose:
            train_size = len(self.train_dataset) if self.train_dataset else 0
            val_size = len(self.val_dataset) if self.val_dataset else 0
            test_size = len(self.test_dataset) if self.test_dataset else 0
            print(f"ScenarioDataLoader initialized: " f"{train_size} train, {val_size} val, {test_size} test scenarios")

    def _init_dataset(
        self, folder: Path, filenames: Optional[List[str]] = None, split_name: str = ""
    ) -> Optional[ScenarioDataset]:
        """
        Initialize a dataset for a given folder and optional file list.

        Args:
            folder: Path to dataset folder
            filenames: Optional list of filenames to load (loads all if None)
            split_name: Name of split (for logging)

        Returns:
            ScenarioDataset or None if folder doesn't exist
        """
        if not folder.exists():
            if self.verbose:
                print(f"Warning: {split_name} folder not found: {folder}")
            return None

        # Get file list
        if filenames is None:
            # Load all parquet files from folder
            parquet_files = sorted([f for f in folder.iterdir() if f.suffix == ".parquet"])
        else:
            # Load specific files
            parquet_files = [folder / fname for fname in filenames]
            # Validate all files exist
            missing_files = [f for f in parquet_files if not f.exists()]
            if missing_files:
                raise FileNotFoundError(f"Missing files in {split_name}: {missing_files}")

        if not parquet_files:
            if self.verbose:
                print(f"Warning: No Parquet files found in {split_name} folder: {folder}")
            return None

        dataset = ScenarioDataset(
            parquet_filepaths=[str(f) for f in parquet_files],
            initial_state_distribution=self.initial_state_distribution,
            render_mode=self.render_mode,
        )

        if self.verbose:
            print(f"Initialized {split_name} dataset with {len(dataset)} scenarios")

        return dataset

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

        # Get folder path from config for this split
        folder_config_key = f"folder_path_DF_{dataset_name}"
        folder_path = getattr(config, folder_config_key, "unknown")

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
            "folder_path": str(folder_path),
            "mtime": mtime,
            "road_network_mtime": road_network_mtime,
            "obstacles_mtime": obstacles_mtime,
            "n_trajectories": n_trajectories,
            "discount_factor": discount_factor,
            "seed": seed,
            "use_history_augmented_mdp": getattr(config, "USE_HISTORY_AUGMENTED_MDP", False),
            "history_length": getattr(config, "HISTORY_AUGMENTED_DEPTH", 1),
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

        Yields:
            Tuple[ScenarioItem, List] - (scenario, demonstrations or empty list)
        """
        if self.train_dataset is None:
            raise ValueError(f"Training dataset {self.train_folder} not available")

        base_seed = seed if seed is not None else config.SEED
        indices = list(range(len(self.train_dataset)))

        if shuffle:
            shuffle_seed = base_seed + epoch if epoch is not None else base_seed
            random.Random(shuffle_seed).shuffle(indices)

        iterator = tqdm.tqdm(indices) if show_progress else indices

        for idx in iterator:
            scenario_item = self.get_scenario("train", idx)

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
            scenario_item = self.get_scenario("val", idx)
            yield scenario_item

    def iterate_test(self, show_progress: bool = True):
        """
        Iterate over test scenarios.

        Args:
            show_progress: Whether to show progress bar

        Yields:
            ScenarioItem - test scenario
        """
        if self.test_dataset is None:
            raise ValueError(f"Test dataset {self.test_folder} not available")

        iterator = tqdm.tqdm(range(len(self.test_dataset))) if show_progress else range(len(self.test_dataset))

        for idx in iterator:
            scenario_item = self.get_scenario("test", idx)
            yield scenario_item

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
