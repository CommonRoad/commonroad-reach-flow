"""
ScenarioDataset and related classes for loading ReachGraphMDP environments from parquet and pt files.
"""

import pickle as pickle_module
from collections import namedtuple
from pathlib import Path

from irl.environmets.cr_mdp import ReachGraphMDP
from irl.environmets.history_augmented_mdp import maybe_wrap_with_history
from irl.utils import config

ScenarioItem = namedtuple(
    "ScenarioItem",
    [
        "env",
        "filename",
        "source_folder",
        "features",
        "transition_probabilities",
        "reward",
        "initial_state_distribution",
    ],
)
"""
Named tuple containing a loaded scenario with its environment and data.

Attributes:
    env: ReachGraphMDP environment instance
    filename: str - original dataframe filename
    features: torch.Tensor - feature matrix of shape (n_states, n_features)
    transition_probabilities: torch.Tensor - transition probabilities of shape (n_states, n_states, n_actions)
    reward: torch.Tensor - reward vector of shape (n_states,)
    initial_state_distribution: torch.distributions.Categorical - initial state distribution
"""


class CorruptedScenarioError(Exception):
    """Raised when a scenario's underlying files (parquet, road network, obstacles)
    fail to load or deserialize, e.g. due to an incomplete/corrupted save."""

    pass


class ScenarioDataset:
    """
    Dataset class for loading ReachGraphMDP scenarios from parquet and pt files.

    This class handles the creation and management of individual scenarios,
    each comprising an MDP environment loaded from a parquet and one or multiple pt file containing
    a Connected Component Graph representation and scenario features like road network (as Pytorch Tensor).
    """

    def __init__(
        self,
        parquet_filepaths: list,
        initial_state_distribution: int = 0,
        render_mode: str = "rgb_array",
        validate_dataframe_file: bool = False,
    ):
        """
        Initialize the ScenarioDataset.

        Args:
            parquet_filepaths: List of absolute paths to parquet scenario files
            initial_state_distribution: Initial state for environments (int index or tensor)
            render_mode: Render mode for environments ("human" or "rgb_array")
            validate_dataframe_file: Whether to validate parquet structure before loading

        Raises:
            ValueError: If parquet_filepaths is empty or invalid paths provided
            FileNotFoundError: If any parquet file does not exist
        """
        if not parquet_filepaths:
            raise ValueError("parquet_filepaths cannot be empty")

        self.parquet_filepaths = [Path(fp) for fp in parquet_filepaths]
        self.initial_state_distribution = initial_state_distribution
        self.render_mode = render_mode
        self.validate_dataframe_file = validate_dataframe_file

        # Validate all paths exist
        for fp in self.parquet_filepaths:
            if not fp.exists():
                raise FileNotFoundError(f"Scenario file not found: {fp}")

            road_network_fp = fp.with_name(fp.name.replace("_ConnCompGraph.parquet", "_RoadNetwork.pt"))
            if not road_network_fp.exists():
                raise FileNotFoundError(
                    f"Missing companion road network file for {fp.name}: expected {road_network_fp}"
                )

            obstacles_fp = fp.with_name(fp.name.replace("_ConnCompGraph.parquet", "_Obstacles.pt"))
            if not obstacles_fp.exists():
                print(f"Warning: missing companion obstacle file for {fp.name}: expected {obstacles_fp}")

    def __len__(self) -> int:
        """Return the number of scenarios in the dataset."""
        return len(self.parquet_filepaths)

    def __getitem__(self, idx: int) -> ScenarioItem:
        """
        Load and return a scenario at the given index.

        Args:
            idx: Index of the scenario to load

        Returns:
            ScenarioItem containing environment and scenario data

        Raises:
            IndexError: If index is out of bounds
            Exception: If environment creation fails
        """
        if idx < 0 or idx >= len(self.parquet_filepaths):
            raise IndexError(f"Scenario index {idx} out of range [0, {len(self.parquet_filepaths) - 1}]")

        parquet_filepath = self.parquet_filepaths[idx]

        try:
            # Create the MDP environment for this scenario
            base_env = ReachGraphMDP(
                initial_state_distribution=self.initial_state_distribution,
                render_mode=self.render_mode,
                parquet_filepath=str(parquet_filepath),
            )
            env = maybe_wrap_with_history(base_env)

            # Extract scenario data from the environment
            scenario_item = ScenarioItem(
                env=env,
                filename=parquet_filepath.name,
                source_folder=str(parquet_filepath.parent),
                features=env.feature_matrix,
                transition_probabilities=env.transition_probabilities,
                reward=env.reward,
                initial_state_distribution=env.initial_state_distribution,
            )

            if config.verbose:
                print(
                    f"Loaded scenario {parquet_filepath.name}: "
                    f"n_states={env.n_states}, n_actions={env.n_actions}, n_features={env.n_features}"
                )

            return scenario_item

        except (pickle_module.UnpicklingError, EOFError, RuntimeError) as e:
            # torch.load on a truncated/corrupted .pt file typically raises

            # UnpicklingError, EOFError, or a RuntimeError from the C++ side

            raise CorruptedScenarioError(f"Corrupted or unreadable scenario data at {parquet_filepath}: {e}") from e

        except Exception as e:
            # anything else is a real bug - don't mask it as "corrupted"

            raise RuntimeError(f"Failed to load scenario from {parquet_filepath}: {e}") from e

        return ScenarioItem(...)

    def get_by_filename(self, filename: str) -> ScenarioItem:
        """
        Load a scenario by its filename.

        Args:
            filename: Name of the parquet file (without full path)

        Returns:
            ScenarioItem containing environment and scenario data

        Raises:
            FileNotFoundError: If filename not found in dataset
        """
        for idx, fp in enumerate(self.parquet_filepaths):
            if fp.name == filename:
                return self[idx]
        raise FileNotFoundError(f"Scenario with filename '{filename}' not found in dataset")
