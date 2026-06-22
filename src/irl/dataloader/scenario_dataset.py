"""
ScenarioDataset and related classes for loading ReachGraphMDP environments from CSV files.
"""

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
    filename: str - original CSV filename
    features: torch.Tensor - feature matrix of shape (n_states, n_features)
    transition_probabilities: torch.Tensor - transition probabilities of shape (n_states, n_states, n_actions)
    reward: torch.Tensor - reward vector of shape (n_states,)
    initial_state_distribution: torch.distributions.Categorical - initial state distribution
"""


class ScenarioDataset:
    """
    Dataset class for loading ReachGraphMDP scenarios from CSV files.

    This class handles the creation and management of individual scenarios,
    each comprising an MDP environment loaded from a CSV file containing
    a Connected Component Graph representation.
    """

    def __init__(
        self,
        csv_filepaths: list,
        initial_state_distribution: int = 0,
        render_mode: str = "rgb_array",
        validate_csv: bool = False,
    ):
        """
        Initialize the ScenarioDataset.

        Args:
            csv_filepaths: List of absolute paths to CSV scenario files
            initial_state_distribution: Initial state for environments (int index or tensor)
            render_mode: Render mode for environments ("human" or "rgb_array")
            validate_csv: Whether to validate CSV structure before loading

        Raises:
            ValueError: If csv_filepaths is empty or invalid paths provided
            FileNotFoundError: If any CSV file does not exist
        """
        if not csv_filepaths:
            raise ValueError("csv_filepaths cannot be empty")

        self.csv_filepaths = [Path(fp) for fp in csv_filepaths]
        self.initial_state_distribution = initial_state_distribution
        self.render_mode = render_mode
        self.validate_csv = validate_csv

        # Validate all paths exist
        for fp in self.csv_filepaths:
            if not fp.exists():
                raise FileNotFoundError(f"CSV file not found: {fp}")

    def __len__(self) -> int:
        """Return the number of scenarios in the dataset."""
        return len(self.csv_filepaths)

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
        if idx < 0 or idx >= len(self.csv_filepaths):
            raise IndexError(f"Scenario index {idx} out of range [0, {len(self.csv_filepaths)-1}]")

        csv_filepath = self.csv_filepaths[idx]

        try:
            # Create the MDP environment for this scenario
            base_env = ReachGraphMDP(
                initial_state_distribution=self.initial_state_distribution,
                render_mode=self.render_mode,
                csv_filepath=str(csv_filepath),
            )
            env = maybe_wrap_with_history(base_env)

            # Extract scenario data from the environment
            scenario_item = ScenarioItem(
                env=env,
                filename=csv_filepath.name,
                features=env.feature_matrix,
                transition_probabilities=env.transition_probabilities,
                reward=env.reward,
                initial_state_distribution=env.initial_state_distribution,
            )

            if config.verbose:
                print(
                    f"Loaded scenario {csv_filepath.name}: "
                    f"n_states={env.n_states}, n_actions={env.n_actions}, n_features={env.n_features}"
                )

            return scenario_item

        except Exception as e:
            raise RuntimeError(f"Failed to load scenario from {csv_filepath}: {str(e)}") from e

    def get_by_filename(self, filename: str) -> ScenarioItem:
        """
        Load a scenario by its filename.

        Args:
            filename: Name of the CSV file (without full path)

        Returns:
            ScenarioItem containing environment and scenario data

        Raises:
            FileNotFoundError: If filename not found in dataset
        """
        for idx, fp in enumerate(self.csv_filepaths):
            if fp.name == filename:
                return self[idx]
        raise FileNotFoundError(f"Scenario with filename '{filename}' not found in dataset")
