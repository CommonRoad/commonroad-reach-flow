import re
from pathlib import Path
from typing import Any, Dict

from mlflow.data.filesystem_dataset_source import FileSystemDatasetSource

DATASET_ROOT = Path("../../../data/trajectories/dataframes")

FOLDER_PATTERN = re.compile(r"^(?P<dataset>.+)_(?P<split>train|val|test)_(?P<pct>\d+)pct$")

BASE_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = BASE_DIR.parents[2]  # adjust if necessary

DATASET_ROOT = PROJECT_ROOT / "data" / "trajectories" / "dataframes"


class LocalFileSystemDatasetSource(FileSystemDatasetSource):
    train_folder: Path
    val_folder: Path
    test_folder: Path

    dataset_name: str
    data_fraction: float
    dataset_sizes: Dict[str, int]

    def __init__(
        self,
        dataset_name: str,
        train_folder: str | None = None,
        val_folder: str | None = None,
        test_folder: str | None = None,
        data_fraction: float = 1.0,
    ):
        self.train_folder = (
            (DATASET_ROOT / train_folder)
            if train_folder is not None
            else (DATASET_ROOT / f"{dataset_name}_train_{int(data_fraction * 100)}pct")
        )
        self.val_folder = (
            (DATASET_ROOT / val_folder)
            if val_folder is not None
            else (DATASET_ROOT / f"{dataset_name}_val_{int(data_fraction * 100)}pct")
        )
        self.test_folder = (
            (DATASET_ROOT / test_folder)
            if test_folder is not None
            else (DATASET_ROOT / f"{dataset_name}_test_{int(data_fraction * 100)}pct")
        )

        self.data_fraction = data_fraction

        if (
            dataset_name in self.train_folder.name
            and dataset_name in self.val_folder.name
            and dataset_name in self.test_folder.name
        ):
            self.dataset_name = dataset_name
        else:
            self.dataset_name = "custom_dataset"

        self.dataset_sizes = {}
        # loop through folders and find how many files are inside each
        for folder_name, folder in zip(
            ["train", "val", "test"], [self.train_folder, self.val_folder, self.test_folder]
        ):
            if folder.exists() and folder.is_dir():
                self.dataset_sizes[folder_name] = len(list(folder.glob("*ConnCompGraph.parquet")))
            else:
                self.dataset_sizes[folder_name] = 0

    @property
    def uri(self):
        if (
            self.dataset_name in self.train_folder.name
            and self.dataset_name in self.val_folder.name
            and self.dataset_name in self.test_folder.name
        ):
            return f"{self.dataset_name} - {int(self.data_fraction * 100)}pct"
        else:
            return f"{self.dataset_name} - train: {self.train_folder.name}, val: {self.val_folder.name}, test: {self.test_folder.name}"

    @staticmethod
    def _get_source_type() -> str:
        return "LocalFileSystemDatasetSource"

    def load(self, dst_path=None) -> str:
        print("Not downloading dataset source, as it already is on the local filesystem")
        return str(DATASET_ROOT / self.dataset_name)

    @staticmethod
    def _can_resolve(raw_source: str) -> bool:
        """
        Returns True if at least one matching dataset folder exists.
        """
        for folder in DATASET_ROOT.iterdir():
            if not folder.is_dir():
                continue

            m = FOLDER_PATTERN.match(folder.name)
            if m and m.group("dataset") == raw_source:
                return True

        return False

    @classmethod
    def _resolve(cls, raw_source: str) -> "LocalFileSystemDatasetSource":
        if not cls._can_resolve(raw_source):
            return None

        fractions = []

        for folder in DATASET_ROOT.iterdir():
            if not folder.is_dir():
                continue

            m = FOLDER_PATTERN.match(folder.name)
            if m is None:
                continue

            if m.group("dataset") != raw_source:
                continue

            pct = int(m.group("pct"))
            fractions.append(pct / 100.0)

        if not fractions:
            return None

        # choose the largest available fraction
        fraction = max(fractions)

        return cls(dataset_name=raw_source, data_fraction=fraction)

    def to_dict(self) -> dict[Any, Any]:
        return {
            "source": self.dataset_name,
            "data_fraction": self.data_fraction,
            "train_data": str(self.train_folder),
            "val_data": str(self.val_folder),
            "test_data": str(self.test_folder),
            "dataset_sizes": self.dataset_sizes,
        }

    @classmethod
    def from_dict(cls, d: dict[Any, Any]) -> "LocalFileSystemDatasetSource":
        train_folder = Path(d["train_data"])
        val_folder = Path(d["val_data"])
        test_folder = Path(d["test_data"])

        m = FOLDER_PATTERN.match(train_folder.name)

        if m is not None:
            return cls(
                dataset_name=m.group("dataset"),
                data_fraction=int(m.group("pct")) / 100.0,
            )

        # Custom dataset (folders don't follow the standard naming convention)
        return cls(
            source=d.get("name", "custom_dataset"),
            train_folder=str(train_folder),
            val_folder=str(val_folder),
            test_folder=str(test_folder),
            data_fraction=d.get("data_fraction", 1.0),
        )
