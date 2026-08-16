import re
from pathlib import Path
from typing import Any, Dict, List

from mlflow.data.filesystem_dataset_source import FileSystemDatasetSource

BASE_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = BASE_DIR.parents[2]  # adjust if necessary
DATASET_ROOT = PROJECT_ROOT / "data" / "trajectories" / "dataframes"

FOLDER_PATTERN = re.compile(r"^(?P<dataset>.+)_(?P<split>train|val|test)(?:_(?P<pct>\d+)pct)?$")


class LocalFileSystemDatasetSource(FileSystemDatasetSource):
    train_folders: List[Path]
    val_folders: List[Path]
    test_folders: List[Path]

    dataset_names: List[str]
    data_fractions: List[float]
    dataset_sizes: Dict[str, int]  # merged across all source folders: {"train": n, "val": n, "test": n}

    def __init__(
        self,
        dataset_names: str | List[str],
        train_folders: str | List[str],
        val_folders: str | List[str],
        test_folders: str | List[str],
        data_fractions: float | List[float] = 1.0,
    ):
        if isinstance(dataset_names, str):
            dataset_names = [dataset_names]
        if isinstance(train_folders, str):
            train_folders = [train_folders]
        if isinstance(val_folders, str):
            val_folders = [val_folders]
        if isinstance(test_folders, str):
            test_folders = [test_folders]
        if isinstance(data_fractions, (int, float)):
            data_fractions = [data_fractions] * len(dataset_names)

        if not (
            len(dataset_names) == len(train_folders) == len(val_folders) == len(test_folders) == len(data_fractions)
        ):
            raise ValueError(
                f"dataset_names ({len(dataset_names)}), train_folders ({len(train_folders)}), "
                f"val_folders ({len(val_folders)}), test_folders ({len(test_folders)}), and "
                f"data_fractions ({len(data_fractions)}) must all be the same length"
            )

        self.dataset_names = dataset_names
        self.data_fractions = data_fractions
        self.train_folders = [DATASET_ROOT / f for f in train_folders]
        self.val_folders = [DATASET_ROOT / f for f in val_folders]
        self.test_folders = [DATASET_ROOT / f for f in test_folders]

        # merged counts across all source folders, per split
        self.dataset_sizes = {}
        for split_name, folders in zip(
            ["train", "val", "test"], [self.train_folders, self.val_folders, self.test_folders]
        ):
            count = 0
            for folder in folders:
                if folder.exists() and folder.is_dir():
                    count += len(list(folder.glob("*ConnCompGraph.parquet")))
            self.dataset_sizes[split_name] = count

    @property
    def uri(self):
        # e.g. "exid_csv_traj_static_costs_normalized:100pct + highd_csv_traj_static_costs_normalized:50pct"
        parts = [f"{n}:{int(f * 100)}pct" for n, f in zip(self.dataset_names, self.data_fractions)]
        return " + ".join(parts)

    @staticmethod
    def _get_source_type() -> str:
        return "LocalFileSystemDatasetSource"

    def load(self, dst_path=None) -> str:
        print("Not downloading dataset source, as it already is on the local filesystem")
        return str(DATASET_ROOT)

    @staticmethod
    def _can_resolve(raw_source: str) -> bool:
        """raw_source is the merged uri string, e.g. 'exid:100pct + highd:50pct'."""
        return " + " in raw_source or bool(FOLDER_PATTERN.match(raw_source))

    @classmethod
    def _resolve(cls, raw_source: str) -> "LocalFileSystemDatasetSource":
        parts = [p.strip() for p in raw_source.split("+")]
        dataset_names, data_fractions = [], []
        for part in parts:
            name, _, pct = part.partition(":")
            dataset_names.append(name.strip())
            data_fractions.append(int(pct.strip().rstrip("pct")) / 100.0 if pct else 1.0)

        def _default_folder(name: str, split: str, frac: float) -> str:
            suffix = f"_{int(frac * 100)}pct" if frac < 1.0 else ""
            return f"{name}_{split}{suffix}"

        train_folders = [_default_folder(n, "train", f) for n, f in zip(dataset_names, data_fractions)]
        val_folders = [_default_folder(n, "val", f) for n, f in zip(dataset_names, data_fractions)]
        test_folders = [_default_folder(n, "test", f) for n, f in zip(dataset_names, data_fractions)]

        return cls(
            dataset_names=dataset_names,
            train_folders=train_folders,
            val_folders=val_folders,
            test_folders=test_folders,
            data_fractions=data_fractions,
        )

    def to_dict(self) -> dict[Any, Any]:
        return {
            "sources": self.dataset_names,
            "data_fractions": self.data_fractions,
            "train_data": [str(f) for f in self.train_folders],
            "val_data": [str(f) for f in self.val_folders],
            "test_data": [str(f) for f in self.test_folders],
            "dataset_sizes": self.dataset_sizes,
        }

    @classmethod
    def from_dict(cls, d: dict[Any, Any]) -> "LocalFileSystemDatasetSource":
        return cls(
            dataset_names=d["sources"],
            train_folders=d["train_data"],
            val_folders=d["val_data"],
            test_folders=d["test_data"],
            data_fractions=d["data_fractions"],
        )
