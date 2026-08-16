"""
Created on 02.12.25
by: jokkus
"""

import os
import shutil
from pathlib import Path

import config
import pandas as pd
import torch


def _tensor_dicts_equal(a: dict, b: dict) -> bool:
    if a.keys() != b.keys():
        return False
    return all(torch.equal(a[k], b[k]) for k in a)


def verify_directory_state(dir_path: Path, planned_files: list, split_label: str) -> bool:
    """
    Checks the state of an existing directory:
    - If it doesn't exist or is completely empty, returns False (proceed to write).
    - If it contains exactly the planned files with matching contents, returns True (skip write).
    - If there is any mismatch in counts, file names, or contents, raises a FileExistsError.
    """
    if not dir_path.exists():
        return False

    existing_files = sorted(f for f in dir_path.glob("*") if f.suffix in (".parquet", ".pt"))
    if not existing_files:
        return False  # Existing directory is empty; safe to write

    # 1. Structural Validation: Count Mismatch
    if len(existing_files) != len(planned_files):
        raise FileExistsError(
            f"Directory '{dir_path}' already contains files for the {split_label} split, "
            f"but the file count ({len(existing_files)}) does not match the planned split ({len(planned_files)}). "
            f"Please clear or delete it before running the script to prevent overwriting."
        )

    # 2. Content & Identity Validation
    planned_map = {f.name: f for f in planned_files}
    for existing_file in existing_files:
        if existing_file.name not in planned_map:
            raise FileExistsError(
                f"Directory '{dir_path}' contains unexpected file '{existing_file.name}' "
                f"not present in the newly generated {split_label} split. "
                f"Please clear or delete it before running the script to prevent overwriting."
            )

        planned_file = planned_map[existing_file.name]
        try:
            if existing_file.suffix == ".parquet":
                matches = pd.read_parquet(planned_file).equals(pd.read_parquet(existing_file))
            else:  # ".pt"
                matches = _tensor_dicts_equal(
                    torch.load(planned_file, weights_only=True),
                    torch.load(existing_file, weights_only=True),
                )

            if not matches:
                raise FileExistsError(
                    f"Directory '{dir_path}' contains '{existing_file.name}', but its contents "
                    f"differ from the source dataset. "
                    f"Please clear or delete it before running the script to prevent overwriting."
                )
        except FileExistsError:
            raise
        except Exception as e:
            raise FileExistsError(
                f"Could not verify consistency of '{existing_file.name}' due to an unexpected error: {e}. "
                f"Please clear or delete it before running the script to prevent overwriting."
            )

    return True


def get_companion_files(comp_graph_file: Path) -> list[Path]:
    """
    Given a *_ConnCompGraph.parquet file, return every file belonging to that
    scenario: the ConnCompGraph file itself plus any tensor companions
    (currently RoadNetwork.pt; extend this list as more companions are added,
    e.g. Obstacles.pt).
    """
    files = [comp_graph_file]

    road_network_file = comp_graph_file.with_name(
        comp_graph_file.name.replace("_ConnCompGraph.parquet", "_RoadNetwork.pt")
    )
    if road_network_file.exists():
        files.append(road_network_file)
    else:
        print(f"Warning: no companion road network file found for {comp_graph_file.name}")

    obstacles_file = comp_graph_file.with_name(comp_graph_file.name.replace("_ConnCompGraph.parquet", "_Obstacles.pt"))
    if obstacles_file.exists():
        files.append(obstacles_file)
    else:
        print(f"Warning: no companion obstacle file found for {comp_graph_file.name}")

    return files


def train_val_test_split(
    dataset_dir,
    train_dir,
    val_dir,
    test_dir,
    train_size=0.7,
    val_size=0.2,
    test_size=0.1,
    random_state=42,
    link_mode="copy",
    write_train: bool = False,
):
    """
    Split ConnCompGraph files from a single source dataset directory into
    train, validation, and test sets.
    """
    assert abs(train_size + val_size + test_size - 1.0) < 1e-10, "Split sizes must sum to 1.0"

    # Set random seed for reproducibility
    torch.manual_seed(random_state)

    # Get all ConnCompGraph.parquet files
    source_path = Path(dataset_dir)
    file_format = "parquet"
    source_files = sorted(list(source_path.glob(f"*ConnCompGraph.{file_format}")))

    if len(source_files) == 0:
        raise ValueError(f"No {file_format} files found in {dataset_dir}")

    print(f"Found {len(source_files)} {file_format} files in {dataset_dir}")

    # Create random permutation of indices (now over the subset)
    n_files = len(source_files)
    indices = torch.randperm(n_files).tolist()

    # Calculate split points
    n_train = int(n_files * train_size)
    n_val = int(n_files * val_size)

    # Split indices
    train_indices = indices[:n_train]
    val_indices = indices[n_train : n_train + n_val]
    test_indices = indices[n_train + n_val :]

    # Get file lists for each split
    files_train = [source_files[i] for i in train_indices]
    files_val = [source_files[i] for i in val_indices]
    files_test = [source_files[i] for i in test_indices]

    train_dir = Path(train_dir)
    val_dir = Path(val_dir)
    test_dir = Path(test_dir)

    # --- Directory Checks ---
    planned_train: list[Path] = []
    for file in files_train:
        planned_train.extend(get_companion_files(file))

    planned_val: list[Path] = []
    for file in files_val:
        planned_val.extend(get_companion_files(file))

    planned_test: list[Path] = []
    for file in files_test:
        planned_test.extend(get_companion_files(file))

    skip_val = verify_directory_state(val_dir, planned_val, "validation")
    skip_test = verify_directory_state(test_dir, planned_test, "test")
    skip_train = verify_directory_state(train_dir, planned_train, "train") if write_train else True

    # Create directories if needed and not skipping
    if not skip_val:
        val_dir.mkdir(parents=True, exist_ok=True)
    if not skip_test:
        test_dir.mkdir(parents=True, exist_ok=True)
    if write_train and not skip_train:
        train_dir.mkdir(parents=True, exist_ok=True)

    # Copy files to respective directories
    print("\nCopying/linking files...")

    if write_train and not skip_train:
        for file in files_train:
            for companion in get_companion_files(file):
                link_or_copy(companion, train_dir / companion.name, link_mode=link_mode)
    elif write_train and skip_train:
        print("-> Training directory matches perfectly. Skipping write step.")

    if not skip_val:
        for file in files_val:
            for companion in get_companion_files(file):
                link_or_copy(companion, val_dir / companion.name, link_mode=link_mode)
    else:
        print("-> Validation directory matches perfectly. Skipping write step.")

    if not skip_test:
        for file in files_test:
            for companion in get_companion_files(file):
                link_or_copy(companion, test_dir / companion.name, link_mode=link_mode)
    else:
        print("-> Test directory matches perfectly. Skipping write step.")

    print(f"\nSplit complete for {dataset_dir}!")
    print(f"Training set: {len(files_train)} files ({len(files_train) / n_files * 100:.1f}%)")
    print(f"Validation set: {len(files_val)} files ({len(files_val) / n_files * 100:.1f}%)")
    print(f"Test set: {len(files_test)} files ({len(files_test) / n_files * 100:.1f}%)")

    return files_train, files_val, files_test


def create_training_subset(
    train_dir=None,
    output_dir=None,
    fraction=1.0,
    random_state=42,
    link_mode="copy",
    train_files=None,
):
    """
    Create a smaller training subset from an existing training split.
    """
    if output_dir is None:
        raise ValueError("output_dir must be provided")

    if not 0.0 < fraction <= 1.0:
        raise ValueError("fraction must be in (0, 1]")

    output_dir = Path(output_dir)

    if train_files is None:
        if train_dir is None:
            raise ValueError("train_dir must be provided when train_files is not given")

        train_dir = Path(train_dir)
        if not train_dir.exists():
            raise ValueError(f"Training directory does not exist: {train_dir}")

        train_files = sorted(train_dir.glob("*ConnCompGraph.parquet"))

        if len(train_files) == 0:
            raise ValueError(f"No ConnCompGraph.parquet files found in {train_dir}")
    else:
        train_files = [Path(p) for p in train_files]
        if len(train_files) == 0:
            raise ValueError("train_files was provided but is empty")

    print("=" * 60)
    print("Creating training subset")
    print("=" * 60)

    print(f"Original training files: {len(train_files)}")

    torch.manual_seed(random_state)
    permutation = torch.randperm(len(train_files))
    n_subset = max(1, int(len(train_files) * fraction))
    subset_indices = permutation[:n_subset]
    subset_files = [train_files[i] for i in subset_indices.tolist()]

    print(f"Using {len(subset_files)} files ({fraction * 100:.1f}% of training data)")

    # Validate subset folder state before modifying anything
    planned_subset: list[Path] = []
    for file in subset_files:
        companion_files = get_companion_files(file)
        planned_subset.extend(companion_files)
    skip_subset = verify_directory_state(output_dir, planned_subset, "training subset")

    if not skip_subset:
        output_dir.mkdir(parents=True, exist_ok=True)
        print("\nCopying/linking files...")
        for file in subset_files:
            companion_files = get_companion_files(file)
            for companion in companion_files:
                link_or_copy(companion, output_dir / companion.name, link_mode=link_mode)
    else:
        print(f"\n-> Subset location '{output_dir}' matches subset layout perfectly. Skipping write step.")

    print("\nSubset creation complete!")
    print(f"Subset location: {output_dir}")

    return subset_files


def link_or_copy(src: Path, dst: Path, link_mode: str = "copy"):
    if dst.exists() or dst.is_symlink():
        dst.unlink()

    if link_mode == "copy":
        shutil.copy2(src, dst)
    elif link_mode == "symlink":
        raise ValueError(
            "Currently not supporting symlinks to avoid confusion with deletion. If you want to use symlinks, please implement this case in the code."
        )
    elif link_mode == "hardlink":
        os.link(src.resolve(), dst)
    else:
        raise ValueError(f"Unknown link_mode: {link_mode}")


def get_filenames(directory):
    if not os.path.exists(directory):
        return set()

    filenames = set()
    for file in os.listdir(directory):
        full_path = os.path.join(directory, file)
        if os.path.isfile(full_path) and file.endswith("_ConnCompGraph.parquet"):
            filename = Path(file).stem
            filenames.add(filename[:-14])  # strip "_ConnCompGraph"
    return filenames


if __name__ == "__main__":
    print("Splitting the datasets")

    for dataset_folder, train_dir, val_dir, test_dir, fraction in zip(
        config.folder_path_DF,
        config.folder_path_DF_train,
        config.folder_path_DF_val,
        config.folder_path_DF_test,
        config.data_fraction,
    ):
        print("=" * 60)
        print(f"Processing source: {dataset_folder}")
        print("=" * 60)

        source_dir = f"../../../{dataset_folder}"
        final_train_dir = Path(f"../../../{train_dir}")
        final_val_dir = Path(f"../../../{val_dir}")
        final_test_dir = Path(f"../../../{test_dir}")

        try:
            train_files, val_files, test_files = train_val_test_split(
                dataset_dir=source_dir,
                train_dir=final_train_dir,
                val_dir=final_val_dir,
                test_dir=final_test_dir,
                train_size=config.train_percentage,
                val_size=config.val_percentage,
                test_size=config.test_percentage,
                random_state=config.RANDOM_SEED,
                write_train=False,
                link_mode=config.link_mode,
            )
        except Exception as e:
            print(f"Error splitting {dataset_folder}: {e}")
            continue

        print(f"\nCreating/resampling training subset ({fraction * 100:.1f}%) and writing train files...")
        try:
            create_training_subset(
                train_files=train_files,
                output_dir=final_train_dir,
                fraction=fraction,
                random_state=42,
                link_mode=config.link_mode,
            )
        except Exception as e:
            print(f"Error creating training subset for {dataset_folder}: {e}")
