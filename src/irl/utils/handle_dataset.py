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


def verify_directory_state(dir_path: Path, planned_files: list, split_label: str) -> bool:
    """
    Checks the state of an existing directory:
    - If it doesn't exist or is completely empty, returns False (proceed to write).
    - If it contains exactly the planned files with matching CSV contents, returns True (skip write).
    - If there is any mismatch in counts, file names, or CSV values, raises a FileExistsError.
    """
    if not dir_path.exists():
        return False

    existing_files = sorted(list(dir_path.glob("*.csv")))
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

        # Match exact CSV contents
        try:
            df_existing = pd.read_csv(existing_file)
            df_planned = pd.read_csv(planned_map[existing_file.name])

            if not df_planned.equals(df_existing):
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

    return True  # Perfect match found; skip writing


def train_val_test_split(
    dataset_dir=None,
    train_size=0.7,
    val_size=0.2,
    test_size=0.1,
    random_state=42,
    link_mode="copy",
    write_train: bool = False,
):
    """
    Split XML files from the dataset directory into train, validation, and test sets using PyTorch.
    """
    if dataset_dir is None:
        dataset_dir = f"../../../{config.folder_path_DF_csv}"  # todo: geht das smoother?

    # Validate split sizes
    assert abs(train_size + val_size + test_size - 1.0) < 1e-10, "Split sizes must sum to 1.0"

    # Set random seed for reproducibility
    torch.manual_seed(random_state)

    file_format = "csv"
    # Get all ConnCompGraph.csv files
    source_path = Path(dataset_dir)
    source_files = sorted(list(source_path.glob(f"*ConnCompGraph.{file_format}")))  # Sort for consistency

    if len(source_files) == 0:
        raise ValueError(f"No {file_format} files found in {dataset_dir}")

    print(f"Found {len(source_files)} {file_format} files")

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

    # Create output directories for val and test (train optional)
    train_dir = Path(f"../../../{config.folder_path_DF_csv_train}")
    val_dir = Path(f"../../../{config.folder_path_DF_csv_val}")
    test_dir = Path(f"../../../{config.folder_path_DF_csv_test}")

    # --- Directory Checks ---
    skip_val = verify_directory_state(val_dir, files_val, "validation")
    skip_test = verify_directory_state(test_dir, files_test, "test")
    skip_train = verify_directory_state(train_dir, files_train, "train") if write_train else True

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
            link_or_copy(file, train_dir / file.name, link_mode=link_mode)
    elif write_train and skip_train:
        print("-> Training directory matches perfectly. Skipping write step.")

    if not skip_val:
        for file in files_val:
            link_or_copy(file, val_dir / file.name, link_mode=link_mode)
    else:
        print("-> Validation directory matches perfectly. Skipping write step.")

    if not skip_test:
        for file in files_test:
            link_or_copy(file, test_dir / file.name, link_mode=link_mode)
    else:
        print("-> Test directory matches perfectly. Skipping write step.")

    # Print summary
    print("\nSplit complete!")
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

        train_files = sorted(train_dir.glob("*ConnCompGraph.csv"))

        if len(train_files) == 0:
            raise ValueError(f"No ConnCompGraph.csv files found in {train_dir}")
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
    skip_subset = verify_directory_state(output_dir, subset_files, "training subset")

    if not skip_subset:
        output_dir.mkdir(parents=True, exist_ok=True)
        print("\nCopying/linking files...")
        for file in subset_files:
            link_or_copy(file, output_dir / file.name, link_mode=link_mode)
    else:
        print(f"\n-> Subset location '{output_dir}' matches subset layout perfectly. Skipping write step.")

    print("\nSubset creation complete!")
    print(f"Subset location: {output_dir}")

    return subset_files


def find_unconverted_files(original_data_dir=None, converted_data_dir=None, save_unconverted_as_csv=True):
    print("=" * 60)
    print("Finding Unconverted Files")
    print("=" * 60)

    if original_data_dir is None:
        original_data_dir = "scenarios/highD_converted_ego"
    if converted_data_dir is None:
        converted_data_dir = "data/trajectories/dataframes/csv_joakim"

    if not os.path.exists(original_data_dir):
        print(f"Error: '{original_data_dir}' directory does not exist!")
        return []

    if not os.path.exists(converted_data_dir):
        print(f"Warning: '{converted_data_dir}' directory does not exist. All files are unconverted.")
        completed_files = set()
    else:
        completed_files = get_filenames(converted_data_dir)

    unconverted_files = []
    for file in os.listdir(original_data_dir):
        filepath = os.path.join(original_data_dir, file)
        if os.path.isfile(filepath):
            filename_without_ext = Path(file).stem
            if filename_without_ext not in completed_files:
                unconverted_files.append(file)

    unconverted_files = sorted(unconverted_files)
    if unconverted_files:
        print(f"\nFound {len(unconverted_files)} unconverted file(s):\n")
    else:
        print("\n✓ All files have been converted!")

    if save_unconverted_as_csv:
        df_incomplete = pd.DataFrame(unconverted_files)
        df_incomplete.to_csv("data/trajectories/dataframes/unconverted_files.csv", index=False)

    print("\n" + "=" * 60)
    return unconverted_files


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
        if os.path.isfile(os.path.join(directory, file)):
            filename = Path(file).stem
            filenames.add(filename[:-14])
    return filenames


if __name__ == "__main__":
    split_dataset = True
    collect_unconverted_files = False

    if split_dataset:
        print("Splitting the dataset")
        try:
            train_files, val_files, test_files = train_val_test_split(
                dataset_dir=None,
                train_size=0.70,
                val_size=0.20,
                test_size=0.10,
                random_state=config.RANDOM_SEED,
                write_train=False,
                link_mode=config.link_mode,
            )

            final_train_dir = Path(f"../../../{config.folder_path_DF_csv_train}")
            print("\nCreating/resampling training subset and writing train files...")
            try:
                subset_files = create_training_subset(
                    train_files=train_files,
                    output_dir=final_train_dir,
                    fraction=config.data_fraction,
                    random_state=42,
                    link_mode=config.link_mode,
                )
            except Exception as e:
                print(f"Error creating training subset: {e}")

        except Exception as e:
            print(f"Error: {e}")

    if collect_unconverted_files:
        print("Collecting unconverted files")
        source_data_dir = "../scenarios/highD_converted_ego"
        converted_data_dir = "../data/trajectories/dataframes/csv_traj_2"
        find_unconverted_files(
            original_data_dir=source_data_dir, converted_data_dir=converted_data_dir, save_unconverted_as_csv=False
        )
