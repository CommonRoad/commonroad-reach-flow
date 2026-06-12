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


def train_val_test_split(
    dataset_dir=None,
    train_size=0.7,
    val_size=0.2,
    test_size=0.1,
    random_state=42,
    data_fraction=1.0,
    link_mode="copy",
):
    """
    Split XML files from the dataset directory into train, validation, and test sets using PyTorch.

    Parameters:
    -----------
    dataset_dir : str
        Path to directory containing dataset files
    train_size : float
        Proportion of files for training (default: 0.7)
    val_size : float
        Proportion of files for validation (default: 0.2)
    test_size : float
        Proportion of files for testing (default: 0.1)
    random_state : int
        Random seed for reproducibility
    data_fraction : float
        Fraction of the *total* dataset to use before splitting (default: 1.0, i.e. all files).
        E.g. 0.1 will randomly select 10% of the available files, and only those
        will be divided into train/val/test according to the given proportions.
    """
    if dataset_dir is None:
        dataset_dir = f"../../../{config.folder_path_DF_csv}"  # todo: geht das smoother?

    # Validate split sizes
    assert abs(train_size + val_size + test_size - 1.0) < 1e-10, "Split sizes must sum to 1.0"
    assert 0.0 < data_fraction <= 1.0, "data_fraction must be in (0, 1]"

    # Set random seed for reproducibility
    torch.manual_seed(random_state)

    file_format = "csv"
    # Get all ConnCompGraph.csv files
    source_path = Path(dataset_dir)
    source_files = sorted(list(source_path.glob(f"*ConnCompGraph.{file_format}")))  # Sort for consistency

    if len(source_files) == 0:
        raise ValueError(f"No {file_format} files found in {dataset_dir}")

    print(f"Found {len(source_files)} {file_format} files")

    # --- Subsample the dataset before splitting ---
    n_total = len(source_files)
    if data_fraction < 1.0:
        n_subset = max(1, int(n_total * data_fraction))
        subset_indices = torch.randperm(n_total)[:n_subset].tolist()
        source_files = [source_files[i] for i in subset_indices]
        print(f"Using {len(source_files)} of {n_total} files ({data_fraction * 100:.1f}%)")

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

    # Create output directories
    train_dir = Path(f"../../../{config.folder_path_DF_csv_train}")
    val_dir = Path(f"../../../{config.folder_path_DF_csv_val}")
    test_dir = Path(f"../../../{config.folder_path_DF_csv_test}")

    for dir_path in [train_dir, val_dir, test_dir]:
        dir_path.mkdir(parents=True, exist_ok=True)

    # Copy files to respective directories
    print("\nCopying/linking files...")

    for file in files_train:
        link_or_copy(file, train_dir / file.name, link_mode=link_mode)

    for file in files_val:
        link_or_copy(file, val_dir / file.name, link_mode=link_mode)

    for file in files_test:
        link_or_copy(file, test_dir / file.name, link_mode=link_mode)

    # Print summary
    print("\nSplit complete!")
    print(f"Training set: {len(files_train)} files ({len(files_train) / n_files * 100:.1f}%)")
    print(f"Validation set: {len(files_val)} files ({len(files_val) / n_files * 100:.1f}%)")
    print(f"Test set: {len(files_test)} files ({len(files_test) / n_files * 100:.1f}%)")
    print(f"\nFiles copied to: {train_dir}, {val_dir}, {test_dir}")

    return files_train, files_val, files_test


def find_unconverted_files(original_data_dir=None, converted_data_dir=None, save_unconverted_as_csv=True):
    """
    Find files in the source directory that don't have corresponding converted files in different directory.
    NB: The filepath to save the CSV containing the unconverted files is hardcoded.
    :param original_data_dir: Path to the directory with original source files
    :param converted_data_dir: Path to the directory with converted files
    :param save_unconverted_as_csv: Bool whether unconverted files should be saved as a CSV list
    :return: List of unconverted filenames with their original extensions
    """
    print("=" * 60)
    print("Finding Unconverted Files")
    print("=" * 60)

    if original_data_dir is None:
        original_data_dir = "scenarios/highD_converted_ego"
    if converted_data_dir is None:
        converted_data_dir = "data/trajectories/dataframes/csv_joakim"

    # Check if directories exist
    if not os.path.exists(original_data_dir):
        print(f"Error: '{original_data_dir}' directory does not exist!")
        return []

    if not os.path.exists(converted_data_dir):
        print(f"Warning: '{converted_data_dir}' directory does not exist. All files are unconverted.")
        completed_files = set()
    else:
        # Get completed filenames (without extension)
        completed_files = get_filenames(converted_data_dir)

    # Find unconverted files
    unconverted_files = []
    for file in os.listdir(original_data_dir):
        filepath = os.path.join(original_data_dir, file)
        if os.path.isfile(filepath):
            filename_without_ext = Path(file).stem
            if filename_without_ext not in completed_files:
                unconverted_files.append(file)

    unconverted_files = sorted(unconverted_files)
    # Display results
    if unconverted_files:
        print(f"\nFound {len(unconverted_files)} unconverted file(s):\n")
        # for i, filename in enumerate(unconverted_files, 1):
        #     print(f"  {i}. {filename}")
    else:
        print("\n✓ All files have been converted!")

    if save_unconverted_as_csv:
        df_incomplete = pd.DataFrame(unconverted_files)
        df_incomplete.to_csv("data/trajectories/dataframes/unconverted_files.csv", index=False)

    print("\n" + "=" * 60)

    return unconverted_files


def link_or_copy(src: Path, dst: Path, link_mode: str = "copy"):
    """
    Place a file at dst, either by copying, symlinking, or hardlinking from src.

    :param src: Source file path
    :param dst: Destination file path
    :param link_mode: One of "copy", "symlink", "hardlink"
    """
    if dst.exists() or dst.is_symlink():
        dst.unlink()

    if link_mode == "copy":
        shutil.copy2(src, dst)
    # currently don't support symlink to avoid deletion confusion
    elif link_mode == "symlink":
        raise ValueError(
            "Currently not supporting symlinks to avoid confusion with deletion. If you want to use symlinks, please implement this case in the code."
        )
    #     os.symlink(src.resolve(), dst)
    elif link_mode == "hardlink":
        os.link(src.resolve(), dst)
    else:
        raise ValueError(f"Unknown link_mode: {link_mode}")


def get_filenames(directory):
    """
    Get all filenames (without extension) from a directory.

    :param directory: Path to the directory
    :return Set of filenames without extensions
    """
    if not os.path.exists(directory):
        return set()

    filenames = set()
    for file in os.listdir(directory):
        if os.path.isfile(os.path.join(directory, file)):
            # Get filename without extension
            filename = Path(file).stem
            filenames.add(filename[:-14])

    return filenames


# Split dataset
if __name__ == "__main__":
    split_dataset = True
    collect_unconverted_files = False

    if split_dataset:
        print("Splitting the dataset")
        # Perform the split
        try:
            train_files, val_files, test_files = train_val_test_split(
                dataset_dir=None,
                train_size=0.70,
                val_size=0.20,
                test_size=0.10,
                random_state=42,
                data_fraction=config.data_fraction,
                link_mode=config.link_mode,
            )
        except Exception as e:
            print(f"Error: {e}")

    if collect_unconverted_files:
        print("Collecting unconverted files")
        source_data_dir = "../scenarios/highD_converted_ego"
        converted_data_dir = "../data/trajectories/dataframes/csv_traj_2"
        find_unconverted_files(
            original_data_dir=source_data_dir, converted_data_dir=converted_data_dir, save_unconverted_as_csv=False
        )
