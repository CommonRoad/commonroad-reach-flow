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


def train_val_test_split(dataset_dir=None, train_size=0.7, val_size=0.2, test_size=0.1, random_state=42):
    """
    Split XML files from the dataset directory into train, validation, and test sets using PyTorch.

    Parameters:
    -----------
    dataset_dir : str
        Path to directory containing XML files
    train_size : float
        Proportion of files for training (default: 0.7)
    val_size : float
        Proportion of files for validation (default: 0.15)
    test_size : float
        Proportion of files for testing (default: 0.15)
    random_state : int
        Random seed for reproducibility
    """
    if dataset_dir is None:
        dataset_dir = config.DATASET_DIR

    # Validate split sizes
    assert abs(train_size + val_size + test_size - 1.0) < 1e-10, "Split sizes must sum to 1.0"

    # Set random seed for reproducibility
    torch.manual_seed(random_state)

    file_format = "csv"
    # Get all files NB change if using other file format
    source_path = Path(dataset_dir)
    source_files = sorted(list(source_path.glob(f"*.{file_format}")))  # Sort for consistency

    if len(source_files) == 0:
        raise ValueError(f"No {file_format} files found in {dataset_dir}")

    print(f"Found {len(source_files)} {file_format} files")

    # Create random permutation of indices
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
    output_path = Path(dataset_dir)
    train_dir = output_path / f"{file_format}_train"
    val_dir = output_path / f"{file_format}_val"
    test_dir = output_path / f"{file_format}_test"

    for dir_path in [train_dir, val_dir, test_dir]:
        dir_path.mkdir(parents=True, exist_ok=True)

    # Copy files to respective directories
    print("\nCopying files...")

    for file in files_train:
        shutil.copy2(file, train_dir / file.name)

    for file in files_val:
        shutil.copy2(file, val_dir / file.name)

    for file in files_test:
        shutil.copy2(file, test_dir / file.name)

    # Print summary
    print("\nSplit complete!")
    print(f"Training set: {len(files_train)} files ({len(files_train) / n_files * 100:.1f}%)")
    print(f"Validation set: {len(files_val)} files ({len(files_val) / n_files * 100:.1f}%)")
    print(f"Test set: {len(files_test)} files ({len(files_test) / n_files * 100:.1f}%)")
    print(f"\nFiles copied to: {output_path.absolute()}")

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
        original_data_dir = "scenarios/highD_converted"
    if converted_data_dir is None:
        converted_data_dir = "data/trajectories/dataframes/csv"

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


def get_filenames(directory):
    """
    Get all filenames (without extension) from a directory.

    Args:
        directory: Path to the directory

    Returns:
        Set of filenames without extensions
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
    split_dataset = False
    collect_unconverted_files = True

    if split_dataset:
        print("Splitting the dataset")
        # Configuration
        source_directory = "dataset"
        output_directory = "dataset_split"

        # Perform the split
        try:
            train_files, val_files, test_files = train_val_test_split(
                dataset_dir=None, train_size=0.70, val_size=0.20, test_size=0.10, random_state=42
            )
        except Exception as e:
            print(f"Error: {e}")

    if collect_unconverted_files:
        print("Collecting unconverted files")
        source_data_dir = "../scenarios/highD_converted"
        converted_data_dir = "../data/trajectories/dataframes/csv"
        find_unconverted_files(
            original_data_dir=source_data_dir, converted_data_dir=converted_data_dir, save_unconverted_as_csv=False
        )
