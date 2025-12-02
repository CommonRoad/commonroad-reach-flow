"""
Created on 02.12.25
by: jokkus
"""

import shutil
from pathlib import Path

import config
import torch


def split_xml_files(dataset_dir=None, train_size=0.7, val_size=0.2, test_size=0.1, random_state=42):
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

    # Get all XML files
    source_path = Path(dataset_dir)
    xml_files = sorted(list(source_path.glob("*.xml")))  # Sort for consistency

    if len(xml_files) == 0:
        raise ValueError(f"No XML files found in {dataset_dir}")

    print(f"Found {len(xml_files)} XML files")

    # Create random permutation of indices
    n_files = len(xml_files)
    indices = torch.randperm(n_files).tolist()

    # Calculate split points
    n_train = int(n_files * train_size)
    n_val = int(n_files * val_size)

    # Split indices
    train_indices = indices[:n_train]
    val_indices = indices[n_train : n_train + n_val]
    test_indices = indices[n_train + n_val :]

    # Get file lists for each split
    files_train = [xml_files[i] for i in train_indices]
    files_val = [xml_files[i] for i in val_indices]
    files_test = [xml_files[i] for i in test_indices]

    # Create output directories
    output_path = Path(dataset_dir)
    train_dir = output_path / "train"
    val_dir = output_path / "val"
    test_dir = output_path / "test"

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


# Split dataset
if __name__ == "__main__":
    # Configuration
    source_directory = "dataset"
    output_directory = "dataset_split"

    # Perform the split
    try:
        train_files, val_files, test_files = split_xml_files(
            dataset_dir=None, train_size=0.70, val_size=0.20, test_size=0.10, random_state=42
        )
    except Exception as e:
        print(f"Error: {e}")
