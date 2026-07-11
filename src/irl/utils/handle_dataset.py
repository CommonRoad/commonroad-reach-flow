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
    link_mode="copy",
    write_train: bool = False,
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
    write_train : bool
        If True, the training files will be written (copied/linked) to disk in
        the train directory. If False, the function will only write validation
        and test files and return the list of training file paths so they can
        be processed (resampled) in memory before being saved.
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

    verify_directory_empty(val_dir)
    verify_directory_empty(test_dir)
    if write_train:
        verify_directory_empty(train_dir)

    # Always create val/test directories; create train only if requested
    for dir_path in [val_dir, test_dir]:
        dir_path.mkdir(parents=True, exist_ok=True)

    if write_train:
        train_dir.mkdir(parents=True, exist_ok=True)

    # Copy files to respective directories
    print("\nCopying/linking files...")

    if write_train:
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
    if write_train:
        print(f"\nFiles copied to: {train_dir}, {val_dir}, {test_dir}")
    else:
        print(f"\nValidation/Test files copied to: {val_dir}, {test_dir}. Training files returned but not written.")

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

    The validation and test sets remain untouched. This function should only
    be applied to the training directory.

    Parameters:
    -----------
    train_dir : str or Path
        Directory containing the full training dataset. Optional if
        `train_files` is provided.

    train_files : list[Path] or iterable
        Optional list of Path objects (or path-like) representing training
        files. If provided, the function will sample from this list instead
        of reading files from `train_dir`.

    output_dir : str or Path
        Directory where the training subset will be created.

    fraction : float
        Fraction of the training data to keep.
        Example:
            fraction=0.1 -> use 10% of training scenarios
            fraction=0.5 -> use 50% of training scenarios

    random_state : int
        Random seed for reproducibility.

    link_mode : str
        How files are placed in output_dir:
        "copy"     -> copy files
        "hardlink" -> create hardlinks
    """

    if output_dir is None:
        raise ValueError("output_dir must be provided")

    if not 0.0 < fraction <= 1.0:
        raise ValueError("fraction must be in (0, 1]")

    output_dir = Path(output_dir)

    # If train_files provided, use those; otherwise read from train_dir
    if train_files is None:
        if train_dir is None:
            raise ValueError("train_dir must be provided when train_files is not given")

        train_dir = Path(train_dir)
        if not train_dir.exists():
            raise ValueError(f"Training directory does not exist: {train_dir}")

        # Collect training files from directory
        train_files = sorted(train_dir.glob("*ConnCompGraph.csv"))

        if len(train_files) == 0:
            raise ValueError(f"No ConnCompGraph.csv files found in {train_dir}")
    else:
        # Normalize train_files to list of Path objects
        train_files = [Path(p) for p in train_files]
        if len(train_files) == 0:
            raise ValueError("train_files was provided but is empty")

    print("=" * 60)
    print("Creating training subset")
    print("=" * 60)

    print(f"Original training files: {len(train_files)}")

    # Reproducible random selection
    torch.manual_seed(random_state)

    permutation = torch.randperm(len(train_files))

    # Determine subset size
    n_subset = max(1, int(len(train_files) * fraction))

    subset_indices = permutation[:n_subset]

    subset_files = [train_files[i] for i in subset_indices.tolist()]

    print(f"Using {len(subset_files)} files " f"({fraction * 100:.1f}% of training data)")

    verify_directory_empty(output_dir)

    # Create output directory
    output_dir.mkdir(parents=True, exist_ok=True)

    # Copy/link files
    print("\nCopying/linking files...")

    for file in subset_files:
        link_or_copy(
            file,
            output_dir / file.name,
            link_mode=link_mode,
        )

    print("\nSubset creation complete!")
    print(f"Subset location: {output_dir}")

    return subset_files


def verify_directory_empty(dir_path: Path):
    """Raises FileExistsError if the directory exists and is not empty."""
    if dir_path.exists() and any(dir_path.iterdir()):
        raise FileExistsError(
            f"Directory '{dir_path}' already exists and contains files. "
            f"Please clear or delete it before running the script to prevent overwriting."
        )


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
        # Perform the split (do not write training files yet)
        try:
            train_files, val_files, test_files = train_val_test_split(
                dataset_dir=None,
                train_size=0.70,
                val_size=0.20,
                test_size=0.10,
                random_state=42,
                write_train=False,
                link_mode=config.link_mode,
            )

            # Now resample/create final training subset and write train files to disk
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
