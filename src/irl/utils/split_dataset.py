"""
Created on 02.12.25
by: jokkus
"""

import heapq
import os
import random
import re
import shutil
from collections import defaultdict
from pathlib import Path

import config
import pandas as pd
import torch

_SCENARIO_EGO_RE = re.compile(r"^(?P<scenario_id>.+)_ego(?P<ego_id>[^_]+)$")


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


_REQUIRED_SUFFIXES = (
    "_ConnCompGraph.parquet",
    "_Obstacles.pt",
    "_ReachGraph.parquet",
    "_RoadNetwork.pt",
)


def get_companion_files(comp_graph_file: Path) -> list[Path] | None:
    """
    Given a *_ConnCompGraph.parquet file, return the full set of files
    belonging to that scenario/ego sample: ConnCompGraph, Obstacles,
    ReachGraph, and RoadNetwork.

    A sample is only valid if ALL FOUR files are present. If any one of
    them is missing, this returns None and the caller must skip the
    sample entirely.
    """
    files = []
    for suffix in _REQUIRED_SUFFIXES:
        candidate = comp_graph_file.with_name(comp_graph_file.name.replace("_ConnCompGraph.parquet", suffix))
        if not candidate.exists():
            print(
                f"Warning: missing '{suffix}' for sample "
                f"{comp_graph_file.name.replace('_ConnCompGraph.parquet', '')} - skipping sample"
            )
            return None
        files.append(candidate)
    return files


def filter_complete_samples(comp_graph_files: list[Path]) -> list[Path]:
    """Keep only ConnCompGraph files whose full companion set (Obstacles,
    ReachGraph, RoadNetwork) is present. Skips (and warns about) the rest."""
    complete = [f for f in comp_graph_files if get_companion_files(f) is not None]
    n_skipped = len(comp_graph_files) - len(complete)
    if n_skipped:
        print(f"-> Skipped {n_skipped} incomplete sample(s) (missing one or more companion files)")
    return complete


def parse_scenario_and_ego(comp_graph_file: Path) -> tuple[str, str]:
    """
    Extract (scenario_id, ego_id) from a '*_ConnCompGraph.parquet' file, given
    the naming convention '{scenario_id}_ego{ego_obstacle_id}_ConnCompGraph.parquet'.

    Anchored on the LAST '_ego' occurrence via a greedy match before it, so
    scenario_ids containing underscores are still parsed correctly.
    """
    stem = comp_graph_file.name.replace("_ConnCompGraph.parquet", "")
    m = _SCENARIO_EGO_RE.match(stem)
    if not m:
        raise ValueError(
            f"Filename does not match '{{scenario_id}}_ego{{ego_id}}_ConnCompGraph.parquet' pattern: "
            f"{comp_graph_file.name!r}"
        )
    return m.group("scenario_id"), m.group("ego_id")


def group_files_by_scenario(files: list) -> dict:
    """{scenario_id: [ConnCompGraph file, ...]}, preserving encounter order."""
    groups: dict[str, list[Path]] = defaultdict(list)
    for f in files:
        scenario_id, _ = parse_scenario_and_ego(Path(f))
        groups[scenario_id].append(Path(f))
    return dict(groups)


def balanced_group_split(scenario_groups: dict, split_fraction_map: dict, seed: int = 42) -> dict:
    """
    Assign whole scenario groups (never split across splits, since all
    ego-variants of a scenario share the same road network / surrounding
    traffic and splitting them would leak that context) to train/val/test,
    greedily balancing split sizes to `split_fraction_map` despite uneven
    ego-variant counts per scenario.

    Greedy deficit-filling / LPT heuristic: scenarios are visited largest
    (most ego-variants) first, and each one is assigned to whichever split
    currently has the largest remaining deficit vs. its target file count.
    This keeps actual split sizes close to the requested fractions even
    though group sizes vary a lot.
    """
    if abs(sum(split_fraction_map.values()) - 1.0) > 1e-6:
        raise ValueError(f"split sizes must sum to 1.0, got {sum(split_fraction_map.values())}")

    rng = random.Random(seed)
    scenario_ids = list(scenario_groups.keys())
    rng.shuffle(scenario_ids)
    scenario_ids.sort(key=lambda sid: len(scenario_groups[sid]), reverse=True)  # LPT

    total = sum(len(v) for v in scenario_groups.values())
    split_names = list(split_fraction_map.keys())
    target_counts = {name: split_fraction_map[name] * total for name in split_names}
    current_counts = {name: 0 for name in split_names}

    assignment: dict[str, list[Path]] = {name: [] for name in split_names}
    for sid in scenario_ids:
        best_split = max(split_names, key=lambda name: target_counts[name] - current_counts[name])
        assignment[best_split].extend(scenario_groups[sid])
        current_counts[best_split] += len(scenario_groups[sid])

    return assignment


def reduce_fraction_groups(scenario_groups: dict, fraction: float, seed: int = 42) -> dict:
    """
    Reduce the total number of files to ~`fraction` of the original, in two
    phases:
      1. Ego-variant thinning: shave variants off whichever scenario
         currently has the MOST remaining ones (water-filling), so the
         reduction is spread evenly across scenarios instead of fully
         draining some while leaving others untouched. Never drops a
         scenario to 0 files here.
      2. Scenario dropping: only once every scenario is down to a single
         ego-variant does this start dropping whole scenarios, at random.
    """
    if not (0.0 < fraction <= 1.0):
        raise ValueError(f"fraction must be in (0, 1], got {fraction}")

    rng = random.Random(seed)
    groups: dict[str, list[Path]] = {}
    for sid, files in scenario_groups.items():
        v = list(files)
        rng.shuffle(v)
        groups[sid] = v

    total = sum(len(v) for v in groups.values())
    target = max(1, round(total * fraction))
    if target >= total:
        return groups

    # --- Phase 1: water-filling ego thinning ---
    scenario_ids = list(groups.keys())
    rng.shuffle(scenario_ids)
    heap = [(-len(groups[sid]), sid) for sid in scenario_ids]
    heapq.heapify(heap)

    current_total = total
    while current_total > target and heap:
        neg_count, sid = heapq.heappop(heap)
        count = -neg_count
        if count <= 1:
            # already at the floor -> phase 1 exhausted, hand off to phase 2
            heapq.heappush(heap, (neg_count, sid))
            break
        groups[sid].pop()
        current_total -= 1
        count -= 1
        heapq.heappush(heap, (-count, sid))

    if current_total <= target:
        return groups

    # --- Phase 2: drop whole (now-singleton) scenarios at random ---
    remaining_sids = [sid for sid in groups if len(groups[sid]) >= 1]
    rng.shuffle(remaining_sids)
    to_drop = current_total - target
    for sid in remaining_sids:
        if to_drop <= 0:
            break
        removed = len(groups[sid])
        del groups[sid]
        to_drop -= removed

    return groups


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

    Splitting is done by scenario_id, not by individual file: every
    '{scenario_id}_ego{ego_id}' variant of a given scenario shares the same
    underlying road network / surrounding traffic, so keeping them together
    in one split avoids leaking that context across train/val/test. Because
    scenarios contribute uneven numbers of ego-variants, the group
    assignment is balanced with a greedy heuristic (see
    `balanced_group_split`) to still land close to the requested
    train/val/test fractions.
    """
    assert abs(train_size + val_size + test_size - 1.0) < 1e-10, "Split sizes must sum to 1.0"

    # Get all ConnCompGraph.parquet files
    source_path = Path(dataset_dir)
    file_format = "parquet"
    source_files = sorted(list(source_path.glob(f"*ConnCompGraph.{file_format}")))

    if len(source_files) == 0:
        raise ValueError(f"No {file_format} files found in {dataset_dir}")

    print(f"Found {len(source_files)} {file_format} files in {dataset_dir}")

    source_files = filter_complete_samples(source_files)
    if len(source_files) == 0:
        raise ValueError(f"No complete samples (all 4 companion files present) found in {dataset_dir}")

    # Group by scenario_id, then balance-assign whole groups to splits
    scenario_groups = group_files_by_scenario(source_files)
    print(
        f"-> {len(scenario_groups)} unique scenarios (avg {len(source_files) / len(scenario_groups):.1f} ego-variants each)"
    )

    split_assignment = balanced_group_split(
        scenario_groups,
        {"train": train_size, "val": val_size, "test": test_size},
        seed=random_state,
    )
    files_train = split_assignment["train"]
    files_val = split_assignment["val"]
    files_test = split_assignment["test"]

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

    n_files = len(source_files)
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

    Reduction happens in two phases (see `reduce_fraction_groups`): first
    ego-variants are thinned out scenario by scenario (so every scenario's
    road network stays represented, just with fewer ego perspectives), and
    only once every scenario is down to a single ego-variant does this start
    dropping whole scenarios.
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

    train_files = filter_complete_samples(train_files)
    if len(train_files) == 0:
        raise ValueError("No complete samples (all 4 companion files present) found")

    print("=" * 60)
    print("Creating training subset")
    print("=" * 60)

    print(f"Original training files: {len(train_files)}")

    scenario_groups = group_files_by_scenario(train_files)
    print(f"-> {len(scenario_groups)} unique training scenarios")

    if fraction < 1.0:
        scenario_groups = reduce_fraction_groups(scenario_groups, fraction=fraction, seed=random_state)

    subset_files = [f for files in scenario_groups.values() for f in files]

    print(
        f"Using {len(subset_files)} files ({len(subset_files) / len(train_files) * 100:.1f}% of training data) "
        f"across {len(scenario_groups)} scenarios"
    )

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
