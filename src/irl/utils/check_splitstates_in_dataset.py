"""
Check how many split states exist across all scenarios in train/val/test folders.
Split states only exist when the same base state is reachable via multiple distinct paths,
meaning history augmentation can actually make a difference there.
"""

from collections import defaultdict
from pathlib import Path

import tqdm

from irl.environmets.cr_mdp import ReachGraphMDP
from irl.environmets.history_augmented_mdp import HistoryAugmentedMDP
from irl.utils import config


def check_split_states(folder_path: str, split_name: str, history_depth: int = 1) -> dict:
    folder = Path(folder_path)
    if not folder.exists():
        print(f"  {split_name}: folder not found ({folder})")
        return {}

    parquet_files = sorted(folder.glob("*.parquet"))
    if not parquet_files:
        print(f"  {split_name}: no parquet files found in {folder}")
        return {}

    print(f"\n{split_name} ({len(parquet_files)} scenarios, history_depth={history_depth}):")

    total_scenarios = 0
    scenarios_with_splits = 0
    total_base_states = 0
    total_aug_states = 0
    total_split_states = 0
    max_splits_in_scenario = 0
    max_splits_scenario_name = ""

    for parquet_file in tqdm.tqdm(parquet_files):
        try:
            base_mdp = ReachGraphMDP(initial_state_distribution=0, parquet_filepath=str(parquet_file))
            aug_mdp = HistoryAugmentedMDP(base_mdp)
        except Exception as e:
            print(f"  Warning: failed to load {parquet_file.name}: {e}")
            continue

        total_scenarios += 1
        n_base = base_mdp.n_states
        n_aug = aug_mdp.n_states

        # Count split states — base states reachable via more than one distinct history
        base_to_aug = defaultdict(list)
        for aug_idx, key in enumerate(aug_mdp._aug_keys):
            base_to_aug[key[0]].append(aug_idx)

        n_split_states = sum(1 for indices in base_to_aug.values() if len(indices) > 1)
        scenario_has_splits = n_split_states > 0

        total_base_states += n_base
        total_aug_states += n_aug
        total_split_states += n_split_states

        if scenario_has_splits:
            scenarios_with_splits += 1

        if n_split_states > max_splits_in_scenario:
            max_splits_in_scenario = n_split_states
            max_splits_scenario_name = parquet_file.name

    if total_scenarios == 0:
        print("  No scenarios could be loaded.")
        return {}

    aug_to_base_ratio = total_aug_states / max(total_base_states, 1)

    print(
        f"  Scenarios with split states:  {scenarios_with_splits} / {total_scenarios} "
        f"({100 * scenarios_with_splits / total_scenarios:.1f}%)"
    )
    print(f"  Total base states:            {total_base_states}")
    print(f"  Total augmented states:       {total_aug_states}")
    print(f"  Total split states:           {total_split_states}")
    print(f"  Aug / base state ratio:       {aug_to_base_ratio:.4f}")
    print(f"  Scenario with most splits:    {max_splits_scenario_name} ({max_splits_in_scenario} split states)")

    return {
        "split_name": split_name,
        "total_scenarios": total_scenarios,
        "scenarios_with_splits": scenarios_with_splits,
        "total_base_states": total_base_states,
        "total_aug_states": total_aug_states,
        "total_split_states": total_split_states,
        "aug_to_base_ratio": aug_to_base_ratio,
        "max_splits_in_scenario": max_splits_in_scenario,
        "max_splits_scenario_name": max_splits_scenario_name,
    }


if __name__ == "__main__":
    config.USE_HISTORY_AUGMENTED_MDP = True
    config.HISTORY_AUGMENTED_DEPTH = 13

    print(f"Checking split states with history_depth={config.HISTORY_AUGMENTED_DEPTH}")
    print("=" * 60)

    results = {}
    for split_name, folder_attr in [
        ("Train", "folder_path_DF_train"),
        ("Val", "folder_path_DF_val"),
        ("Test", "folder_path_DF_test"),
    ]:
        folder_path = f"../../../{getattr(config, folder_attr)[0]}"
        results[split_name] = check_split_states(folder_path, split_name, config.HISTORY_AUGMENTED_DEPTH)

    print(f"\n{'=' * 60}")
    print("OVERALL SUMMARY")
    print(f"{'=' * 60}")
    for split_name, stats in results.items():
        if not stats:
            continue
        print(
            f"  {split_name}: {stats['scenarios_with_splits']}/{stats['total_scenarios']} scenarios "
            f"have split states, aug/base ratio={stats['aug_to_base_ratio']:.4f}"
        )

    # Advice based on results
    print()
    all_ratios = [s["aug_to_base_ratio"] for s in results.values() if s]
    total_scenarios = sum([s["total_scenarios"] for s in results.values()])
    scenarios_with_splits = sum([s["scenarios_with_splits"] for s in results.values()])
    total_base_states = sum([s["total_base_states"] for s in results.values()])
    total_aug_states = sum([s["total_aug_states"] for s in results.values()])
    print("\nOVERALL SUMMARY")
    print(f"{'=' * 60}")
    print(
        f"Scenarios with split states: {scenarios_with_splits}/{total_scenarios} ({scenarios_with_splits/total_scenarios*100:.2f}%)"
    )
    print(f"Total base states: {total_base_states}")
    print(f"Total aug states: {total_aug_states}")
    print(f"Aug / Base state ratio: {total_aug_states/total_base_states:.4f}")

    print(f"{'=' * 60}")
    if all_ratios and max(all_ratios) < 1.001:
        print("  → No split states found anywhere. History augmentation will not help")
        print("    for this dataset — graphs are tree-shaped with no merging paths.")
    elif all_ratios and sum(all_ratios) / len(all_ratios) < 1.05:
        print("  → Very few split states. History augmentation may help marginally")
        print("    but the extra feature cost likely outweighs the benefit.")
    else:
        print("  → Split states found. History augmentation has the potential to help.")
        print("    Consider history_depth > 1 if aug/base ratio is still close to 1.0.")
