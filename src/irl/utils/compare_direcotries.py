#!/usr/bin/env python3
"""
Compare two directories of CSV files.
1. Check if both directories contain the same file names.
2. Compare the contents of matching CSV files.
3. Visualize differing scenarios using visualization functions.
"""

import csv
import shutil
import sys
from pathlib import Path


def get_csv_files(directory: Path) -> set[str]:
    return {f.name for f in directory.iterdir() if f.suffix.lower() == ".csv" and f.is_file()}


def read_csv(filepath: Path) -> list[list[str]]:
    with open(filepath, newline="", encoding="utf-8") as f:
        return list(csv.reader(f))


def copy_csv_with_suffix(source: Path, destination_dir: Path, suffix: str) -> Path:
    """
    Copy a CSV file to destination directory with suffix added to the filename.

    Example:
        source: scenario_ConnCompGraph.csv
        suffix: area
        result: scenario_ConnCompGraph_area.csv
    """
    if not source.exists():
        raise FileNotFoundError(f"Source file not found: {source}")

    # Insert suffix before .csv extension
    stem = source.stem
    new_filename = f"{stem}_{suffix}.csv"
    dest_path = destination_dir / new_filename

    shutil.copy2(source, dest_path)
    return dest_path


def remove_column_from_csv(data: list[list[str]], column_name: str) -> list[list[str]]:
    """
    Remove a column from CSV data if it exists.

    Parameters:
    data: List of rows, where first row is the header
    column_name: Name of the column to remove

    Returns:
    Modified data without the specified column
    """
    if not data or len(data[0]) == 0:
        return data

    # Find the column index in the header row
    header = data[0]
    try:
        col_index = header.index(column_name)
    except ValueError:
        # Column doesn't exist, return original data
        return data

    # Remove the column from all rows
    modified_data = []
    for row in data:
        if len(row) > col_index:
            modified_row = row[:col_index] + row[col_index + 1 :]
        else:
            modified_row = row
        modified_data.append(modified_row)

    return modified_data


def visualize_differing_scenarios(
    dir_area: Path,
    dir_area_suffix: str,
    dir_traj: Path,
    dir_traj_suffix: str,
    different_files: list[dict],
    limit: int = None,
) -> None:
    """
    Visualize all differing scenarios using the functions from visualize_graph script.
    Similar to compare_versions_of_comp_graph but integrated into compare_directories.

    Parameters:
    dir_area: Path to first directory
    dir_traj: Path to second directory
    different_files: List of dicts containing information about different files
    """
    # Import visualization functions
    try:
        from visualize_graph import (
            create_component_graph_from_csv,
            create_reach_graph_from_csv,
            print_graph_stats,
            print_reach_graph_stats,
            visualize_component_graph,
            visualize_reach_graph,
        )
    except ImportError as e:
        print(f"\n⚠️  Could not import visualization functions: {e}")
        print("  Skipping visualization step.")
        return

    if not different_files:
        print("\n⚠️  No differing files to visualize.")
        return

    print(f"\n{'='*60}")
    print("🎨  VISUALIZING DIFFERING SCENARIOS")
    print(f"{'='*60}\n")

    compared_count = 0
    if not limit:
        limit = float("inf")

    for diff_info in different_files:
        if compared_count >= limit:
            break

        filename = diff_info["name"]

        # Extract scenario prefix (remove _ConnCompGraph.csv or similar endings)
        if filename.endswith("_ConnCompGraph.csv"):
            scenario_prefix = filename.split("_ConnCompGraph.csv")[0]
        elif filename.endswith("_ReachGraph.csv"):
            scenario_prefix = filename.split("_ReachGraph.csv")[0]
        else:
            continue

        # Construct file paths for component graph files
        comp_file_pattern = f"{scenario_prefix}_ConnCompGraph.csv"
        reach_file_pattern = f"{scenario_prefix}_ReachGraph.csv"

        comp_file_dir_area = dir_area / comp_file_pattern
        comp_file_dir_traj = dir_traj / comp_file_pattern
        reach_file_dir_area = dir_area / reach_file_pattern

        # Check if component graph files exist
        if not comp_file_dir_area.exists() or not comp_file_dir_traj.exists():
            continue

        # Create directory for plots if it doesn't exist
        plots_path = Path("../../../data/plots")
        scenario_plots_path = plots_path / scenario_prefix
        try:
            scenario_plots_path.mkdir(parents=True, exist_ok=True)
        except Exception as e:
            print(f"⚠️  Could not create plot directory for {scenario_prefix}: {e}")
            continue

        try:
            print(f"\n🔍  Visualizing: {scenario_prefix}")
            compared_count += 1

            # Visualize component graph from dir1
            try:
                print("  📊  Directory A - Component Graph")
                G_comp, df_comp, component_data = create_component_graph_from_csv(str(comp_file_dir_area))
                print_graph_stats(G_comp, df_comp, component_data)
                visualize_component_graph(
                    G_comp,
                    df_comp,
                    component_data,
                    folder_name=scenario_prefix,
                    scenario_name=f"{scenario_prefix}_{dir_area_suffix}",
                )
            except Exception as e:
                print(f"    ❌  Error visualizing component graph from Directory A: {e}")

            # Visualize component graph from dir2
            try:
                print("  📊  Directory B - Component Graph")
                G_comp, df_comp, component_data = create_component_graph_from_csv(str(comp_file_dir_traj))
                print_graph_stats(G_comp, df_comp, component_data)
                visualize_component_graph(
                    G_comp,
                    df_comp,
                    component_data,
                    folder_name=scenario_prefix,
                    scenario_name=f"{scenario_prefix}_{dir_traj_suffix}",
                )
            except Exception as e:
                print(f"    ❌  Error visualizing component graph from Directory B: {e}")

            # Visualize reach graph from dir1 (if it exists)
            if reach_file_dir_area.exists():
                try:
                    print("  📊  Directory A - Reach Graph")
                    G_reach, df_reach, reach_data = create_reach_graph_from_csv(str(reach_file_dir_area))
                    print_reach_graph_stats(G_reach, df_reach, reach_data)
                    visualize_reach_graph(
                        G_reach,
                        df_reach,
                        reach_data,
                        output_prefix=f"{scenario_prefix}_{dir_area_suffix}_reach_graph",
                        folder_name=scenario_prefix,
                        scenario_name=scenario_prefix,
                    )
                except Exception as e:
                    print(f"    ❌  Error visualizing reach graph from Directory A: {e}")

            # Copy CSV files with suffixes to plot directory
            try:
                print("  📋  Copying CSV files with suffixes")
                copy_csv_with_suffix(comp_file_dir_area, scenario_plots_path, dir_area_suffix)
                copy_csv_with_suffix(comp_file_dir_traj, scenario_plots_path, dir_traj_suffix)
                if reach_file_dir_area.exists():
                    copy_csv_with_suffix(reach_file_dir_area, scenario_plots_path, dir_area_suffix)
                print("  ✅  CSV files copied")
            except Exception as e:
                print(f"    ❌  Error copying CSV files: {e}")

            print(f"  ✅  Visualizations saved to: {scenario_plots_path}")

        except Exception as e:
            print(f"  ❌  Unexpected error processing {scenario_prefix}: {e}")

    print(f"\n{'='*60}")
    print(f"  Total scenarios visualized: {compared_count}")
    print(f"{'='*60}\n")


def compare_directories(dir1: Path, dir2: Path, visualize: bool = False, visualization_limit: int = None) -> None:
    print(f"\n{'='*60}")
    print(f"  Directory A: {dir1}")
    print(f"  Directory B: {dir2}")
    print(f"{'='*60}\n")

    # ── Step 1: Compare file names ────────────────────────────────
    files_a = get_csv_files(dir1)
    files_b = get_csv_files(dir2)

    only_in_a = sorted(files_a - files_b)
    only_in_b = sorted(files_b - files_a)
    common = sorted(files_a & files_b)

    print("📁  FILE NAME COMPARISON")
    print(f"    CSVs in A : {len(files_a)}")
    print(f"    CSVs in B : {len(files_b)}")
    print(f"    In common : {len(common)}")

    if only_in_a or only_in_b:
        print("\n  ⚠️  MISSING FILES DETECTED")
        if only_in_a:
            print(f"\n  Present in A but MISSING in B ({len(only_in_a)}):")
            for name in only_in_a:
                print(f"    ✗  {name}")
        if only_in_b:
            print(f"\n  Present in B but MISSING in A ({len(only_in_b)}):")
            for name in only_in_b:
                print(f"    ✗  {name}")
    else:
        print("  ✅  Both directories contain exactly the same file names.\n")

    if not common:
        print("\nNo common files to compare. Done.")
        return

    # ── Step 2: Compare contents of matching CSV files ────────────
    print(f"\n{'─'*60}")
    print(f"📄  CONTENT COMPARISON  ({len(common)} files)\n")

    identical = []
    different = []
    unreadable = []

    for name in common:
        path_a = dir1 / name
        path_b = dir2 / name
        try:
            data_a = read_csv(path_a)
            data_b = read_csv(path_b)

            # Remove Traj_Distance_to_Comp column if it exists
            data_a = remove_column_from_csv(data_a, "Traj_Distance_to_Comp")
            data_b = remove_column_from_csv(data_b, "Traj_Distance_to_Comp")
        except Exception as e:
            unreadable.append((name, str(e)))
            continue

        if data_a == data_b:
            identical.append(name)
        else:
            # Collect details about the differences
            rows_a, rows_b = len(data_a), len(data_b)
            cols_a = max((len(r) for r in data_a), default=0)
            cols_b = max((len(r) for r in data_b), default=0)

            diff_rows = []
            for i, (ra, rb) in enumerate(zip(data_a, data_b)):
                if ra != rb:
                    diff_rows.append(i + 1)  # 1-based row number

            different.append(
                {
                    "name": name,
                    "rows_a": rows_a,
                    "rows_b": rows_b,
                    "cols_a": cols_a,
                    "cols_b": cols_b,
                    "diff_rows": diff_rows,
                }
            )

    # Results
    print(f"  ✅  Identical : {len(identical)}")
    print(f"  ❌  Different : {len(different)}")
    if unreadable:
        print(f"  ⚠️   Unreadable: {len(unreadable)}")

    if different:
        print("\n  Files with differing content:\n")
        for d in different:
            print(f"    ❌  {d['name']}")
            if d["rows_a"] != d["rows_b"]:
                print(f"        Row count  — A: {d['rows_a']}, B: {d['rows_b']}")
            if d["cols_a"] != d["cols_b"]:
                print(f"        Max columns — A: {d['cols_a']}, B: {d['cols_b']}")
            if d["diff_rows"]:
                sample = d["diff_rows"][:10]
                more = len(d["diff_rows"]) - 10
                rows_str = ", ".join(str(r) for r in sample)
                if more > 0:
                    rows_str += f"  … (+{more} more)"
                print(f"        Differing rows (1-based): {rows_str}")
            print()

    if unreadable:
        print("\n  Files that could not be read:\n")
        for name, err in unreadable:
            print(f"    ⚠️   {name}: {err}")

    print(f"\n{'='*60}")
    print("  Done.")
    print(f"{'='*60}\n")

    # ── Step 3: Visualize differing scenarios ──────────────────────
    if different and visualize:
        visualize_differing_scenarios(dir1, "area", dir2, "traj_cleaned", different, limit=visualization_limit)


def main():
    dir1 = Path("../../../data/trajectories/dataframes/csv_area_fix")
    dir2 = Path("../../../data/trajectories/dataframes/csv_traj_fix")

    visualize_differences = False
    visulization_limit = 10

    for label, d in [("Directory A", dir1), ("Directory B", dir2)]:
        if not d.exists():
            print(f"Error: {label} '{d}' does not exist.")
            sys.exit(1)
        if not d.is_dir():
            print(f"Error: {label} '{d}' is not a directory.")
            sys.exit(1)

    compare_directories(dir1, dir2, visualize=visualize_differences, visualization_limit=visulization_limit)


if __name__ == "__main__":
    main()
