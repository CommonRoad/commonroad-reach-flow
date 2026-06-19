#!/usr/bin/env python3
"""Find duplicate files directly inside one dataframes subfolder by content (not filename)."""

import argparse
import hashlib
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import config

REPO_ROOT = Path(__file__).resolve().parents[3]
DATAFRAMES_ROOT = REPO_ROOT / "data/trajectories/dataframes"


def file_hash(path: Path, chunk_size: int = 1 << 20) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(chunk_size):
            digest.update(chunk)
    return digest.hexdigest()


def find_duplicates(folder: Path) -> dict[str, list[Path]]:
    by_hash: dict[str, list[Path]] = defaultdict(list)
    for path in sorted(folder.iterdir()):
        if path.is_file():
            by_hash[file_hash(path)].append(path)
    return {h: paths for h, paths in by_hash.items() if len(paths) > 1}


def resolve_folder(folder: Path | None) -> Path:
    path = Path(config.folder_path_DF_csv) if folder is None else folder
    if not path.is_absolute():
        path = (REPO_ROOT / path).resolve()

    if path.is_dir():
        return path

    candidate = (DATAFRAMES_ROOT / path.name).resolve()
    if candidate.is_dir():
        return candidate

    raise SystemExit(f"Not a directory: {path}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "folder",
        nargs="?",
        default=None,
        type=Path,
        help=("Folder to scan; defaults to config.folder_path_DF_csv " f"({config.folder_path_DF_csv})"),
    )
    args = parser.parse_args()
    root = resolve_folder(args.folder)

    duplicates = find_duplicates(root)
    if not duplicates:
        print(f"No duplicate files found in {root}")
        return

    print(f"Found {len(duplicates)} duplicate content group(s) in {root}\n")
    for i, paths in enumerate(duplicates.values(), start=1):
        print(f"Group {i} ({len(paths)} files):")
        for path in paths:
            print(f"  {path.name}")
        print()


if __name__ == "__main__":
    main()
