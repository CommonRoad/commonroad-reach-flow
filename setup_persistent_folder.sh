#!/usr/bin/env bash

set -euo pipefail

if [ "$#" -ne 1 ]; then
    echo "Usage: $0 <base_directory>"
    exit 1
fi

BASE_DIR="$1"

mkdir -p "$BASE_DIR/data/trajectories/dataframes"
mkdir -p "$BASE_DIR/runs"

echo "Created directory structure under: $BASE_DIR"
