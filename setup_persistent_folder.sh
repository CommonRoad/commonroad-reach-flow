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

if [ ! -f .env ]; then
echo "Creating .env file with UID and GID..."
echo -e "UID=$(id -u)\nGID=$(id -g)" > .env
echo ".env file created."
else
echo ".env file already exists. Skipping creation."
fi

echo "Setup completed successfully."
