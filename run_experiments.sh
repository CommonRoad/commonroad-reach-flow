#!/bin/bash

# Change to project root (directory where this script lives)
cd src/irl

# Activate virtual environment
source .venv/bin/activate

CONFIG_FILE="utils/config.py"

run_experiment() {
    local warm_v=$1
    local demo_cache=$2

    echo "========================================="
    echo "Running: USE_WARM_V_INITIALIZATION=$warm_v | USE_DEMONSTRATION_CACHE=$demo_cache"
    echo "========================================="

    sed -i "s/^USE_WARM_V_INITIALIZATION = .*/USE_WARM_V_INITIALIZATION = $warm_v/" "$CONFIG_FILE"
    sed -i "s/^USE_DEMONSTRATION_CACHE = .*/USE_DEMONSTRATION_CACHE = $demo_cache/" "$CONFIG_FILE"

    uv run python IRL_main.py

    echo ""
}

run_experiment False False
run_experiment False True
run_experiment True  False
run_experiment True  True

echo "All experiments completed."
