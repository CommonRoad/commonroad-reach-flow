from pathlib import Path

import pandas as pd

from irl.utils import config

# FOLDER = Path("../../../data/trajectories/dataframes/exid_csv_traj_static_costs/")
FOLDER = Path(f"../../../{config.folder_path_DF}/")

DISTANCE_COL = "Traj_Distance_to_Comp"
TIMESTEP_COL = "Timestep"

# Counters
no_zero_anywhere = 0
zero_some_but_not_all_timesteps = 0
zero_every_timestep = 0

distance_less_than_1_anywhere = 0
distance_less_than_1_every_timestep = 0

for file in FOLDER.glob("*_ConnCompGraph.parquet"):
    print(f"Processing: {file.name}")

    df = pd.read_parquet(file)

    # ---------------------------------------------------------
    # Distance == 0
    # ---------------------------------------------------------

    has_any_zero = (df[DISTANCE_COL] == 0).any()

    if not has_any_zero:
        no_zero_anywhere += 1
    else:
        # For each timestep:
        # Is there at least one entry with distance == 0?
        zero_per_timestep = df.groupby(TIMESTEP_COL)[DISTANCE_COL].apply(lambda x: (x == 0).any())

        if zero_per_timestep.all():
            zero_every_timestep += 1
        else:
            zero_some_but_not_all_timesteps += 1

    # ---------------------------------------------------------
    # Distance < 1
    # ---------------------------------------------------------

    d = 1.0

    has_less_than_1 = (df[DISTANCE_COL] < d).any()

    if has_less_than_1:
        distance_less_than_1_anywhere += 1

    # For each timestep:
    # Is there at least one entry with distance < 1?
    less_than_1_per_timestep = df.groupby(TIMESTEP_COL)[DISTANCE_COL].apply(lambda x: (x < 1).any())

    if less_than_1_per_timestep.all():
        distance_less_than_1_every_timestep += 1


# ---------------------------------------------------------
# Results
# ---------------------------------------------------------

total_files = len(list(FOLDER.glob("*_ConnCompGraph.parquet")))

print("\n========== RESULTS ==========")
print(f"Total files:                              {total_files}")

print("\n--- Distance == 0 ---")
print(f"No distance 0 anywhere:                   {no_zero_anywhere}")
print(f"Distance 0 for some, not all timesteps:   {zero_some_but_not_all_timesteps}")
print(f"Distance 0 for every timestep:             {zero_every_timestep}")

print(f"\n--- Distance < {d} ---")
print(f"Distance < {d} anywhere:                    {distance_less_than_1_anywhere}")
print(f"Distance < {d} for every timestep:          {distance_less_than_1_every_timestep}")

print("==============================")
