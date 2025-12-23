"""
File to hold configurations mainly for the IRL agent, the NN, training etc.
Created on 13.10.25
by: jokkus
"""

import time

# Systemwide settings
verbose = False
draw_plots = True
precision = 3  # Number of floating point numbers shown in prints, calculations are at np.float32 precision

time_at_computation = time.strftime("%y.%m.%d:%H:%M:%S", time.localtime())  # mainly used when naming files


# Visualize_cost settings
ConnCompGraph_SavePath = "data/cost_graphs/"
ConnCompGraph_computationGraphTitle = "Order of computation graph"
ConnCompGraph_costGraphTitle = "Cost graph"


# oft extraction settings
GENERATE_CSV = True
USE_COST_NN = False  # NB should be false during CSV file generation


# IRL settings
REWARD_NET = (
    None  # TODO define here to access in otf_extraction for loading from file, otherwise otf_extraction hardcoded
)
N_FEATURES = 8  # Manually defined to make iteration over multiple scenarios possible
SEED = 0
USE_TRANSFORMER = True  # Should a transformer be used as the Reward net
## Expert agent settings
N_TRAJECTORIES = 5
DISCOUNT_FACTOR = 0.90
## IRL Training settings
N_EPOCHS = 5  # Training on entire dataset
N_ITERATIONS_PER_SCENARIO = 5  # Training per scenario / datapoint - usually is equal to the number of trajectories
assert (
    N_TRAJECTORIES == N_ITERATIONS_PER_SCENARIO
), "Number of trajectories should be equal to the number of iterations per scenario"
## Storage settings
SAVE_NETWORK = True  # Bool if NN to be saved at end of training
folder_path_net = (
    "commonroad-reach-flow/data/networks/"  # when not using relative paths, replace 'commonroad-reach-flow' with '..'
)
## Plotting settings
CMAP = "viridis"


# Tensorboard settings
LOGDIR = "commonroad-reach-flow/runs/"  # when not using relative paths, replace 'commonroad-reach-flow' with '..'


# Dataset settings
DATASET_DIR = "../scenarios/highD_converted/"


# Expert trajectories settings
store_DF_csv = GENERATE_CSV or True  # If CSV is generated, the DF should also be stored
folder_path_DF = (
    "commonroad-reach-flow/data/trajectories/"  # when not using relative paths change commonroad-reach-flow to .
)
folder_path_DF_csv = f"{folder_path_DF}dataframes/csv/"
folder_path_DF_csv_train = f"{folder_path_DF}dataframes/csv_train/"
folder_path_DF_csv_val = f"{folder_path_DF}dataframes/csv_val/"
folder_path_DF_csv_test = f"{folder_path_DF}dataframes/csv_test/"
