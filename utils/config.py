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


# IRL settings
SEED = 0
USE_TRANSFORMER = False  # Should a transformer be used as the Reward net
## Expert agent settings
N_TRAJECTORIES = 40
## IRL Training settings
EPOCHS = 20
folder_path_net = "../data/networks/"  # python relative paths are wierd man...
SAVE_NETWORK = True  # Bool if NN to be saved at end of training
## Plotting settings
CMAP = "viridis"


# Dataset settings
DATASET_DIR = "../scenarios/highD_converted/"


# Expert trajectories settings
folder_path_DF = "./data/trajectories/"
folder_path_pickle_ConnCompGraph = f"{folder_path_DF}pickled_componentGraphs/"
folder_path_DF_csv = f"{folder_path_DF}dataframes/csv/"
store_DF_csv = True
