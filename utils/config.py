"""
File to hold configurations mainly for the IRL agent, the NN, training etc.
Created on 13.10.25
by: jokkus
"""

import time

# Systemwide settings
verbose = False
draw_plots = True

time_at_computation = time.strftime("%Y.%m.%d:%H:%M:%S", time.localtime())

# IRL_agent settings #TODOimp check with epoch / step method is used
agentTrainingEpochs = 20  # JVH 251013 random number
agentTrainingSteps = 100  # JVH 251013 random number # This is steps per epoch, not total steps


# Visualize_cost settings
ConnCompGraph_SavePath = "data/cost_graphs/"
ConnCompGraph_computationGraphTitle = "Order of computation graph"
ConnCompGraph_costGraphTitle = "Cost graph"


# IRL settings #TODOimp check with epoch / step method is used
## NN settings
SEED = 0
## Training settings
EPOCHS = 10
## Plotting settings
CMAP = "viridis"


# Expert trajectories settings
folder_path = "./data/trajectories/"
folder_path_pickle_ConnCompGraph = f"{folder_path}pickled_componentGraphs/"
folder_path_DF_csv = f"{folder_path}dataframes/csv/"
store_DF_csv = True
