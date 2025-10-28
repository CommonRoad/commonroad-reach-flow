"""
File to hold configurations mainly for the IRL agent, the NN, training etc.
Created on 13.10.25
by: jokkus
"""

# Systemwide settings
verbose = False

# IRL_agent settings
agentTrainingEpochs = 20  # JVH 251013 random number
agentTrainingSteps = 100  # JVH 251013 random number # This is steps per epoch, not total steps


# Visualize_cost settings
ConnCompGraph_SavePath = "data/cost_graphs/"
ConnCompGraph_computationGraphTitle = "Order of computation graph"
ConnCompGraph_costGraphTitle = "Cost graph"


# IRL settings
## NN settings
SEED = 0
## Training settings
EPOCHS = 10
## Plotting settings
CMAP = "viridis"
