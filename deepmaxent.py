"""
Created on 17.10.25
by: Joakim Vik Haukedal
Copied from https://github.com/TroddenSpade/Maximum-Entropy-Deep-IRL/tree/main/DeepMaximumEntropy on 17.10.25
Then modified to fit this project by Joakim Vik Haukedal
"""

import matplotlib.pyplot as plt

from IRL.DeepMaximumEntropy.DeepMaximumEntropy import DeepMaximumEntropy
from IRL.DeepMaximumEntropy.ObjectWorld import Objectworld

grid_size = 10
n_objects = 10
n_colors = 2
wind = 0.3
discount = 0.9

num_trajectories, len_trajectory = 500, 30
n_epochs = 50
lr = 0.005

ow = Objectworld(grid_size, n_objects, n_colors, wind, discount)  # env
trajectories = ow.generate_trajectories(num_trajectories, len_trajectory)  # expert
features = ow.feature_matrix(discrete=False)

dme = DeepMaximumEntropy(ow, trajectories, features, (16, 16), lr, discount)

plt.pcolor(ow.real_rewards.reshape(grid_size, grid_size))
plt.colorbar()
plt.title("Real reward")
plt.show()

rewards = dme.train(n_epochs, plot=True).reshape(grid_size, grid_size)

plt.pcolor(rewards)
plt.colorbar()
plt.title("Real reward")
plt.show()
