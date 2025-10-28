"""
can probably be deleted / replaced by "toy_mdp.py"
Created on 13.10.25
by: jokkus
"""

from IRL import expert_trajectories
from utils import config


def training_loop():
    """
    Method to controll the training loop, settings such as num epochs, training steps, activation func etc
        to be called from utils/config
    """


def medirl():
    """
    Rebuilding the MEDIRL algorithm by Scherer et al, and by Wulfmeier

    With relevant modifications to fit this use case
    """
    # get expert trajectories
    training_epochs = config.agentTrainingEpochs
    num_trajectories = training_epochs
    expert_trajectory_list = expert_trajectories.provide_expert_trajectories(num_trajectories)

    training_steps = config.agentTrainingSteps

    for n in range(training_epochs):
        current_expert_trajectory = expert_trajectory_list[n]
        start = current_expert_trajectory[0]
        goal = current_expert_trajectory[-1]
        for t in range(training_steps):
            # run forward pass, agent in scenario explore once, get cost func from agent

            # Solve MDP i.e. run RL agent in scenario????? TODO

            # TODOimp MAX entropy loss

            # TODOimp Compute gradients
            pass

            # this is done for pre_commit checks: TODO remove
            temp = start
            start = goal
            goal = temp
