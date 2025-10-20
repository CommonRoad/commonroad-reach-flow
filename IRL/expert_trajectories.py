"""
Created on 13.10.25
by: jokkus
"""


def extract_expert_trajectories(expert_trajectories):
    """
    Method which recieves computed driving corridors, which are the processed and stored in "data/expert_trajectories"
    JVH: probably pickle the ETs
    :param expert_trajectories:
    :return:
    """


def compute_expert_trajectories(scenario):
    """
    Method to compute/extract/collect expert trajectories, which will later be stored for use when training the IRL agent
    :param scenario:
    :return:
    """


def provide_expert_trajectories(num_trajectories):
    """
    Mehtod to provide expert trajectories (e.g. for the IRL agent training loop)

    JVH: iteratively providing the traj is probably best. {train once on a traj, then train on next}
    :param num_trajectories:
    :return:
    """
