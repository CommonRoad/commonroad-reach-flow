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
GENERATE_DATA = True
ONLY_UPDATE_SCENARIO_TENSORS = False  # If True, then only the obstacle tensor and the roadnetwork tensor will be saved, no reachability anaylsis or parquet files will be created
MULTIPLY_SCENARIOS = True  # if True, then take every obstacle once as ego in otf extraction, if False, just take the initial ego of the planning problem
MAX_NUMBERS_OF_SAMPLES_PER_SCENARIO = 1  # if MULTIPLY_SCENARIOS is True, then this defines how many samples per scenario should be created (if there are more than this number of obstacles, then only the first MAX_NUMBERS_OF_SAMPLES_PER_SCENARIO obstacles will be used as ego)
RANDOM_SEED = 42  # seed used for dataset creation and splitting into train,val,test
DETERMINISTIC = True  # Set to True to enable deterministic behavior with fixed seeds
SCENARIO_TIMEOUT_SECONDS = 60  # timeout for scenario solving in seconds for otf extraction script
MAX_CORRIDORS_PER_SCENARIO = 8  # max number of corridors for a scenario to be considered valid
MAX_DISTANCE_TO_EXPERT = 0.1  # max distance of the assigned component to the tracked expert trajectory. If distance of closest component is higher, then the scenario will not be converted into training data
# Road Network Feature settings
SP = 10  # Number of points to sample per polyline
SL = 128  # Number of nearest polylines to select
DL = 32  # dimension for one-hot encoded lane marking attributes
# Neighboring obstacles features
ON = 10  # number of nearest obstacle neighbors included as tensor for the scenario encoder
OTL = 13  # length of trajectories of neighboring obstacles included as tensor for the scenario encoder


# IRL settings
test_only = False  # only run test data on the already trained model in model_path
FINETUNE = False  # if true, model will load weight of model_path and finetune with the given training dataset
model_path = "data/networks/0025_26.08.16:13:57:45_IRLagent_epoch8_transformer-42_HISTORY_True_DEPTH_15.pth"  # training on small dataset (excluding min() arg error) with warm initialization
FULL_TRAINING = True  # If true, the IRL agent will be trained on the entire dataset, otherwise only on a subset of it (for testing purposes)
N_FEATURES = 8  # Manually defined to make iteration over multiple scenarios possible
USE_SCENARIO_ENCODING = (
    True  # If False, the reward net gets no scenario context (road network, neighbors, planning problem)
)
# Augment MDP states as (s, previous_states) for Markov history encoding in MEDIRL
USE_HISTORY_AUGMENTED_MDP = True
HISTORY_AUGMENTED_DEPTH = 15
SEED = 42  # seed used for training (irl main, dataloader)
USE_TRANSFORMER = True  # Should a transformer be used as the Reward net
## Expert agent settings
N_TRAJECTORIES = 5
DISCOUNT_FACTOR = 0.90
## IRL Training settings
N_EPOCHS = 12  # Training on entire dataset
N_ITERATIONS_PER_SCENARIO = 5  # Training per scenario / datapoint - should be equal to the number of trajectories
assert (
    N_TRAJECTORIES == N_ITERATIONS_PER_SCENARIO
), "Number of trajectories should be equal to the number of iterations per scenario"
# learning rate configurations
LR = 1e-3
USE_LR_SCHEDULER = True  # If true, the learning rate will be adjusted during training according to a scheduler
LR_MIN_FACTOR = 3  # used to determine how low the learning rate can go during training (LR_MIN = LR / LR_MIN_FACTOR)
USE_LR_SCHEDULER_WARMUP = True  # If true, the learning rate will be warmed up during the first few epochs
LR_SCHEDULER_WARMUP = 0.05  # percentage of all iterations used for warmup - has to be between 0 and 1
DROPOUT = 0.1
# initialize value function in value iteration with value function from prev. iteration/epoch to speed up convergence
USE_WARM_V_INITIALIZATION = True
# If this is set to true, we carry the previous V across epochs as well
# might be helpful for smaller datasets, where the reward function is not changing much between epochs, but might be harmful for larger datasets, where the reward function is changing more between epochs
USE_WARM_V_INITIALIZATION_ACROSS_EPOCHS = False
# use saved demonstrations in order to reload already generated demonstrations - speed up
USE_DEMONSTRATION_CACHE = True
EARLY_STOPPING = False  # Enable or disable early stopping logic during training
EARLY_STOPPING_ON_OPT_COLLAPSE = False  # stop training if the optimizer seems to have collapsed
EARLY_STOPPING_PATIENCE = 5  # Number of epochs without improvement before stopping
EARLY_STOPPING_DELTA = 1e-4  # Minimum validation improvement required to reset patience
CURRICULUM_TRAINING = True
CURRICULUM_TOTAL_EPOCHS = 10  # Total number of epochs until curriculum training should reach the full dataset size
CURRICULUM_EASY_FLOOR = 0.2  # Minimum percentage of sampled easy scenarios - starting percentage of training data
p_p_init_state = True
p_p_goal_region = True
p_p_reference_path = True
## Storage settings
SAVE_NETWORK = True  # Bool if NN to be saved at end of training
folder_path_net = "data/networks/"  # when not using relative paths, replace 'commonroad-reach-flow' with '..'
save_wrong_test_scenarios = True  # Bool if wrong test scenarios should be saved for later analysis
## Plotting settings
CMAP = "viridis"


# Tensorboard settings
EXPERIMENT_NUMBER = "0028"  # will be used, if there is no experiment with a number yet, otherwise will be overwritten automatically during Tensorboard run creation
FORCE_EXPERIMENT_NUMBER = (
    False  # if True, the calculated experiment number will be overwritten with the given EXPERIMENT_NUMBER
)
LOGDIR = "../../runs/"  # when not using relative paths, replace 'commonroad-reach-flow' with '..'
MLFLOW_EXTERNAL_TRACKING = False
MLFLOW_EXTERNAL_TRACKING_URI = "http://edmonda.cps.cit.tum.de:5005"
MLFLOW_DIR = "../../mlflow/"


# Expert trajectories settings
xml_scenario_folder = "scenarios/mona_converted/"
max_xml_scenarios_to_convert = 20000  # if this is set, this the script will randomly sample up to max_xml_scenarios_to_convert from the xml_scenario_folder
ACCEPTED_MAPS = [
    []
]  # list of maps that are accepted for a dataset (is a list of lists, for each folder in folder_path_DF one list of accepted maps)
FILTER_NUM_CORRIDORS = None  # only include samples of the dataset that have this exact amount of driving corridors
HEURISTIC = "trajectory"  # heuristic of deciding expert trajectory. Can be 'trajectory' or 'area'
store_DF = GENERATE_DATA or True
folder_path_DF = [  # for otf extraction, the first path is taken
    "data/trajectories/dataframes/mona_csv_traj_static_costs_cartesian_planprob_enc_reachable_goal_region_cleaned_distance/",
    # "data/trajectories/dataframes/highD_csv_traj_static_costs_normalized/",
]

# train val test settings
train_percentage = 0.7
val_percentage = 0.2
test_percentage = 0.1
link_mode = "hardlink"  # "copy" to copy files, "hardlink" to create hard links (also saves disk space but may not be supported on all filesystems)
data_fraction = [  # Fraction of the dataset to use, if you don't want to use all your data
    1.0,
    # 0.4,
]
UPSAMPLING = [  # defines if a dataset has to be upsampled (not copied multiple times but in the dataloader being loaded n times)
    1,
    # 1
]
FILTER_ZERO_DIFFICULTY = True

if isinstance(data_fraction, (int, float)):
    data_fraction = [data_fraction] * len(folder_path_DF)

if isinstance(UPSAMPLING, (int, float)):
    UPSAMPLING = [UPSAMPLING] * len(folder_path_DF)

if len(data_fraction) != len(folder_path_DF):
    raise ValueError(
        f"data_fraction list length ({len(data_fraction)}) must match " f"folder_path_DF length ({len(folder_path_DF)})"
    )


def _suffix_for(frac):
    return f"_{int(frac * 100)}pct" if frac < 1.0 else ""


def _derive_split_folders(paths, fractions):
    train, val, test = [], [], []
    for path, frac in zip(paths, fractions):
        base = path.rstrip("/")
        suffix = _suffix_for(frac)
        train.append(f"{base}_train{suffix}/")
        val.append(f"{base}_val/")
        test.append(f"{base}_test/")
    return train, val, test


folder_path_DF_train, folder_path_DF_val, folder_path_DF_test = _derive_split_folders(folder_path_DF, data_fraction)
