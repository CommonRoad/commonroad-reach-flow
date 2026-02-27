## CommonRoad-Reach-Semantic: A Toolbox for Specification-Compliant Reachability Analysis of Automated Vehicles
## IRL-Cost-function: An implementation to compute driving corridor cost functions using IRL and the CommonRoad-Reach-Flow Toolbox

### System Requirements

The software is written in Python 3.10 and C++-20, and was tested on Ubuntu 24.04.


### Installation
The installation in the README (or README_FOR_DEVS) is required to complete before using the functionality implemented here.

Some additional dependencies are required,
these include pandas, pytorch, and scikit-learn.

The relative paths in the code are set according to an environment running in the root directory of the repository.
  This was due to the training setup used.


### How to run
First, generate the training data by running the *otf_extraction.py* script.
    Hardcoded paths to training data will probably need to be changed.

Then run the *IRL_main.py* script.
 The parameter *full_training* can be changed to *False*, this will then only train on a few hardcoded scenarios.
    Again, hardcoded paths will need to be adjusted to your system.

There might be a problem due to relative paths, the current setup requires the user to run the scripts from the parent directory of the repository.
```bash
gdb -ex r --args python3 -m commonroad-reach-flow.IRL.IRL_main
```

### Data-flow for IRL training
The data-flow for training the IRL model is shown in the following diagram.

** Generate training data **
└── otf_extraction.py ***run this script***
    └── otf_extraction.identify_driving_corridors *Method for iterating through all XML files(scenarios) at a location*
        ├── *Reachability analysis and Corridor Generation on the scenario*
        └── expert_trajectories.save_conncomp_graph_as_dataframe(component_graph, driving_corridors, scenario_name)
            ├── *Method to save connectedComponents graphs as Dataframes stored as CSV files*
            ├── expert_trajectories.decide_expert_trajectory(ConnCompGraphDF)
            │   └── *Determines the expert driving corridor among available driving corridors*
            └── * Driving Corridor is saved as a CSV file. Driving Corridor contains expert driving corridor information*

** Train the IRL reward function **
└── IRL_main.py ***run this script***
    ├── *Initialize or load the IRL NN. Then handles training epochs, generating MDP envs per scenario, sending the MDP envs to the IRL agent*
    ├── **Training loop**
    │   ├── cr_mdp.ReachGraphMDP(scenario_filepath) *Create the MDP environment, per scenario*
    │   ├── value_itertation.ValueIterationAgent(env) *Create Expert agent*
    │   ├── expert_trajectories.generate_demonstrations(expert_agent, env, n_trajectories) *Generate expert demonstrations*
    │   ├── IRL_agent.MaximumEntropyDeepIRL(env, demonstrations, reward_net, optimizer, iterations).train() *Train the IRL reward network*
    │   └── *Repeated for all scenarios in the training set*
    ├── **Validation loop**
    │   ├── reward_net.eval() *Change to evaluation mode during Validation*
    │   ├── cr_mdp.ReachGraphMDP(scenario_filepath) *Create the MDP environment, per scenario*
    │   ├── IRL_agent.MaximumEntropyDeepIRL(env, demonstrations, reward_net, optimizer, iterations).validate() *Validate the IRL reward network*
    │   ├── MaximumEntropyDeepIRL.save_network_checkpoint(epoch) *Save the model checkpoint*
    │   └── *Repeated for all scenarios in the validation set*
    └── **Test loop**
        ├── reward_net.eval() *Change to evaluation mode during Test*
        ├── cr_mdp.ReachGraphMDP(scenario_filepath) *Create the MDP environment, per scenario*
        ├── IRL_agent.MaximumEntropyDeepIRL(env, demonstrations, reward_net, optimizer, iterations).validate() *Reuse the validation method*
        └── *Repeated for all scenarios in the Test set*


### Simplified Software Structure of the files modified in this branch
Only the most important files and their location is presented.
A more comprehensive view of the software structure can be found in *simplified_software_structure.txt*

otf_extraction.py has been modified to iterate over all scenarios in the dataset, compute BB of expert trajectory surrogate, and save the ConnCompGraph as a csv file.

A more complete software structure is shown in the file simplified_software_structure.txt.
Here it is annotated with some comments.

├── data
│   ├── cost_graphs
│   │   └── *Early illustrations of the costs calculated by a manually defined cost function*
│   ├── networks
│   │   └── *Collection of pre-trained networks*
│   ├── plots
│   │   └── *Assortment of plots, primarely used for understanding.*
│   └── trajectories
│       ├── *Collection of all the CSV used in the experiments.*
│       └── dataframes
│          ├── csv
│          │  ├── *All CSV files*
│          │  └── (Total: 16739 files)
│          ├── csv_reachgraph
│          │  ├── *CSV files containing the reachability graph of the trajectories, not used for learning (redundant).*
│          │  └── (Total: 16739 files)
│          ├── csv_test
│          │  ├── *Test CSV files*
│          │  └── (Total: 1675 files)
│          ├── csv_train
│          │  ├── *Train CSV files*
│          │  └── (Total: 11717 files)
│          └── csv_val
│             ├── *Validation CSV files*
│             └── (Total: 3347 files)
├── IRL
│   ├── *Folder containing the code for the IRL implementation*
│   ├── environmets
│   │   ├── base_mdp.py
│   │   │   └── *A simple Markov Decision Process (MDP) environment. Used as the base for the cr_mdp environment used in learning*
│   │   └── cr_mdp.py
│   │       └── *A Environment script for handling the adaption of CR ConnCompGraphs into Gymnasium envs*
│   ├── expert_trajectories.py
│   │   └── *Methods for handling the expert trajectories, generate expert demonstrations, save ConnCompGraphs as CSV, and deciding the expert driving corridor*
│   ├── IRL_agent.py
│   │   └── *The IRL agent implementation, includes the script for training on a single scenario*
│   ├── IRL_main.py
│   │   └── *The main IRL handler, initiates the IRL and expert agents, and handles the training loop*
│   ├── transformer_net.py
│   │   └── *Script where the transformer network is defined*
│   └── value_iteration.py
│   │   └── *Approximate value iteration implementation, used to compute policy from rewards*
├── main.py
├── otf_extraction.py
├── runs
    ├── *Collection of the runs collected during training* (Used in TensorBoard)
│   ├── CSV_generation
│   │   └── *Log of conversion of the scenarios to CSV*
│   └── Transformer_IRL
│       └── *Training run log*
├── scenarios
│   ├── highD_converted
│   │   └── *HighD scenarios converted to xml*
│   └── original
│       └── *Original scenarios included in commonroad-reach-flow*
├── temp.py
│   └── *Temp file used for various purposes during development, now contains a plot used in the final presentation*
└── utils
    ├── *Utiliation methods, used for different purposes during development*
    ├── *Mostly not relevant to the IRL implementation, handle_dataset.py is used to do the train-test-val split*
    ├── config.py
    │   └── *Configuration file for the IRL implementation*
    ├── handle_dataset.py
    │   └── *Conducts the train-test-val split, and can identify unconverted scenarios by comparing two directories*
    ├── verbose_info.py
    │   └── *Contains several methods which are not used for IRL training, but was used during development for understanding*
    ├── visualize_costs.py
    │   └── *Offers the CostVisualizer class, which can be used in otf_extraction to add calculated cost to an networkx Graph for visualization purposes*
    └── visualize_graph.py
        └── *Creates a visualization of the ConnCompGraph from a CSV file contain scenario information*


### Nice-to-have features
Below I've included some features that I believe would be nice to have, but were unable to implement due to time constraints.

- [ ] Store NN architecture parameters when saving the model.
  - This would allow for the model to be loaded with the same architecture, without having to manually specify the architecture.
- [ ] Only extract/compute the NN input once.
  - The two current implementations are very similar but differ due to the object-types available during computation.
  - Currently implementaion exists in `expert_trajectories.py l134-l209` and `otf_extraction l107-l146` methods.
  - Since the NN input is computed in two places, mistakes can cause crucial errors when the NN input computation is changed.
