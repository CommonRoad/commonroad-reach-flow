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
#### HighD dataset
If starting from the highD dataset, the scenarios need to be converted to the CommonRoad format first.
This can be done by running the [dataset_converters](https://gitlab.lrz.de/cps/commonroad/commonroad-dataset-converter). Example command for converting the highD dataset (path to highD dataset has to be the folder containing the data folder containing the scenarios):
```bash
crconvert --obstacles-start-at-zero --keep-ego /path/to/highD/dataset /path/to/output/directory highd
```
It is important to keep the --keep-ego flag, as the IRL implementation relies on the ego vehicle being included in the scenario, as the expert trajectory will be extracted from the ego vehicle's trajectory. The Dynamic Obstacle will be removed during the training, but is required for the expert trajectory extraction.


#### ExiD dataset
If starting from the ExiD dataset, the scenarios need to be converted to the CommonRoad format first.
This can be done by running the [dataset_converters](https://gitlab.lrz.de/cps/commonroad/commonroad-dataset-converter). Example command for converting the ExiD dataset (path to ExiD dataset has to be the folder containing the data folder containing the scenarios):
```bash
crconvert --obstacles-start-at-zero --keep-ego /path/to/ExiD/dataset /path/to/output/directory exid
```
It is important to keep the --keep-ego flag, as the IRL implementation relies on the ego vehicle being included in the scenario, as the expert trajectory will be extracted from the ego vehicle's trajectory. The Dynamic Obstacle will be removed during the training, but is required for the expert trajectory extraction.


As we need to comply to more rules in the ExiD dataset (R_G1, R_I5), we have to include them in the otf extraction. In order to not have to simplify every ruleset for every extraction, it is recommended to simplify the ruleset once for every scenario and save them in json format. Before simplification, it is important to set the configuration for v and a (e.g. v_lon_min, v_lon_max, etc) similar to what is set in the otf_extraction script!
For the simplification of the rules, copy the script simplify_folder.py from this folder as well as the module cr_reach_flow.scenario (for the resampling logic) into the repo [CommonRoad-Rule-Simplification](https://gitlab.lrz.de/cps/commonroad/commonroad-rule-simplification/-/tree/main?ref_type=heads). Then let the script simplify_folder.py run on the folder containing the converted ExiD scenarios. This will create a json file for every scenario in the folder, which contains the simplified ruleset.

Then, in the otf extraction script, use the simplified ruleset for extraction. This is dones by loading the json files, if they exist. This code is already provided.

#### OTF Extraction itself

First, generate the training data by running the *otf_extraction.py* script.
    Hardcoded paths to training data will probably need to be changed.

To generate the train/test/val split, the *handle_dataset.py* script can be used. This will generate a train/test/val split based on the scenarios available in the specified directory. The generated split is stored as a CSV file, which is then used in the *IRL_main.py* script to load the scenarios for training, validation, and testing.

Then run the *IRL_main.py* script.
 The parameter *full_training* can be changed to *False*, this will then only train on a few hardcoded scenarios.
    Again, hardcoded paths will need to be adjusted to your system.

There might be a problem due to relative paths, the current setup requires the user to run the scripts from the parent directory of the repository.
```bash
gdb -ex r --args python3 -m irl.IRL_main
```

### How to run with Docker
As there are many dependencies regarding env variables for getting git commit hashes and docker image information into the container to log them in mlflow, it is recommended to build the docker image with the provided `docker_build.sh`:
```bash
echo -e "UID=$(id -u)\nGID=$(id -g)" > .env  # this is needed in order for you to be the owner of the files created - also see Docker Compose section
./docker_build.sh
```
If none of this information is required from your side, you can also build the docker image with the provided Dockerfile.
```bash
docker build -t commonroad-reach-flow .
```
or with docker compose:
```bash
docker compose build
```

### Setup folder structure for persistent data
Make sure to create the needed folder structure for the docker volumes, so the folders exist. For simplicity, use the `setup_persistent_folder.sh` script, where you only have to give the path to the base directory, which should contain your persistent data for csv files, networks and tensorboard logging.
```bash
./setup_persistent_folder.sh ~/base/path/to/persistent/data
```

For running the docker container as your user (instead of root, in order to have full rights on the data written from the container), you have to create a .env file containig your user ID and group ID. This is already done in the setup script as well.
#### Docker CLI
Mount all folders, that you want to contain persistent data. In the `dataframes` directory, we store the csv files of the `otf_extraction.py` script. In `networks` we store the neural networks after training with `IRL_main.py`. In the `scenarios` folder we store the xml files of the converted highD scenarios. In `runs` we save the logs from the tensorboard during CSV creation and IRL training.

For the case you want to adjust some settings in the `config.py` file, but don't want to build the whole docker image again, just mount your current `config.py` file. If not mounted, the `config.py` from the docker image will be used.
```bash
docker run \
  -v $(pwd)/data/trajectories/dataframes:/app/data/trajectories/dataframes \
  -v $(pwd)/data/networks:/app/data/networks \
  -v $(pwd)/scenarios:/app/scenarios \
  -v $(pwd)/runs:/app/runs \
  -v $(pwd)/my_config.py:/config/config.py \
  commonroad-reach-flow
```
You can run different scripts with this setup. If you just use the command from above, you will start otf extraction.

But you can also define the script to run, e.g. by:
```bash
docker run \
  -v ... \
  commonroad-reach-flow \
  src/irl/IRL_main.py
```
#### Docker Compose
The docker compose runs the docker container with your user ID, so you have full access on the files created during the runs of the container. If you used the `setup_persistent_folder.sh` script, the .env file containing your user ID and group ID, is already created. If not, you can also run the following command:
```bash
echo -e "UID=$(id -u)\nGID=$(id -g)" > .env
```
In order to reduce the lines of code on the CLI for running the docker container, a docker compose file was provided. With this docker compose file, you can start two different scripts:
```bash
docker compose run otf_extraction
docker compose run irl_main
```
The volume mounts are predefined in the script, so please adjust before using it.

#### Tensorboard with Docker on the Server
Use SSH tunnels with port forwarding to run the Tensorboard server on the server but to access it from your browser. For this, log into the server with SSH as follows:
```bash
ssh -L 6006:localhost:6006 your-user@servername.cps.cit.tum.de
```

Logged in, run the following docker compose command in your repository folder:
```bash
docker compose up tensorboard
```

Now you can access the tensorboard from your browser by using [http://localhost:6006](http://localhost:6006)

#### MLFlow to keep track of your experiments
MLFlow is a tool to keep track of your experiments. It can be used to log metrics, parameters, and artifacts. It can be used to compare different runs of your experiments and to visualize the results. It can be used to keep track of your experiments and to compare different runs of your experiments. It can be used to visualize the results and to keep track of your experiments.

You can run it locally by using the following command:
```bash
mlflow ui --backend-store-uri ./path/to/mlruns --port 5000
```

Or you run it with the docker compose file provided in the repository. The docker compose file will run the mlflow server and the mlflow ui. You can access the mlflow ui from your browser by using [http://localhost:5000](http://localhost:5000)
```bash
ssh -L 5005:localhost:5005 your-user@servername.cps.cit.tum.de
```
```bash
docker compose up mlflow
```

### Data-flow for IRL training
The data-flow for training the IRL model is shown in the following diagram.

** Generate training data **<br>
└── otf_extraction.py ***run this script***<br>
   └── otf_extraction.identify_driving_corridors *Method for iterating through all XML files(scenarios) at a location*<br>
      ├── *Reachability analysis and Corridor Generation on the scenario*<br>
      └── expert_trajectories.save_conncomp_graph_as_dataframe(component_graph, driving_corridors, scenario_name)<br>
         ├── *Method to save connectedComponents graphs as Dataframes stored as CSV files*<br>
         ├── expert_trajectories.decide_expert_trajectory(ConnCompGraphDF)<br>
         │  └── *Determines the expert driving corridor among available driving corridors*<br>
         └── *Driving Corridor is saved as a CSV file. Driving Corridor contains expert driving corridor information*<br>

** Train the IRL reward function **<br>
└── IRL_main.py ***run this script***<br>
   ├── *Initialize or load the IRL NN. Then handles training epochs, generating MDP envs per scenario, sending the MDP envs to the IRL agent*<br>
   ├── **Training loop**<br>
   │  ├── cr_mdp.ReachGraphMDP(scenario_filepath) *Create the MDP environment, per scenario*<br>
   │  ├── value_itertation.ValueIterationAgent(env) *Create Expert agent*<br>
   │  ├── expert_trajectories.generate_demonstrations(expert_agent, env, n_trajectories) *Generate expert demonstrations*<br>
   │  ├── IRL_agent.MaximumEntropyDeepIRL(env, demonstrations, reward_net, optimizer, iterations).train() *Train the IRL reward network*<br>
   │  └── *Repeated for all scenarios in the training set*<br>
   ├── **Validation loop**<br>
   │  ├── reward_net.eval() *Change to evaluation mode during Validation*<br>
   │  ├── cr_mdp.ReachGraphMDP(scenario_filepath) *Create the MDP environment, per scenario*<br>
   │  ├── IRL_agent.MaximumEntropyDeepIRL(env, demonstrations, reward_net, optimizer, iterations).validate() *Validate the IRL reward network*<br>
   │  ├── MaximumEntropyDeepIRL.save_network_checkpoint(epoch) *Save the model checkpoint*<br>
   │  └── *Repeated for all scenarios in the validation set*<br>
   └── **Test loop**<br>
      ├── reward_net.eval() *Change to evaluation mode during Test*<br>
      ├── cr_mdp.ReachGraphMDP(scenario_filepath) *Create the MDP environment, per scenario*<br>
      ├── IRL_agent.MaximumEntropyDeepIRL(env, demonstrations, reward_net, optimizer, iterations).validate() *Reuse the validation method*<br>
      └── *Repeated for all scenarios in the Test set*<br>


### Simplified Software Structure of the files modified in this branch
Only the most important files and their location is presented.
A more comprehensive view of the software structure can be found in *simplified_software_structure.txt*

otf_extraction.py has been modified to iterate over all scenarios in the dataset, compute BB of expert trajectory surrogate, and save the ConnCompGraph as a csv file.

A more complete software structure is shown in the file simplified_software_structure.txt.
Here it is annotated with some comments.

├── data<br>
│  ├── cost_graphs<br>
│  │  └── *Early illustrations of the costs calculated by a manually defined cost function*<br>
│  ├── networks<br>
│  │  └── *Collection of pre-trained networks*<br>
│  ├── plots<br>
│  │  └── *Assortment of plots, primarely used for understanding.*<br>
│  └── trajectories<br>
│     ├── *Collection of all the CSV used in the experiments.*<br>
│     └── dataframes<br>
│        ├── csv<br>
│        │  ├── *All CSV files*<br>
│        │  └── (Total: 16739 files)<br>
│        ├── csv_reachgraph<br>
│        │  ├── *CSV files containing the reachability graph of the trajectories, not used for learning (redundant).*<br>
│        │  └── (Total: 16739 files)<br>
│        ├── csv_test<br>
│        │  ├── *Test CSV files*<br>
│        │  └── (Total: 1675 files)<br>
│        ├── csv_train<br>
│        │  ├── *Train CSV files*<br>
│        │  └── (Total: 11717 files)<br>
│        └── csv_val<br>
│           ├── *Validation CSV files*<br>
│           └── (Total: 3347 files)<br>
├── src<br>
│  └── irl<br>
│     ├── *Folder containing the code for the IRL implementation*<br>
│     ├── environmets<br>
│     │  ├── base_mdp.py<br>
│     │  │  └── *A simple Markov Decision Process (MDP) environment. Used as the base for the cr_mdp environment used in learning*<br>
│     │  └── cr_mdp.py<br>
│     │     └── *A Environment script for handling the adaption of CR ConnCompGraphs into Gymnasium envs*<br>
│     ├── expert_trajectories.py<br>
│     │  └── *Methods for handling the expert trajectories, generate expert demonstrations, save ConnCompGraphs as CSV, and deciding the expert driving corridor*<br>
│     ├── IRL_agent.py<br>
│     │  └── *The IRL agent implementation, includes the script for training on a single scenario*<br>
│     ├── IRL_main.py<br>
│     │  └── *The main IRL handler, initiates the IRL and expert agents, and handles the training loop*<br>
│     ├── transformer_net.py<br>
│     │  └── *Script where the transformer network is defined*<br>
│     └── value_iteration.py<br>
│         └── *Approximate value iteration implementation, used to compute policy from rewards*<br>
├── main.py<br>
├── otf_extraction.py<br>
├── runs<br>
│  ├── *Collection of the runs collected during training* (Used in TensorBoard)<br>
│  ├── CSV_generation<br>
│  │  └── *Log of conversion of the scenarios to CSV*<br>
│  └── Transformer_IRL<br>
│     └── *Training run log*<br>
├── scenarios<br>
│  ├── highD_converted<br>
│  │  └── *HighD scenarios converted to xml*<br>
│  └── original<br>
│     └── *Original scenarios included in commonroad-reach-flow*<br>
├── temp.py<br>
│  └── *Temp file used for various purposes during development, now contains a plot used in the final presentation*<br>
└── utils<br>
   ├── *Utiliation methods, used for different purposes during development*<br>
   ├── *Mostly not relevant to the IRL implementation, handle_dataset.py is used to do the train-test-val split*<br>
   ├── config.py<br>
   │  └── *Configuration file for the IRL implementation*<br>
   ├── handle_dataset.py<br>
   │  └── *Conducts the train-test-val split, and can identify unconverted scenarios by comparing two directories*<br>
   ├── verbose_info.py<br>
   │  └── *Contains several methods which are not used for IRL training, but was used during development for understanding*<br>
   ├── visualize_costs.py<br>
   │  └── *Offers the CostVisualizer class, which can be used in otf_extraction to add calculated cost to an networkx Graph for visualization purposes*<br>
   └── visualize_graph.py<br>
      └── *Creates a visualization of the ConnCompGraph from a CSV file contain scenario information*<br>


### Nice-to-have features
Below I've included some features that I believe would be nice to have, but were unable to implement due to time constraints.

- [ ] Store NN architecture parameters when saving the model.
  - This would allow for the model to be loaded with the same architecture, without having to manually specify the architecture.
- [ ] Only extract/compute the NN input once.
  - The two current implementations are very similar but differ due to the object-types available during computation.
  - Currently implementaion exists in `expert_trajectories.py l134-l209` and `otf_extraction l107-l146` methods.
  - Since the NN input is computed in two places, mistakes can cause crucial errors when the NN input computation is changed.
