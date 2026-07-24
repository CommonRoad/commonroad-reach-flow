# ScenarioDataLoader - Usage Guide

The `ScenarioDataLoader` provides a unified interface for loading scenarios with MDP environments, features, and expert demonstrations for training and inference.

## Overview

### Components

1. **ScenarioDataset**: Base dataset class that loads individual scenarios from dataframe files and creates `ReachGraphMDP` environments.

2. **ScenarioItem**: Named tuple containing:
   - `env`: ReachGraphMDP environment instance
   - `filename`: Original dataframe filename
   - `features`: Feature matrix (n_states, n_features)
   - `transition_probabilities`: Transition probabilities (n_states, n_states, n_actions)
   - `reward`: Reward vector (n_states,)
   - `initial_state_distribution`: Initial state distribution

3. **ScenarioDataLoader**: Main dataloader that manages environments, demonstrations, caching, and iteration over train/val/test splits.

## Basic Usage

### Initialization

```python
from irl.dataloader import ScenarioDataLoader

# Use default folders from config
dataloader = ScenarioDataLoader(enable_cache=True, verbose=True)

# Or specify custom folders/files
dataloader = ScenarioDataLoader(
    train_files=["scenario1.parquet", "scenario2.parquet"],
    val_files=["scenario3.parquet"],
    test_files=["scenario4.parquet"],
    enable_cache=True,
)
```

### Getting Dataset Sizes

```python
sizes = len(dataloader)
print(f"Train: {sizes['train']}, Val: {sizes['val']}, Test: {sizes['test']}")
```

### Iterating Over Training Data with Demonstrations

```python
reward_net = create_reward_network()
optimizer = torch.optim.Adam(reward_net.parameters())

for epoch in range(num_epochs):
    for scenario_item, demonstrations in dataloader.iterate_train(
        generate_demonstrations_flag=True,
        n_trajectories=5,
        discount_factor=0.9,
        seed=1,
        show_progress=True
    ):
        mdp = scenario_item.env
        features = scenario_item.features
        transition_probs = scenario_item.transition_probabilities

        # Train reward network
        maxent_irl = MaximumEntropyDeepIRL(
            mdp, demonstrations, reward_net, optimizer,
            iterations=5, gamma=0.9
        )
        rewards, metrics = maxent_irl.train()
```

### Validation Loop

```python
reward_net.eval()
with torch.no_grad():
    for scenario_item in dataloader.iterate_val(show_progress=True):
        mdp = scenario_item.env

        # Validate reward network
        maxent_irl = MaximumEntropyDeepIRL(
            mdp, [], reward_net, optimizer,
            iterations=1, gamma=0.9
        )
        found_expert_traj = maxent_irl.validate()
```

### Test Loop

```python
reward_net.eval()
with torch.no_grad():
    for scenario_item in dataloader.iterate_test(show_progress=True):
        mdp = scenario_item.env

        # Test reward network
        maxent_irl = MaximumEntropyDeepIRL(
            mdp, [], reward_net, optimizer,
            iterations=1, gamma=0.9
        )
        result = maxent_irl.validate()
```

### Direct Access to Scenarios

```python
# Get scenario by type and index
scenario_item = dataloader.get_scenario("train", idx=0)
mdp = scenario_item.env

# Get demonstrations for a scenario
demonstrations = dataloader.get_demonstrations(
    "train", idx=0,
    n_trajectories=5,
    discount_factor=0.9,
    seed=1
)
```

## Caching

The dataloader implements caching for both environments and demonstrations:

```python
# Enable caching (default: True)
dataloader = ScenarioDataLoader(enable_cache=True)

# Check cache statistics
stats = dataloader.get_cache_stats()
print(f"Cached environments: {stats['environment_cache_size']}")
print(f"Cached demonstrations: {stats['demonstrations_cache_size']}")

# Clear cache
dataloader.clear_cache()
```

## Configuration

### Default Folders (from config.py)

- Train: `data/trajectories/dataframes/dataset_folder_train/`
- Val: `data/trajectories/dataframes/dataset_folder_val/`
- Test: `data/trajectories/dataframes/dataset_folder_test/`

### Environment Parameters

```python
dataloader = ScenarioDataLoader(
    initial_state_distribution=0,  # Starting state index
    render_mode="rgb_array",       # "human" or "rgb_array"
    enable_cache=True,             # Cache environments
    verbose=True,                  # Print debug info
)
```

## Key Features

- **Unified Interface**: Single dataloader for training, validation, and testing
- **Automatic Caching**: Environments and demonstrations cached to reduce overhead
- **Demonstration Generation**: Automatic expert trajectory generation using ValueIterationAgent
- **Configurable**: Support for custom folder paths or specific file lists
- **Progress Tracking**: Optional progress bars during iteration
- **Efficient**: Lazy loading with optional caching

## Integration with IRL_main.py

The refactored `IRL_main.py` uses the dataloader:

```python
from irl.dataloader import ScenarioDataLoader

# Setup dataloader instead of manual configuration
dataloader = ScenarioDataLoader(
    train_files=training_files,
    val_files=validation_files,
    test_files=test_files,
    enable_cache=True,
)

# Training loop
for epoch in range(n_epochs):
    for scenario_item, demonstrations in dataloader.iterate_train(...):
        # Training code here

    for scenario_item in dataloader.iterate_val(...):
        # Validation code here

# Test loop after all epochs
for scenario_item in dataloader.iterate_test(...):
    # Test code here
```

## Benefits

1. **Cleaner Code**: Removes manual environment creation and caching logic
2. **Consistency**: Uniform data loading across training and inference
3. **Flexibility**: Easy to add new data splits or modify loading behavior
4. **Performance**: Integrated caching reduces repeated I/O and computations
5. **Maintainability**: Centralized data loading logic easier to update and test
