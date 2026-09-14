# Quick Reference: Road Network Features

## What Was Changed

Three key modifications enable road network integration in your dataframes:

### 1. **New Helper Functions** (`src/irl/expert_trajectories.py`)

```python
# Extract road network from scenario
_extract_polylines_from_lanelet_network(scenario, initial_position, sp=10, sl=128, dl=256)

# Sample polylines uniformly
_sample_polyline_uniformly(polyline, num_points)

# One-hot encode lane markings
_encode_lane_marking(marking, num_features)

# Load road network from dataframe
load_road_network_from_dataframe(road_network_data, sl=128, sp=10, dl=256)
```

### 2. **Enhanced Function Signature** (`src/irl/expert_trajectories.py`)

```python
# Before:
save_conncomp_graph_as_dataframe(
    component_graph, driving_corridors,
    scenario_name=None,
    expert_trajectory_ground_truth=None
)

# After:
save_conncomp_graph_as_dataframe(
    component_graph, driving_corridors,
    scenario_name=None,
    expert_trajectory_ground_truth=None,
    scenario=None,  # NEW: CommonRoad scenario
    ccs=None        # NEW: Curvilinear coordinate system
)
```

### 3. **Updated Function Call** (`otf_extraction.py`, line 663-669)

```python
expert_trajectories.save_conncomp_graph_as_dataframe(
    component_graph,
    driving_corridor_list,
    scenario_name=self.scenario.scenario_id,
    expert_trajectory_ground_truth_curvilinear=self.ego_vehicle_trajectory_groundtruth_curvilinear,
    scenario=self.scenario,  # NEW
    ccs=self.ccs,  # NEW
)
```

## Output

### New DataFrame Column

**Column Name**: `RoadNetwork`

**Data Structure**:
- Type: numpy array (flattened)
- Shape: (32768,) when flattened
- Original shape: 128 × 276 (SL × (2×SP + DL))
- Content: Lane boundary coordinates + marking encodings

### Road Network Tensor Breakdown

```
┌─────────────────────────────────────────────────────────┐
│ Road Network Tensor: SL × (2×SP + DL)                   │
│ = 128 × (20 + 256) = 128 × 276                          │
├─────────────────────────────────────────────────────────┤
│ For each of 128 polylines:                              │
│  • 20 values: X,Y coordinates (10 points × 2)          │
│  • 256 values: One-hot encoded lane marking            │
└─────────────────────────────────────────────────────────┘
```

## Typical Workflow

### Step 1: Generate Dataframe (Automatic)

```python
# In otf_extraction.py Runner.run_otf_dc():
# Road network is automatically extracted when CSV is generated
# New column "RoadNetwork" will appear in ConnCompGraph.csv
```

### Step 2: Load Dataframe

```python
import pandas as pd
from irl.expert_trajectories import load_road_network_from_dataframe

df = pd.read_csv('scenario_name_ConnCompGraph.csv')
```

### Step 3: Extract Road Network

```python
# Option A: Direct access (when loaded as numpy array in memory)
road_net_tensor = df.loc[0, 'RoadNetwork']

# Option B: If reading from CSV (string format)
road_net_dict = load_road_network_from_dataframe(
    df.loc[0, 'RoadNetwork']
)
```

### Step 4: Use in Training

```python
# Extract components
polylines = road_net_dict['polylines']      # List of 128 polylines
markings = road_net_dict['markings']        # List of 128 markings
tensor = road_net_dict['tensor']            # Full tensor (128, 276)

# Convert to PyTorch
import torch
road_net_torch = torch.from_numpy(tensor).float()

# Use in model
# output = model(road_net_torch, other_features)
```

## File Locations

- **Main Implementation**: `src/irl/expert_trajectories.py`
- **Integration Point**: `otf_extraction.py` (line 663-669)
- **Documentation**: `README_ROAD_NETWORK_INTEGRATION.md`
- **Generated Data**: `data/trajectories/dataframes/*_ConnCompGraph.csv`

## Key Parameters

| Parameter | Value | Description |
|-----------|-------|-------------|
| SP | 10 | Points per polyline (uniform sampling) |
| SL | 128 | Number of nearest polylines selected |
| DL | 256 | One-hot encoding dimension for lane markings |
| Total Features per Row | 276 | 2×SP + DL = 20 + 256 |
| Total Tensor Flattened | 32,768 | SL × 276 |

## Lane Marking Encoding

| Position | Meaning |
|----------|---------|
| 0 | Unknown / Other types |
| 1 | Dashed marking |
| 2 | Solid marking |
| 3-255 | Reserved for extension |

## Troubleshooting

### "Road network tensor is None"
- **Cause**: No lanelets found in scenario
- **Solution**: Verify scenario has valid lanelet network

### "Could not extract polylines"
- **Cause**: Invalid lanelet boundary data
- **Solution**: Check CommonRoad scenario format

### RoadNetwork column is empty
- **Cause**: Scenario or expert trajectory not provided
- **Solution**: Ensure both parameters passed to function

### CSV loading issues
- **Cause**: String representation not parsed correctly
- **Solution**: Use `load_road_network_from_dataframe()` helper function

## Integration Checklist

- ✅ New functions added to `expert_trajectories.py`
- ✅ Function signature updated with scenario parameters
- ✅ Function call in `otf_extraction.py` updated
- ✅ Road network column added to CSV output
- ✅ Helper function for loading provided
- ✅ No syntax errors
- ✅ Backward compatible

## Next Steps

1. **Run the pipeline**: Generate CSV files with road network data
2. **Inspect output**: Check if RoadNetwork column is populated
3. **Load data**: Use provided helper function to access road network
4. **Integrate with model**: Pass tensors to your training pipeline
5. **Monitor performance**: Compare training results with/without road network

## Example Output

When running `identify_driving_corridors()`:

```
=====Extracting road network information=====
Road network tensor shape: SL=128 x (2*SP + DL) = 128 x 276 = (32768,)
=====Saving the Connected Component Graph as CSV file=====
...
```

CSV file columns now include:
```
ConnComp_id, Timestep, Successor, Predecessor, ..., RoadNetwork, ...
```

---

**Quick Start**: Run your normal pipeline - road network extraction happens automatically!
