# Cost Functions

Cost functions measure the quality of a driving corridor for motion planning.
The cost of a corridor is the sume of the costs of the contained connected components.
To compute the cost of a connected component, we can either define a cost function directly on the component or aggregate the costs of the `ReachNode`s in the component.
We will use the following notation:

- $C$ denotes a connected component, represented as a set of reach nodes
- $R$ denotes a reach node

The provided cost functions are listed below.

## Connected Component Cost Functions

### Direct Cost Functions

#### `AreaCost`

The cost is
\\[ \exp(-w \cdot \mathrm{area}(C)), \\]
where $w$ is a configurable weight and $\mathrm{area}(C)$ is the (overlap-free) drivable area of the component.

#### `TimeStepCost`

The cost corresponds to the negative time step of the component.

#### `TrapStateCost`

This cost function only works for components including semantic information (e.g., those using [`SemanticReachNode`s](../reach/reach_nodes.md#semanticreachnode)) and needs to be configured with the specification automaton.
The cost corresponds to the number of trapped semantic states in the component, i.e., those that will never reach a final state of the automaton.
For components of the final time step, we consider all states that are not final states to be trapped.

### Aggregated Cost Functions

#### `SumCost`

Configured with a cost function $f$ for reach nodes, the cost is
\\[ \sum_{R \in C} f(R). \\]

#### `NegExpSumCost`

Configured with a cost function $f$ for reach nodes, the cost is
\\[ \exp(-w \cdot \sum_{R \in C} f(R)), \\]
where $w$ is a configurable weight.

#### `WeightedMeanCost`

Configured with a cost function $f$ for reach nodes, the cost is
\\[ \frac{\sum_{R \in C} \mathrm{area}(R) \cdot f(R)}{\sum_{R \in C} \mathrm{area}(R)}, \\]
where $\mathrm{area}(R)$ is the drivable area of the reach node.

### Meta Cost Functions

#### `LexicographicCost`

Takes several cost functions and combines them into a lexicographic order, i.e., the first cost function is the most important, the second cost function only breaks ties on the first, and so on.

#### `WeightedSumCost`

Combine several cost functions into a weighted sum.

#### `PredictiveCost`

Predict the value of a cost function for future time steps.
To this end, the cost function needs to be configured with the component graph of the previous planning cycle.
We then try to match the connected component to the previous graph and predict its future cost according to the future evolution of the matching components in the graph.

## Reach Node Cost Functions

### Basic Cost Functions

#### `MeanVLonCost`

The cost is
\\[ \frac{\overline{v}\_\mathtt{lon} - \underline{v}\_\mathtt{lon}}{2}, \\]
where $\overline{v}_\mathtt{lon}$ and $\underline{v}_\mathtt{lon}$ are the maximum and minimum reachable longitudinal velocity of the reach node.

### Meta Cost Functions

#### `CachedCost`

Caches the results of the given cost function to avoid recomputing them.
