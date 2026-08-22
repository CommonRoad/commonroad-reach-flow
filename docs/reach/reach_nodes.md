# Reach Nodes

While all reach nodes carry a representation of the continuous reachable set, it may be useful to track additional information.
Thus, this package supports several node types that are listed below.

## `CollisionReachNode`

The most basic reach node that is just able to track its own parents in the reachability graph.
The continuous reachable set is represented as a base set, i.e., the Cartesian product of two 2D polygons.

### Compatible Initializers

- `CartesianUncertaintyInitializer`
- `CurvilinearUncertaintyInitializer`

### Compatible Layers

- `CollisionFilter`
- `PointMassPropagator`
- `PositionRepartitioner`
- `Sequential`
- `Timed`

### Compatible Post-Processors

- `CenterToRearShifter`
- `DanglingNodePruner`
- `GoalRegionPruner`
- `Sequential`

## `SemanticReachNode`

Like [`CollisionReachNode`](#collisionreachnode), but it also tracks semantic information about the progress towards specification satisfaction.

### Compatible Initializers

- `CartesianUncertaintyInitializer`
- `CurvilinearUncertaintyInitializer`

### Compatible Layers

- `CollisionFilter`
- `PointMassPropagator`
- `PositionRepartitioner`
- `SemanticSplitter`
- `Sequential`
- `Timed`
- `Grouped`

### Compatible Post-Processors

- `CenterToRearShifter`
- `DanglingNodePruner`
- `GoalRegionPruner`
- `SemanticFinalStatePruner`
- `Sequential`

## `DynamicReachNode`

This reach node can track information mentioned for any of the nodes listed above.
When accessing the information, it will dynamically check if the required information is present.
Thus, this node is compatible with all initializers, layers, and post-processors.
