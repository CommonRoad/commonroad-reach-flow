# Post-Processors

Post-processors are applied to the finished reachability graph to perform further analysis.
We distinguish between basic post-processors and meta post-processors that are applied on top of other post-processors.
The provided post-processors are listed below.

## Basic Post-Processors

### `DanglingNodePruner`

Recursively removes all nodes that do not have any successors (except those at the final time step).

### `GoalRegionPruner`

Removes all nodes at the final time step that do not intersect with the provided goal region.

### `SemanticFinalStatePruner`

Removes all nodes at the final time step that are not annotated with a semantic final state.
If the semantic state comes from a specification, these are the nodes that do not satisfy the specification.

### `CenterToRearShifter`

We compute the reachable set using the center of the ego vehicle as the reference point.
This post-processor shifts the reachable set so that the center of the rear axle is the new reference point.

> **Note:** This only works properly if the reachable set is represented in a curvilinear coordinate system.

## Meta Post-Processors

### `Sequential`

Applies a list of post-processors in sequence.
The output of the first post-processor is the input of the second one, and so on.
