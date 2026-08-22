# Layers

Layers determine how the reachable set is propagated from one time step to the next.
We distinguish between basic layers and meta layers that are applied on top of other layers.
The provided layers are listed below.

## Basic Layers

### `PointMassPropagator`

Propagates the reachable set by one time step according to a point-mass model of the vehicle dynamics.
Needs to be configured with the parameters of the point-mass model and the time step size.

### `CollisionFilter`

Removes all states from the reachable set that collide with obstacles according to a given collision checker.

> **Note:** The collision checker has to use the same coordinate system as the reachable set.

### `SemanticSplitter`

Splits the reachable set according to a specification represented as a finite automaton.
States that immediately violate the specification are discarded.
Needs to be configured with the specification automaton and predicate parameters.

> **Note:** This only works properly if the reachable set is represented in a curvilinear coordinate system.

### `PositionRepartitioner`

Repartition the input `ReachNode`s by merging nodes that are aligned in the position domain.
This improves computational efficiency by reducing the number of nodes that need to be considered.

## Meta Layers

### `Sequential`

Runs a list of layers in sequence.
The output of the first layer is the input of the second layer, and so on.

### `Grouped`

Groups nodes according to their annotations (e.g., semantic state) before passing them to the underlying layer.

### `Timed`

Measures the time it takes to run the provided layer.
All computations are forwarded to the underlying layer.
