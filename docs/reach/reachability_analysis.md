# Reachability Analysis

The goal of reachability analysis is to determine the set of states that the ego vehicle can reach in the given scenario.
Several types of constraints limit which states can be reached.

- Vehicle dynamics: Physical constraints of the vehicle, such as maximum acceleration, limit the reachable set.
- Collisions: The ego vehicle should not collide with other vehicles or the road boundary.
- Traffic rules: Traffic rules, such as keeping a safe distance to other vehicles, make some states unreachable.

In this package, we represent the reachable set at each time step as the union of several [`ReachNode`](./reach_nodes.md)s.
The whole reachable set is represented by the reachability graph (`ReachGraph`), in which each node is a `ReachNode` and an edge indicates that one node can reach another.
To compute the reachability graph, we use the `ReachabilityAnalysis` class.
It consists of:

- A `ReachExecutor` that knows *how* to compute the reachable set and consists of
    - An [`Initializer`](./initializers.md) to determine the initial reachable set from the initial state of the ego vehicle.
    - A [`Layer`](./layers.md) that determines how to propagate the reachable set from one time step to the next.
    - An optional [`PostProcessor`](./post_processors.md) that is applied to the finished reachability graph.
- A [`Frontier`](./frontiers.md) that decides *when* to compute which part of the reachable set.

The flexibility of the `ReachExecutor` may be overwhelming for beginners and not all combinations work well together.
We thus offer pre-made `ReachSuite`s that provide combinations of `Initializer`, `Layer`, and `PostProcessor` for specific use cases.

After creating a `ReachabilityAnalysis` object, it still needs to be initialized by calling `initialize()` with the initial state of the ego vehicle.
Then, we can call `run_to_next_goal()`to start computing the reachable set.
The function will run until a new `ReachNode` for the final time step is added to the graph.
Depending on the `Frontier` used (see [here](./frontiers.md) for details), this does not necessarily mean that the full reachability graph is already computed.
To this end, we inspect the return value of `run_to_next_goal()`:
`True` means that it is necessary to continue computing the graph, while `False` means that the computation is finished.
To continue computing the graph, just call `run_to_next_goal()` again.
To obtain the `ReachGraph` and apply post-processing, call `get_post_processed_reach_graph()`.
