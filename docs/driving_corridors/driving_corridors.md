# Driving Corridors

Driving corridors are temporal sequences of connected components, i.e., subsets of the reachable set that are connected in the position domain.
Intuitively, each corridor corresponds to one particular high-level maneuver.
Restricting motion planning to a corridor instead of the whole reachable set allows the planner to focus on realizing a conciously chosen maneuver.
This is particularly important for optimization-based planners, as it convexifies their search space.

To extract driving corridors, we first need to convert our reachability graph (`ReachGraph`) into a component graph (`ComponentGraph`).
The component graph collapses all nodes of the reachability graph belonging to the same connected component into a single node.
Then, every path through the component graph that starts at the initial time step and ends at the final time step corresponds to a driving corridor.
To this end, we create a [`DrivingCorridorExtractor`](./driving_corridor_extractors.md) and pass the component graph to its `extract()` method.
We need to provide the extractor with a [cost function](./cost_functions.md) that it uses to determine the best corridors.
Note that `extract()` optionally accepts a maximum number of corridors to extract.
