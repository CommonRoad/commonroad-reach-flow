# Frontiers

Frontiers decide which part of the reachable set is computed when.
They correspond to different search strategies in the reachability graph, if we treat nodes at the final time step as goals.
The provided frontiers are listed below.

## `BreadthFirstFrontier`

Traverses the reachability graph in a breadth-first manner.
Thus, the graph is computed time step by time step.
Once the first goal is found, we are guaranteed to have the full graph.

> **Note:** This is the default frontier.

## `NonAccumulatingBestFirstFrontier`

Needs to be configured with a [cost function](../driving_corridors/cost_functions.md).
Nodes in the frontier are grouped into connected components, i.e., groups of nodes that are connected in the position domain.
When expanding the graph, we always choose to expand all nodes from the connected component with the currently lowest cost.
This is useful for the following search strategies:

- Greedy-best-first search
- Uninformed speedy search
- Informed speedy search

## `AccumulatingBestFirstFrontier`

Like [`NonAccumulatingBestFirstFrontier`](#nonaccumulatingbestfirstfrontier), but additionally accepts an accumulating cost function.
Let us call the accumulating cost function $f$ and the non-accumulating cost function $g$.
Further, let $c$ be a connected component and $P$ denote the set of parents of $c$ in the graph.
We compute the cost of $c$ as $f(c) + g(c) + \min_{p \in P}(f(p))$.
This is useful for the following search strategies:

- Uniform-cost search (Dijkstra's algorithm)
- A* search
