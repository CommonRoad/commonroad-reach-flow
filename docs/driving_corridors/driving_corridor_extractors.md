# Driving Corridor Extractors

A driving corridor extractor derives driving corridors from a given component graph.
The extractor accepts a [cost function](./cost_functions.md) and prioritizes the corridors with the lowest cost.

In addition to the standard `DrivingCorridorExtractor`, we provide a `FilteringDrivingCorridorExtractor`.
This extractor records which corridors it already returned between calls to `extract()` and only returns those corridors that have not been returned before.
This is useful when we incrementally compute the component graph and want to provide corridors based on intermediate computation results.

> **Note:** The filtering in the `FilteringDrivingCorridorExtractor` only works properly if it is always called with component graphs derived from the same reachability graph.
