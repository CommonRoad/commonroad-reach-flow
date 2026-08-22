# Initializers

Initializers are responsible for determining the initial reachable set from the initial state of the ego vehicle.
The provided initializers are listed below.

## `CartesianUncertaintyInitializer`

Creates the initial reachable set by adding fixed uncertainties to all dimensions of the initial state.

## `CurvilinearUncertaintyInitializer`

Like [`CartesianUncertaintyInitializer`](#cartesianuncertaintyinitializer), but converts the initial state to curvilinear coordinates first.
