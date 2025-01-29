import cr_reach_flow.cr_reach_flow_core as core

ReachGraph = (
    core.reach_graph.DynamicReachGraph | core.reach_graph.SemanticReachGraph | core.reach_graph.CollisionReachGraph
)
ReachNode = core.nodes.DynamicReachNode | core.nodes.SemanticReachNode | core.nodes.CollisionReachNode
ReachNodeCost = (
    core.driving_corridor.cost_functions.DynamicReachNodeCost
    | core.driving_corridor.cost_functions.SemanticReachNodeCost
    | core.driving_corridor.cost_functions.CollisionReachNodeCost
)
DrivabilityCost = (
    core.driving_corridor.cost_functions.DynamicDrivabilityCost
    | core.driving_corridor.cost_functions.SemanticDrivabilityCost
    | core.driving_corridor.cost_functions.CollisionDrivabilityCost
)
DrivingCorridor = (
    core.driving_corridor.DynamicDrivingCorridor
    | core.driving_corridor.SemanticDrivingCorridor
    | core.driving_corridor.CollisionDrivingCorridor
)
