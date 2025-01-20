import cr_reach_flow.cr_reach_flow_core as core

ReachGraph = (
    core.reach_graph.DynamicReachGraph | core.reach_graph.SemanticReachGraph | core.reach_graph.CollisionReachGraph
)
ReachNode = core.nodes.DynamicReachNode | core.nodes.SemanticReachNode | core.nodes.CollisionReachNode
ReachNodeUtility = (
    core.driving_corridor.utility_heuristic.DynamicReachNodeUtility
    | core.driving_corridor.utility_heuristic.SemanticReachNodeUtility
    | core.driving_corridor.utility_heuristic.CollisionReachNodeUtility
)
DrivabilityUtility = (
    core.driving_corridor.utility_heuristic.DynamicDrivabilityUtility
    | core.driving_corridor.utility_heuristic.SemanticDrivabilityUtility
    | core.driving_corridor.utility_heuristic.CollisionDrivabilityUtility
)
DrivingCorridor = (
    core.driving_corridor.DynamicDrivingCorridor
    | core.driving_corridor.SemanticDrivingCorridor
    | core.driving_corridor.CollisionDrivingCorridor
)
