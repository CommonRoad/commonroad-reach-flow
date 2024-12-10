import cr_reach_flow.cr_reach_flow_core as core

ReachGraph = (
    core.reach_graph.DynamicReachGraph | core.reach_graph.SemanticReachGraph | core.reach_graph.CollisionReachGraph
)
ReachNode = core.nodes.DynamicReachNode | core.nodes.SemanticReachNode | core.nodes.CollisionReachNode
