#pragma once

#include "connected_base_sets.hpp"

#include "cr_reach_flow/driving_corridor/connected_component_extractor.hpp"
#include "cr_reach_flow/nodes/collision_reach_node.hpp"
#include "cr_reach_flow/nodes/semantic_reach_node.hpp"

#include <gtest/gtest.h>

class ConnectedComponentExtractorTest : public testing::Test {
  protected:
    ConnectedComponentExtractorTest();

    const ConnectedBaseSets base_sets;

    const std::vector<std::shared_ptr<reach_flow::nodes::SemanticReachNode>> group_reach_nodes;
    const std::vector<std::shared_ptr<reach_flow::nodes::CollisionReachNode>> no_group_reach_nodes;
};
