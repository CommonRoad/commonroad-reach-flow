#pragma once

#include "cr_reach_flow/layers/propagation/propagatable.hpp"
#include "cr_reach_flow/sets/base_set.hpp"

#include <vector>

namespace reach_flow::nodes {
class SemanticReachNode {
  private:
    reach_flow::sets::BaseSet set;

    std::vector<size_t> parent_ids;

  public:
    explicit SemanticReachNode(reach_flow::sets::BaseSet set, std::vector<size_t> parent_ids = {});

    [[nodiscard]] inline reach_flow::sets::BaseSet &get_set() { return set; }

    [[nodiscard]] inline std::vector<size_t> &get_parent_ids() { return parent_ids; }
};
static_assert(reach_flow::layers::propagation::Propagatable<SemanticReachNode>,
              "SemanticReachNode must be Propagatable");
} // namespace reach_flow::nodes
