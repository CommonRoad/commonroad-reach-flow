#include "cr_reach_flow/layers/semantic/regions/region.hpp"

using namespace reach_flow::layers::semantic::regions;

std::vector<reach_flow::sets::Vertex> Region::vertices() const {
    auto vertices = polygon.outer() | std::views::transform([](const auto &vertex) {
                        return reach_flow::sets::Vertex{vertex.x(), vertex.y()};
                    });
    return std::vector<reach_flow::sets::Vertex>{vertices.begin(), vertices.end()};
}
