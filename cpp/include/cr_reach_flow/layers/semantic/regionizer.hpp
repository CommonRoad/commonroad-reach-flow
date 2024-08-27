#pragma once

#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::layers::semantic {
class Regionizer {
  public:
    void initialize(const std::shared_ptr<World> &lanelet_polygon,
                    const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs);
};
} // namespace reach_flow::layers::semantic
