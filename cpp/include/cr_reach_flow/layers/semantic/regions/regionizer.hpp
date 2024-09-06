#pragma once

#include "cr_reach_flow/layers/semantic/regions/region.hpp"

#include <commonroad_cpp/geometry/types.h>
#include <commonroad_cpp/world.h>
#include <geometry/curvilinear_coordinate_system.h>

namespace reach_flow::layers::semantic::regions {
class Regionizer {
  private:
    const std::vector<Region> regions;

  public:
    Regionizer(const std::shared_ptr<World> &world,
               const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs);

    static std::vector<Region> initialize(const std::shared_ptr<World> &world,
                                          const std::shared_ptr<geometry::CurvilinearCoordinateSystem> &ego_ccs);

    const std::vector<Region> &get_regions() const { return regions; }
};
} // namespace reach_flow::layers::semantic::regions
