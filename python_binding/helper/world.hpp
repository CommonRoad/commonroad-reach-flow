#pragma once

#include <commonroad_cpp/interfaces/commonroad/input_utils.h>

#include <commonroad_cpp/world.h>

namespace pybind_helper {
std::shared_ptr<World> open_world(const std::string &scenario_path, double dt);
}
