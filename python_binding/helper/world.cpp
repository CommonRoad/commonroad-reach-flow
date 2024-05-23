#include "world.hpp"

std::shared_ptr<World> pybind_helper::open_world(const std::string &scenario_path, double dt) {
    // Create environment model
    const auto &[obstacles, roadNetwork, scenario_dt] = InputUtils::getDataFromCommonRoad(scenario_path);
    // TODO: Resample world instead of imposing this restriction
    if (dt != scenario_dt) {
        throw std::invalid_argument("The given time step does not match the time step of the scenario.");
    }
    // World always starts at time 0, and we don't have any ego vehicles in the world
    return std::make_shared<World>("reachFlowWorld", 0, roadNetwork, std::vector<std::shared_ptr<Obstacle>>{},
                                   obstacles, dt);
}
