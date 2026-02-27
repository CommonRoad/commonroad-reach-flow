#include "utility_functions.hpp"
#include <boost/filesystem.hpp>
#include <filesystem>
#include <fstream>

std::string TestUtilityFunction::getScenarioDirectory() {
    auto curDir{std::filesystem::current_path()};
    auto parent{curDir.parent_path()};

    for (const auto &candidate : {curDir, parent, parent.parent_path()}) {
        auto candidateScenarioDir{candidate / "commonroad-reach-flow" / "scenarios"};
        if (std::filesystem::is_directory(candidateScenarioDir)) {
            return candidateScenarioDir.string();
        }
    }

    throw std::runtime_error{"could not find scenario directory"};
}
