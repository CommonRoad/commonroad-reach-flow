#pragma once

#include <string>

/**
 * Collection of utility functions for test case execution.
 */
namespace TestUtilityFunction {

/**
 * Searches for path to directory where scenarios are located.
 *
 * @return Path.
 */
std::string getScenarioDirectory();

} // namespace TestUtilityFunction
