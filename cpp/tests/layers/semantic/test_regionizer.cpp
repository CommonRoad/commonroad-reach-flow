#include "test_regionizer.hpp"

using namespace reach_flow::layers::semantic;

RegionizerTest::RegionizerTest() {}

TEST_F(RegionizerTest, Init) {
    Regionizer regionizer{};
    regionizer.initialize(test_envs.world_two, test_envs.ccs_two);
}
