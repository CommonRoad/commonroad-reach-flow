#include "test_regionizer.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::layers::semantic;
using testing::UnorderedElementsAreArray;

RegionizerTest::RegionizerTest() {}

TEST_F(RegionizerTest, Init) {
    Regionizer regionizer{};
    auto regions = regionizer.initialize(test_envs.world_two, test_envs.ccs_two);
    auto lanelet_ids_ = std::views::keys(regions);
    std::vector<std::set<size_t>> lanelet_ids{lanelet_ids_.begin(), lanelet_ids_.end()};
    EXPECT_THAT(lanelet_ids, UnorderedElementsAreArray({
                                 std::set<size_t>{test_envs.two_id_lb},
                                 {test_envs.two_id_lt},
                                 {test_envs.two_id_rb},
                                 {test_envs.two_id_rt},
                                 {test_envs.two_id_lb, test_envs.two_id_lt},
                                 {test_envs.two_id_lb, test_envs.two_id_rb},
                                 {test_envs.two_id_rt, test_envs.two_id_lt},
                                 {test_envs.two_id_rt, test_envs.two_id_rb},
                                 {test_envs.two_id_lb, test_envs.two_id_lt, test_envs.two_id_rb, test_envs.two_id_rt},
                             }));
}
