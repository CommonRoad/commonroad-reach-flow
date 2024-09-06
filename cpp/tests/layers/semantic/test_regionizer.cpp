#include "test_regionizer.hpp"

#include <gmock/gmock.h>

using namespace reach_flow::layers::semantic::regions;
using testing::UnorderedElementsAreArray;

RegionizerTest::RegionizerTest() {}

TEST_F(RegionizerTest, Init) {
    Regionizer regionizer{test_envs.world_two, test_envs.ccs_two};
    auto regions = regionizer.get_regions();
    auto lanelet_ids_ = regions | std::views::transform([](const auto &region) { return region.get_lanelet_ids(); });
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
