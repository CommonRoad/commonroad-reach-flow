#include "test_regionizer.hpp"

#include <gmock/gmock.h>

#include <ranges>

using namespace reach_flow::layers::semantic::regions;
using reach_flow::sets::BaseSet;
using reach_flow::sets::Rectangle;
using testing::Eq;
using testing::UnorderedElementsAreArray;
using testing::UnorderedPointwise;

RegionizerTest::RegionizerTest() {}

TEST_F(RegionizerTest, Init) {
    Regionizer regionizer{test_envs.world_two, test_envs.ccs_two, 0.8, 0.01, {}};
    auto regions = regionizer.get_regions();
    auto lanelet_ids_ = regions | std::views::transform([](const auto &region) { return region->get_lanelet_ids(); });
    std::vector<std::unordered_set<size_t>> lanelet_ids{lanelet_ids_.begin(), lanelet_ids_.end()};
    EXPECT_THAT(lanelet_ids, UnorderedElementsAreArray({
                                 std::unordered_set<size_t>{TestEnvironments::two_id_lb},
                                 {TestEnvironments::two_id_lt},
                                 {TestEnvironments::two_id_rb},
                                 {TestEnvironments::two_id_rt},
                                 {TestEnvironments::two_id_lb, TestEnvironments::two_id_lt},
                                 {TestEnvironments::two_id_lb, TestEnvironments::two_id_rb},
                                 {TestEnvironments::two_id_rt, TestEnvironments::two_id_lt},
                                 {TestEnvironments::two_id_rt, TestEnvironments::two_id_rb},
                                 {TestEnvironments::two_id_lb, TestEnvironments::two_id_lt, TestEnvironments::two_id_rb,
                                  TestEnvironments::two_id_rt},
                             }));
}

TEST_F(RegionizerTest, InitRoute) {
    Regionizer regionizer{test_envs.world_two, test_envs.ccs_two, 0.8, 0.01, {TestEnvironments::two_id_lb}};
    auto regions = regionizer.get_regions();
    auto lanelet_ids_ = regions | std::views::transform([](const auto &region) { return region->get_lanelet_ids(); });
    std::vector<std::unordered_set<size_t>> lanelet_ids{lanelet_ids_.begin(), lanelet_ids_.end()};
    EXPECT_THAT(lanelet_ids, UnorderedElementsAreArray({
                                 std::unordered_set<size_t>{TestEnvironments::two_id_lb},
                                 {TestEnvironments::two_id_lt},
                                 {TestEnvironments::two_id_lb, TestEnvironments::two_id_lt},
                             }));
}

MATCHER_P(AlmostEqRectangleAndEqSet, eps, "") {
    const auto &rect1 = std::get<0>(arg).first;
    const auto &set1 = std::get<0>(arg).second;
    const auto &rect2 = std::get<1>(arg).first;
    const auto &set2 = std::get<1>(arg).second;

    return std::abs(rect1.x_min - rect2.x_min) <= eps && std::abs(rect1.y_min - rect2.y_min) <= eps &&
           std::abs(rect1.x_max - rect2.x_max) <= eps && std::abs(rect1.y_max - rect2.y_max) <= eps && set1 == set2;
}

TEST_F(RegionizerTest, Regionize) {
    BaseSet base_set{{15, 0, 25, 1}, {0, 0, 4, 1}};
    auto regionized = regionizer.regionize(base_set);
    auto position_rectangles_ =
        regionized | std::views::transform([](const auto &pair) {
            return std::make_pair(pair.first.position_rectangle(), pair.second->get_lanelet_ids());
        });
    std::vector<std::pair<Rectangle, std::unordered_set<size_t>>> position_rectangles{position_rectangles_.begin(),
                                                                                      position_rectangles_.end()};
    EXPECT_THAT(position_rectangles,
                UnorderedPointwise(
                    AlmostEqRectangleAndEqSet(0.001),
                    std::vector{
                        std::pair{Rectangle{19, 1, 21, 3},
                                  std::unordered_set<size_t>{TestEnvironments::two_id_lb, TestEnvironments::two_id_lt,
                                                             TestEnvironments::two_id_rb, TestEnvironments::two_id_rt}},
                        {{15, 1, 19, 3}, {TestEnvironments::two_id_lb, TestEnvironments::two_id_lt}},
                        {{19, 0, 21, 1}, {TestEnvironments::two_id_lb, TestEnvironments::two_id_rb}},
                        {{19, 3, 21, 4}, {TestEnvironments::two_id_rt, TestEnvironments::two_id_lt}},
                        {{21, 1, 25, 3}, {TestEnvironments::two_id_rt, TestEnvironments::two_id_rb}},
                        {{15, 0, 19, 1}, {TestEnvironments::two_id_lb}},
                        {{15, 3, 19, 4}, {TestEnvironments::two_id_lt}},
                        {{21, 0, 25, 1}, {TestEnvironments::two_id_rb}},
                        {{21, 3, 25, 4}, {TestEnvironments::two_id_rt}},
                    }));
}
