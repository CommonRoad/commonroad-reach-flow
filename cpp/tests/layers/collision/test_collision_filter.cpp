#include "test_collision_filter.hpp"

#include "cr_reach_flow/collision_checker/collision_checker_factory.hpp"

#include <gmock/gmock.h>

using reach_flow::collision_checker::CollisionCheckerFactory;
using reach_flow::nodes::SemanticReachNode;
using reach_flow::sets::BaseSet;
using reach_flow::sets::Rectangle;
using testing::Each;
using testing::UnorderedElementsAre;
using testing::UnorderedPointwise;

CollisionFilterTest::CollisionFilterTest() {
    constexpr auto static_low{static_obstacle_center - obstacle_radius};
    constexpr auto static_high{static_obstacle_center + obstacle_radius};
    auto static_obstacle = CollisionCheckerFactory::Polyline{
        {static_low, static_low}, {static_high, static_low}, {static_high, static_high}, {static_low, static_high}};

    constexpr auto dynamic_low{dynamic_obstacle_center - obstacle_radius};
    constexpr auto dynamic_high{dynamic_obstacle_center + obstacle_radius};
    auto dynamic_obstacle = CollisionCheckerFactory::Polyline{{dynamic_low, dynamic_low},
                                                              {dynamic_high, dynamic_low},
                                                              {dynamic_high, dynamic_high},
                                                              {dynamic_low, dynamic_high}};

    auto collision_checker = CollisionCheckerFactory{0, 1}.create_cartesian_collision_checker(
        {static_obstacle}, {{dynamic_obstacle_time_step, {dynamic_obstacle}}});

    collision_filter_base =
        std::make_unique<reach_flow::layers::collision::CollisionFilterBase>(collision_checker, terminal_radius, 1);
    collision_filter =
        std::make_unique<reach_flow::layers::collision::CollisionFilter<reach_flow::nodes::SemanticReachNode>>(
            collision_checker, terminal_radius, 1);

    base_set_static =
        BaseSet{{base_set_static_center - obstacle_radius, 10, base_set_static_center + obstacle_radius, 20},
                {base_set_static_center - obstacle_radius, -20, base_set_static_center + obstacle_radius, -10}};
    filtered_static = {
        BaseSet{{base_set_static_center - obstacle_radius, 10, base_set_static_center + obstacle_radius, 20},
                {base_set_static_center - obstacle_radius, -20, base_set_static_center, -10}},
        BaseSet{{base_set_static_center - obstacle_radius, 10, base_set_static_center, 20},
                {base_set_static_center, -20, base_set_static_center + obstacle_radius, -10}}};

    base_set_dynamic =
        BaseSet{{base_set_dynamic_center - obstacle_radius, 10, base_set_dynamic_center + obstacle_radius, 20},
                {base_set_dynamic_center - obstacle_radius, -20, base_set_dynamic_center + obstacle_radius, -10}};
    filtered_dynamic = {
        BaseSet{{base_set_dynamic_center - obstacle_radius, 10, base_set_dynamic_center + obstacle_radius, 20},
                {base_set_dynamic_center - obstacle_radius, -20, base_set_dynamic_center, -10}},
        BaseSet{{base_set_dynamic_center - obstacle_radius, 10, base_set_dynamic_center, 20},
                {base_set_dynamic_center, -20, base_set_dynamic_center + obstacle_radius, -10}}};
    nodes = {SemanticReachNode{base_set_static, {0, 1}}, SemanticReachNode{base_set_dynamic, {3}}};
}

MATCHER(EqBoundingBox, "") {
    auto base_set1 = std::get<0>(arg);
    auto base_set2 = std::get<1>(arg);
    return base_set1.position_rectangle() == base_set2.position_rectangle() &&
           base_set1.lon_polygon().bounding_box() == base_set2.lon_polygon().bounding_box() &&
           base_set1.lat_polygon().bounding_box() == base_set2.lat_polygon().bounding_box();
}

TEST_F(CollisionFilterTest, CreateCollisionFreeRectangles) {
    auto collision_free_static =
        collision_filter_base->filterCollidingStates(dynamic_obstacle_time_step, base_set_static);
    EXPECT_THAT(collision_free_static, UnorderedPointwise(EqBoundingBox(), filtered_static));

    collision_free_static =
        collision_filter_base->filterCollidingStates(dynamic_obstacle_time_step + 1, base_set_static);
    EXPECT_THAT(collision_free_static, UnorderedPointwise(EqBoundingBox(), filtered_static));

    auto collision_free_dynamic =
        collision_filter_base->filterCollidingStates(dynamic_obstacle_time_step, base_set_dynamic);
    EXPECT_THAT(collision_free_dynamic, UnorderedPointwise(EqBoundingBox(), filtered_dynamic));

    collision_free_dynamic =
        collision_filter_base->filterCollidingStates(dynamic_obstacle_time_step + 1, base_set_dynamic);
    EXPECT_THAT(collision_free_dynamic, UnorderedPointwise(EqBoundingBox(), {base_set_dynamic}));
}

TEST_F(CollisionFilterTest, Process) {
    auto collision_free = collision_filter->process(dynamic_obstacle_time_step, nodes[0], false);

    // Sets are collision free
    auto sets = collision_free | std::views::transform([](auto &node) { return node.get_set(); });
    EXPECT_THAT((std::vector<BaseSet>{sets.begin(), sets.end()}), UnorderedPointwise(EqBoundingBox(), filtered_static));

    // Parents are unchanged
    auto parents = collision_free | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    EXPECT_THAT((std::vector<std::unordered_set<size_t>>{parents.begin(), parents.end()}),
                Each(UnorderedElementsAre(0, 1)));
}

TEST_F(CollisionFilterTest, Initialize) {
    auto collision_free = collision_filter->process(dynamic_obstacle_time_step, nodes[0], true);

    // Sets are collision free
    auto sets = collision_free | std::views::transform([](auto &node) { return node.get_set(); });
    EXPECT_THAT((std::vector<BaseSet>{sets.begin(), sets.end()}), UnorderedPointwise(EqBoundingBox(), filtered_static));

    // Parents are unchanged
    auto parents = collision_free | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    EXPECT_THAT((std::vector<std::unordered_set<size_t>>{parents.begin(), parents.end()}),
                Each(UnorderedElementsAre(0, 1)));
}

TEST_F(CollisionFilterTest, ProcessAll) {
    auto collision_free = collision_filter->process_all(dynamic_obstacle_time_step, nodes, false);

    // Both nodes were processed
    EXPECT_EQ(collision_free.size(), 4);

    // Each node was split into 2 new nodes
    auto parents = collision_free | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    std::unordered_set<size_t> parents1{0, 1};
    std::unordered_set<size_t> parents2{3};
    EXPECT_THAT((std::vector<std::unordered_set<size_t>>{parents.begin(), parents.end()}),
                UnorderedElementsAre(parents1, parents1, parents2, parents2));
}

TEST_F(CollisionFilterTest, InitializeAll) {
    auto collision_free = collision_filter->process_all(dynamic_obstacle_time_step, nodes, true);

    // Both nodes were processed
    EXPECT_EQ(collision_free.size(), 4);

    // Each node was split into 2 new nodes
    auto parents = collision_free | std::views::transform([](auto &node) { return node.get_parent_ids(); });
    std::unordered_set<size_t> parents1{0, 1};
    std::unordered_set<size_t> parents2{3};
    EXPECT_THAT((std::vector<std::unordered_set<size_t>>{parents.begin(), parents.end()}),
                UnorderedElementsAre(parents1, parents1, parents2, parents2));
}
