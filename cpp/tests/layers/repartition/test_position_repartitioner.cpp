#include "test_position_repartitioner.hpp"

#include "cr_reach_flow/sets/polygon.hpp"

#include <gmock/gmock.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <ranges>

using reach_flow::sets::BaseSet;
using reach_flow::sets::Polygon;
using reach_flow::sets::Rectangle;
using testing::HasSubstr;
using testing::UnorderedElementsAre;
using testing::UnorderedElementsAreArray;

void PositionRepartitionerTest::SetUp() {
    // Redirect logging output to a string stream
    // See https://stackoverflow.com/a/66490155
    auto ostream_logger = spdlog::get("gtest_logger");
    if (!ostream_logger) {
        auto ostream_sink = std::make_shared<spdlog::sinks::ostream_sink_st>(logger_oss);
        ostream_logger = std::make_shared<spdlog::logger>("gtest_logger", ostream_sink);
        ostream_logger->set_level(spdlog::level::trace);
    }
    spdlog::set_default_logger(ostream_logger);

    base_sets = {{Polygon{4, 10, 8, 20}, Polygon{0, -20, 4, -10}},
                 {Polygon{4, 20, 8, 30}, Polygon{6, -30, 10, -20}},
                 {Polygon{1, 17, 5, 27}, Polygon{3, -13, 7, -3}},
                 {Polygon{7, 17, 11, 27}, Polygon{3, -13, 7, -3}}};
    original_rectangles = {{4, 0, 8, 4}, {4, 6, 8, 10}, {1, 3, 5, 7}, {7, 3, 11, 7}};
    repartitioned_rectangles = {{1, 3, 4, 7}, {4, 0, 5, 10}, {5, 6, 7, 10}, {5, 0, 7, 4}, {7, 0, 8, 10}, {8, 3, 11, 7}};

    base_sets_simple = {{Polygon{0, 10, 1, 20}, Polygon{0, -20, 2, -10}},
                        {Polygon{1, 20, 2, 30}, Polygon{0, -30, 2, -20}}};
    original_rectangles_simple = {{0, 0, 1, 2}, {1, 0, 2, 2}};
    repartitioned_rectangles_simple = {{0, 0, 2, 2}};
    reach_flow::nodes::SemanticReachNode node0{base_sets_simple[0], {0, 1}};
    reach_flow::nodes::SemanticReachNode node1{base_sets_simple[1], {3}};
    nodes_simple = {node0, node1};
}

TEST_F(PositionRepartitionerTest, RepartitionDiscretizes) {
    std::vector<Rectangle> rectangles{{0, 0, 0.9, 1}, {1, 0, 2, 1}, {0, 5, 0.7, 6}, {1, 5, 2, 6}};
    auto repartitioned = repartitioner_base.create_repartitioned_rectangles(rectangles);
    EXPECT_THAT(repartitioned,
                UnorderedElementsAre(Rectangle{0, 0, 2, 1}, Rectangle{0, 5, 0.8, 6}, Rectangle{1, 5, 2, 6}));
}

TEST_F(PositionRepartitionerTest, RepartitionEliminatesOverlap) {
    std::vector<Rectangle> rectangles{{0, 0, 2, 2}, {1, 1, 3, 3}};
    auto repartitioned = repartitioner_base.create_repartitioned_rectangles(rectangles);
    EXPECT_THAT(repartitioned,
                UnorderedElementsAre(Rectangle{0, 0, 1, 2}, Rectangle{1, 0, 2, 3}, Rectangle{2, 1, 3, 3}));
}

TEST_F(PositionRepartitionerTest, Repartition) {
    auto repartitioned = repartitioner_base.create_repartitioned_rectangles(original_rectangles);
    EXPECT_THAT(repartitioned, UnorderedElementsAreArray(repartitioned_rectangles));
}

TEST_F(PositionRepartitionerTest, CreateBaseSetsParents) {
    base_sets = {{Polygon{4, 10, 8, 20}, Polygon{0, -20, 4, -10}},
                 {Polygon{4, 20, 8, 30}, Polygon{6, -30, 10, -20}},
                 {Polygon{1, 17, 5, 27}, Polygon{3, -13, 7, -3}},
                 {Polygon{7, 17, 11, 27}, Polygon{3, -13, 7, -3}}};
    original_rectangles = {{4, 0, 8, 4}, {4, 6, 8, 10}, {1, 3, 5, 7}, {7, 3, 11, 7}};
    repartitioned_rectangles = {{1, 3, 4, 7}, {4, 0, 5, 10}, {5, 6, 7, 10}, {5, 0, 7, 4}, {7, 0, 8, 10}, {8, 3, 11, 7}};
    auto position_rectangles =
        base_sets | std::views::transform([](const auto &base_set) { return base_set.position_rectangle(); });
    ASSERT_THAT(original_rectangles, UnorderedElementsAreArray(position_rectangles.begin(), position_rectangles.end()));

    auto base_sets_with_parents = repartitioner_base.create_base_sets_with_parents(repartitioned_rectangles, base_sets);
    EXPECT_EQ(base_sets_with_parents.size(), repartitioned_rectangles.size());
    auto _rect_parents = base_sets_with_parents | std::views::transform([](const auto &pair) {
                             return std::make_tuple(std::get<0>(pair).position_rectangle(), std::get<1>(pair));
                         });
    using ParentVec = std::vector<size_t>;
    std::vector<std::tuple<Rectangle, ParentVec>> rect_parents{_rect_parents.begin(), _rect_parents.end()};
    EXPECT_THAT(rect_parents, UnorderedElementsAre(std::make_tuple(Rectangle{1, 3, 4, 7}, ParentVec{0, 1, 2}),
                                                   std::make_tuple(Rectangle{4, 0, 5, 10}, ParentVec{0, 1, 2}),
                                                   std::make_tuple(Rectangle{5, 6, 7, 10}, ParentVec{1, 2, 3}),
                                                   std::make_tuple(Rectangle{5, 0, 7, 4}, ParentVec{0, 2, 3}),
                                                   std::make_tuple(Rectangle{7, 0, 8, 10}, ParentVec{0, 1, 3}),
                                                   std::make_tuple(Rectangle{8, 3, 11, 7}, ParentVec{0, 1, 3})));
}

TEST_F(PositionRepartitionerTest, CreateBaseSetsVelocity) {
    auto base_sets_with_parents =
        repartitioner_base.create_base_sets_with_parents(repartitioned_rectangles_simple, base_sets_simple);
    ASSERT_EQ(base_sets_with_parents.size(), 1);
    auto [base_set, parents] = base_sets_with_parents[0];
    EXPECT_EQ(base_set.position_rectangle(), (Rectangle{0, 0, 2, 2}));
    EXPECT_EQ(base_set.lon_polygon().bounding_box(), (Rectangle{0, 10, 2, 30}));
    EXPECT_EQ(base_set.lat_polygon().bounding_box(), (Rectangle{0, -30, 2, -10}));
    EXPECT_THAT(parents, UnorderedElementsAre(0, 1));
}

TEST_F(PositionRepartitionerTest, Process) {
    auto processed = repartitioner.process(0, nodes_simple[0]);
    ASSERT_EQ(processed.size(), 1);
    auto &node = processed[0];
    EXPECT_EQ(node.get_set().position_rectangle(), (Rectangle{0, 0, 1, 2}));
    EXPECT_THAT(node.get_parent_ids(), UnorderedElementsAre(0, 1));

    // Expect that a warning was logged
    auto logged = logger_oss.str();
    EXPECT_THAT(logged, HasSubstr("warning"));
    EXPECT_THAT(logged, HasSubstr("PositionRepartitioner::process()"));
    EXPECT_THAT(logged, HasSubstr("has no effect"));
}

TEST_F(PositionRepartitionerTest, ProcessAll) {
    // Time step does not matter for repartitioning
    auto processed = repartitioner.process_all(0, nodes_simple);
    ASSERT_EQ(processed.size(), 1);
    auto &node = processed[0];
    EXPECT_EQ(node.get_set().position_rectangle(), (Rectangle{0, 0, 2, 2}));
    EXPECT_THAT(node.get_parent_ids(), UnorderedElementsAre(0, 1, 3));
}
