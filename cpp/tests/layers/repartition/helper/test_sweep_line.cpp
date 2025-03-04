#include "test_sweep_line.hpp"

#include "cr_reach_flow/sets/rectangle.hpp"

#include <gmock/gmock.h>

#include <algorithm>

using reach_flow::sets::Rectangle;
using testing::ElementsAre;
using testing::Pointee;
using testing::UnorderedElementsAre;
using namespace reach_flow::layers::repartition::helper;

EventTest::EventTest()
    : events({Event{EventType::EXIT, 5, 5, 10}, Event{EventType::EXIT, 3, 2, 10}, Event{EventType::EXIT, 10, 2, 10},
              Event{EventType::ENTER, 10, 3, 10}, Event{EventType::ENTER, 10, 2, 10}}) {}

TEST_F(EventTest, Ordering) {
    std::ranges::sort(events);
    EXPECT_THAT(events, ElementsAre(Event{EventType::EXIT, 3, 2, 10}, Event{EventType::EXIT, 5, 5, 10},
                                    Event{EventType::ENTER, 10, 2, 10}, Event{EventType::ENTER, 10, 3, 10},
                                    Event{EventType::EXIT, 10, 2, 10}));
}

TEST_F(SweepLineTest, RepartitionRectangles) {
    std::vector<Rectangle> rectangles{{1, 1, 3, 3}, {2, 2, 4, 4}};

    auto repartitioned = SweepLine::repartition_rectangles(rectangles);
    EXPECT_THAT(repartitioned,
                UnorderedElementsAre(Rectangle{1, 1, 2, 3}, Rectangle{2, 1, 3, 4}, Rectangle{3, 2, 4, 4}));
}

TEST_F(SweepLineTest, VerticalSegmentsFromRectangles1) {
    std::vector<Rectangle> rectangles{{1, 1, 3, 3}, {2, 2, 4, 4}};

    auto vertical_segments = sweep_line.obtain_vertical_segments_from_rectangles(rectangles);
    EXPECT_THAT(vertical_segments, UnorderedElementsAre(Line{1, 1, 3}, Line{2, 3, 4}, Line{3, 1, 2}, Line{4, 2, 4}));
}

TEST_F(SweepLineTest, VerticalSegmentsFromRectangles2) {
    std::vector<Rectangle> rectangles{{4, 0, 8, 4}, {4, 6, 8, 10}, {1, 3, 5, 7}, {7, 3, 11, 7}};

    auto vertical_segments = sweep_line.obtain_vertical_segments_from_rectangles(rectangles);
    EXPECT_THAT(vertical_segments, UnorderedElementsAre(Line{1, 3, 7}, Line{4, 0, 3}, Line{4, 7, 10}, Line{5, 4, 6},
                                                        Line{7, 4, 6}, Line{8, 0, 3}, Line{8, 7, 10}, Line{11, 3, 7}));
}

TEST_F(SweepLineTest, RectanglesFromVerticalSegments) {
    std::vector<Line> vertical_segments{{1, 3, 7}, {4, 0, 3}, {4, 7, 10}, {5, 4, 6},
                                        {7, 4, 6}, {8, 0, 3}, {8, 7, 10}, {11, 3, 7}};

    auto rectangles = sweep_line.create_rectangles_from_vertical_segments(vertical_segments);
    EXPECT_THAT(rectangles,
                UnorderedElementsAre(Rectangle{1, 3, 4, 7}, Rectangle{4, 0, 5, 10}, Rectangle{5, 6, 7, 10},
                                     Rectangle{5, 0, 7, 4}, Rectangle{7, 0, 8, 10}, Rectangle{8, 3, 11, 7}));
}

TEST_F(SweepLineTest, RectanglesFromVerticalSegmentsMerging) {
    std::vector<Line> vertical_segments{{0, 0, 1}, {1, 0, 1}, {1, 0, 1}, {2, 0, 1}, {2, 0, 1}, {4, 0, 1}};

    auto rectangles = sweep_line.create_rectangles_from_vertical_segments(vertical_segments);
    EXPECT_THAT(rectangles, UnorderedElementsAre(Rectangle{0, 0, 4, 1}));
}

TEST_F(SweepLineTest, RectanglesFromVerticalSegmentsNoMergeDisconnected) {
    std::vector<Line> vertical_segments{{0, 0, 1}, {1, 0, 1}, {2, 0, 1}, {3, 0, 1}};

    auto rectangles = sweep_line.create_rectangles_from_vertical_segments(vertical_segments);
    EXPECT_THAT(rectangles, UnorderedElementsAre(Rectangle{0, 0, 1, 1}, Rectangle{2, 0, 3, 1}));
}
