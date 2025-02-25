#include "cr_reach_flow/layers/repartition/helper/sweep_line.hpp"

#include <algorithm>
#include <ranges>

using namespace reach_flow::layers::repartition::helper;

Event::Event(EventType event_type, double x_pos, double y_low, double y_high)
    : x_pos(x_pos), type(event_type), y_low(y_low), y_high(y_high) {}

std::vector<reach_flow::sets::Rectangle>
SweepLine::repartition_rectangles(const std::vector<sets::Rectangle> &vec_rectangles) {
    SweepLine sweep_line{};

    // Obtain a list of vertical segments representing the contour of the union of the rectangles.
    const auto segments = sweep_line.obtain_vertical_segments_from_rectangles(vec_rectangles);

    // Create repartitioned rectangles from the list of vertical segments using sweep line algorithm.
    return sweep_line.create_rectangles_from_vertical_segments(segments);
}

std::vector<Line>
SweepLine::obtain_vertical_segments_from_rectangles(std::vector<reach_flow::sets::Rectangle> const &vec_rectangles) {
    if (vec_rectangles.empty()) {
        return {};
    }

    // Create a segment tree with min/max y-position of rectangles
    auto y_min_rectangles =
        std::ranges::min(vec_rectangles | std::views::transform([](const auto &rectangle) { return rectangle.y_min; }));
    auto y_max_rectangles =
        std::ranges::max(vec_rectangles | std::views::transform([](const auto &rectangle) { return rectangle.y_max; }));
    tree_counter = CounterSegmentTree(y_min_rectangles, y_max_rectangles);

    // Create sweep line events from rectangles:
    // We enter on the lower x-position and exit on the upper x-position.
    std::vector<Event> events;
    events.reserve(vec_rectangles.size() * 2);
    for (auto const &rectangle : vec_rectangles) {
        events.emplace_back(EventType::ENTER, rectangle.x_min, rectangle.y_min, rectangle.y_max);
        events.emplace_back(EventType::EXIT, rectangle.x_max, rectangle.y_min, rectangle.y_max);
    }

    // Sort the events
    std::sort(events.begin(), events.end());

    // Create vertical segments from events
    return create_vertical_segments_from_events(events);
}

std::vector<Line> SweepLine::create_vertical_segments_from_events(std::vector<Event> const &vec_events) {
    std::vector<Line> vec_segments_vertical;

    // For each event, query the tree to get the nonactive intervals, which is the desired vertical segment.
    for (auto const &event : vec_events) {
        std::vector<Line> vec_segments_from_event;
        if (event.type == EventType::ENTER) {
            vec_segments_from_event = create_vertical_segments_from_event(event);
            tree_counter.activate(event.y_low, event.y_high);
        } else {
            tree_counter.deactivate(event.y_low, event.y_high);
            vec_segments_from_event = create_vertical_segments_from_event(event);
        }
        std::ranges::move(vec_segments_from_event, std::back_inserter(vec_segments_vertical));
    }
    return vec_segments_vertical;
}

std::vector<Line> SweepLine::create_vertical_segments_from_event(Event const &event) {
    auto stack_intervals_y = tree_counter.get_stack_of_non_active_intervals(event.y_low, event.y_high);

    std::vector<Line> vec_segments;
    vec_segments.reserve(stack_intervals_y.size() / 2);
    while (!stack_intervals_y.empty()) {
        auto y_high = stack_intervals_y.top();
        stack_intervals_y.pop();
        auto y_low = stack_intervals_y.top();
        stack_intervals_y.pop();
        vec_segments.emplace_back(event.x_pos, y_low, y_high);
    }
    return vec_segments;
}

std::vector<reach_flow::sets::Rectangle>
SweepLine::create_rectangles_from_vertical_segments(std::vector<Line> const &vec_segments) {
    if (vec_segments.empty()) {
        return {};
    }

    // Create a segment tree with the min/max y-position of the segments
    auto y_min_segments =
        std::ranges::min(vec_segments | std::views::transform([](const auto &segment) { return segment.y_low; }));
    auto y_max_segments =
        std::ranges::max(vec_segments | std::views::transform([](const auto &segment) { return segment.y_high; }));
    SweepLine::tree_toggle = ToggleSegmentTree(y_min_segments, y_max_segments);

    // Create map from x-positions to rectangles whose left edge is at this x-position
    auto map_p_lon_to_vec_rectangles = create_x_pos_to_rectangles_map(vec_segments);

    // Merge rectangles that share the same y-interval over multiple x-positions
    auto vec_rectangles_final = merge_rectangles_with_same_y_position(map_p_lon_to_vec_rectangles);

    return vec_rectangles_final;
}

std::map<double, std::vector<reach_flow::sets::Rectangle>>
SweepLine::create_x_pos_to_rectangles_map(std::vector<Line> const &segments) {
    // Create a map from segment x-position to y-intervals
    std::map<double, std::vector<std::tuple<double, double>>> x_pos_to_y_intervals;
    for (const auto &segment : segments) {
        x_pos_to_y_intervals[segment.x_pos].emplace_back(segment.y_low, segment.y_high);
    }

    // Create rectangles from the map
    std::map<double, std::vector<reach_flow::sets::Rectangle>> x_pos_to_rectangles;
    // Iterate through each two consecutive elements of the map ...
    for (auto it = x_pos_to_y_intervals.cbegin(); std::next(it) != x_pos_to_y_intervals.cend(); ++it) {
        auto x_low = it->first;
        auto x_high = std::next(it)->first;
        const auto &y_intervals = it->second;

        // Toggle the segments in the corresponding y-intervals
        for (auto const &[y_low, y_high] : y_intervals) {
            tree_toggle.toggle(y_low, y_high);
        }

        // Create rectangles from the active intervals
        auto stack_intervals_active = tree_toggle.get_stack_of_active_intervals();
        while (!stack_intervals_active.empty()) {
            auto y_high = stack_intervals_active.top();
            stack_intervals_active.pop();
            auto y_low = stack_intervals_active.top();
            stack_intervals_active.pop();

            x_pos_to_rectangles[x_low].emplace_back(x_low, y_low, x_high, y_high);
        }
    }

    return x_pos_to_rectangles;
}

std::vector<reach_flow::sets::Rectangle> SweepLine::merge_rectangles_with_same_y_position(
    std::map<double, std::vector<reach_flow::sets::Rectangle>> &x_pos_to_rectangles) {

    std::vector<reach_flow::sets::Rectangle> vec_rectangles_merged;

    // Iterate through each two consecutive elements of the map ...
    // If there is a right rectangle with the same lateral coordinates, then do not add to list.
    // Instead, the right rectangle is popped and replaced by the merged one.
    for (auto it = x_pos_to_rectangles.begin(); std::next(it) != x_pos_to_rectangles.end(); ++it) {
        const auto &vec_rectangles_left = it->second;
        auto &vec_rectangles_right = std::next(it)->second;

        for (auto const &rectangle_left : vec_rectangles_left) {
            auto add_to_list = true;

            for (auto const &rectangle_right : vec_rectangles_right) {
                if (rectangles_have_same_y_position(rectangle_left, rectangle_right) &&
                    rectangle_left.x_max >= rectangle_right.x_min) {
                    std::erase(vec_rectangles_right, rectangle_right);

                    vec_rectangles_right.emplace_back(rectangle_left.x_min, rectangle_left.y_min, rectangle_right.x_max,
                                                      rectangle_left.y_max);
                    add_to_list = false;
                    break;
                }
            }

            if (add_to_list) {
                vec_rectangles_merged.emplace_back(rectangle_left);
            }
        }
    }
    // add rectangles from the last vector into final vector
    for (auto const &rectangle : x_pos_to_rectangles.crbegin()->second) {
        vec_rectangles_merged.emplace_back(rectangle);
    }

    return vec_rectangles_merged;
}

bool SweepLine::rectangles_have_same_y_position(reach_flow::sets::Rectangle const &rectangle1,
                                                reach_flow::sets::Rectangle const &rectangle2) {
    return rectangle1.y_min == rectangle2.y_min && rectangle1.y_max == rectangle2.y_max;
}
